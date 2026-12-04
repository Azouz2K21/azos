#!/usr/bin/env python3
"""Generate the parameter headers, the parameter tables and the unit-test table from the
parameter database (params/*.ini).

The parameter database is the one place where the constants of AZOS are defined: one file per
domain (kernel, HAL, each flight-software module group, each simulator module group), one
section per parameter with its type, value, unit, valid range, rationale, source and status.
The format is described in docs/design/parameters.md section 2.

For each database file this script writes the C header named by its [file] section (the same
path and macro names as the hand-written headers it replaces), with a "GENERATED from" banner,
literals of the parameter's type, unit, range and source in Doxygen comments, and a compile-time
assertion for every integer parameter whose valid range is narrower than its type. It also
writes the parameter tables of docs/design/parameters.md and tests/unit/params_table.h, which
the unit tests use to compare every compiled value with the database.

    python tools/gen_params.py           write the generated files
    python tools/gen_params.py --check   exit 1 when a generated file is out of date or the
                                         database has an error (CI); unused parameters are
                                         listed as warnings

Checks: the syntax and keys of every entry, types allowed in the domain (project types in
airborne code), values that parse and evaluate, values within their range, names unique across
the database and not defined again in a hand-written header, and generated files in step.

Plain Python 3.6 or later, standard library only.
"""

import argparse
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import azos_db as db  # noqa: E402

DOC_PATH = "docs/design/parameters.md"
TEST_TABLE = "tests/unit/params_table.h"
INCLUDE_DIRS = ["kernel/include", "apps/fcs/include", "apps/vision/include", "apps/backup", "apps/monitor", "apps/ecu", "hal/include", "hal/drivers",
                "hal/sitl",
                "ports/host", "sim/devices", "sim", "tests"]

FILE_KEYS = {"header", "guard", "domain", "dal", "brief", "doc", "include", "include_after",
             "import", "llr", "trace"}
ITEM_KEYS = {"type", "args", "value", "unit", "min", "max", "desc", "rationale", "doc",
             "source", "status", "override", "dal"}
REQUIRED = ("type", "value", "unit", "desc", "source", "status")
DALS = ("A", "B", "C", "D", "E", "-")
EVAL_ERRORS = (db.EvalError, RecursionError, ValueError, OverflowError, TypeError,
               ZeroDivisionError, IndexError, KeyError)


class Param(object):
    def __init__(self, f, sec):
        self.file, self.sec, self.name = f, sec, sec.name
        self.type, self.is_list = db.base_type(sec.get("type"))
        self.value = " ".join(sec.get("value").split())
        self.val = None            # evaluated value (Val) or list of Val
        self.lo = self.hi = None   # evaluated range bounds (float or int)
        self.c_value = None        # C text of the value

    @property
    def numeric(self):
        return self.type in db.INT_TYPES or self.type in db.FLOAT_TYPES


class Result(object):
    def __init__(self):
        self.errors, self.warnings, self.notes = [], [], []


def load():
    files = db.load_dir(db.PARAMS_DIR)
    res = Result()
    params = []
    for f in files:
        res.errors.extend(f.errors)
        head = f.head
        if head is None or head.kind != "file" or f.sections[0] is not head:
            res.errors.append("%s:1: the first section must be [file]" % f.path)
            continue
        check_keys(f, head, FILE_KEYS, ("header", "guard", "domain"), res)
        if head.get("domain") not in db.DOMAINS:
            res.errors.append("%s: domain must be one of %s" % (head.where(f, "domain"),
                                                                ", ".join(db.DOMAINS)))
        if head.get("dal", "-") not in DALS:
            res.errors.append("%s: dal must be A to E, or - outside airborne code"
                              % head.where(f, "dal"))
        if head.get("domain") == "airborne" and head.get("dal", "-") == "-":
            res.errors.append("%s: an airborne file needs a DAL" % head.where(f))
        for s in f.sections:
            if s.kind == "item":
                check_keys(f, s, ITEM_KEYS, REQUIRED, res)
                params.append(Param(f, s))
            elif s.kind == "check":
                check_keys(f, s, {"fail_if", "error"}, ("fail_if", "error"), res)
            elif s.kind == "group":
                check_keys(f, s, {"doc"}, (), res)
            elif s.kind in ("file",) and s is not head:
                res.errors.append("%s: second [file] section" % s.where(f))
    # unique names and headers
    seen, headers = {}, {}
    for p in params:
        if p.name in seen:
            res.errors.append("%s: %s already defined at %s" % (p.sec.where(p.file), p.name,
                                                                seen[p.name]))
        else:
            seen[p.name] = p.sec.where(p.file)
    for f in files:
        h = f.head.get("header") if f.head else ""
        if h in headers:
            res.errors.append("%s: header %s already generated from %s" % (f.path, h, headers[h]))
        headers[h] = f.path
    return files, params, res


def check_keys(f, s, allowed, required, res):
    for k in s.keys:
        if k not in allowed:
            res.errors.append("%s: unknown key '%s' in [%s]" % (s.where(f, k), k, s.name))
    for k in required:
        if not s.get(k).strip():
            res.errors.append("%s: [%s] has no %s" % (s.where(f), s.name, k))


def validate(files, params, res):
    """Types, values, ranges, status; evaluate everything that can be evaluated."""
    skip = {f.head.get("header") for f in files if f.head}
    ev = db.context_evaluator(skip_generated=False, skip=skip)
    for p in params:
        if p.type == "macro":
            args = [a.strip() for a in p.sec.get("args").split(",") if a.strip()]
            ev.define(p.name, args, p.value)
        elif not p.is_list and p.type != "string":
            lit = db.emit_literal(p.value, p.type)
            ev.define(p.name, None, lit if lit is not None else p.value)
    for p in params:
        sec, f = p.sec, p.file
        domain = f.head.get("domain")
        where = sec.where(f, "type")
        if p.type not in db.ALL_TYPES:
            res.errors.append("%s: unknown type '%s'" % (where, sec.get("type")))
            continue
        if domain == "airborne" and p.type not in db.AIRBORNE_TYPES:
            res.errors.append("%s: %s: airborne parameters use the project types of "
                              "azos_types.h, not '%s'" % (where, p.name, p.type))
        if p.type == "macro" and not sec.get("args").strip():
            res.errors.append("%s: a macro needs args" % sec.where(f))
        if sec.get("status") not in db.STATUSES:
            res.errors.append("%s: status must be one of %s" % (sec.where(f, "status"),
                                                                ", ".join(db.STATUSES)))
        kind = sec.get("source").split(":", 1)[0].strip()
        if kind not in db.SOURCE_KINDS:
            res.errors.append("%s: source must start with one of %s" % (
                sec.where(f, "source"), ", ".join(db.SOURCE_KINDS)))
        if sec.get("override") not in ("", "yes", "no"):
            res.errors.append("%s: override is yes or no" % sec.where(f, "override"))
        if sec.get("dal") and sec.get("dal") not in DALS:
            res.errors.append("%s: dal must be A to E or -" % sec.where(f, "dal"))
        # C text of the value
        if p.type == "string":
            if not db.is_string_value(p.value):
                res.errors.append("%s: a string value is a C string literal (or literals and "
                                  "string parameter names)" % sec.where(f, "value"))
            p.c_value = p.value
            continue
        if p.type == "macro":
            p.c_value = p.value
            continue
        if p.is_list:
            if not (p.value.startswith("{") and p.value.endswith("}")):
                res.errors.append("%s: a list value is { a, b, ... }" % sec.where(f, "value"))
                continue
            p.c_value = "{ " + ", ".join(i.strip() for i in db.split_top(p.value[1:-1], ",")) + " }"
            items = [i.strip() for i in db.split_top(p.value[1:-1], ",")]
            vals = []
            for it in items:
                lit = db.emit_literal(it, p.type)
                vals.append(evaluate(ev, lit if lit is not None else it))
            p.val = vals
        else:
            sp = db.split_number(p.value)
            if sp is not None and sp[2]:
                res.errors.append("%s: write the value without a suffix (%s gives it)"
                                  % (sec.where(f, "value"), p.type))
            lit = db.emit_literal(p.value, p.type)
            p.c_value = lit if lit is not None else p.value
            p.val = evaluate(ev, p.c_value)
            if p.val is None:
                res.notes.append("%s: %s not evaluated by the tool (checked by the compiler only)"
                                 % (sec.where(f, "value"), p.name))
        # range
        for key in ("min", "max"):
            if not sec.get(key).strip():
                res.errors.append("%s: [%s] has no %s" % (sec.where(f), p.name, key))
        lo, hi = bound(ev, sec.get("min")), bound(ev, sec.get("max"))
        if (sec.get("min") and lo is None) or (sec.get("max") and hi is None):
            res.errors.append("%s: %s: range bound cannot be evaluated" % (sec.where(f, "min"),
                                                                            p.name))
            continue
        p.lo, p.hi = lo, hi
        if lo is not None and hi is not None and lo > hi:
            res.errors.append("%s: %s: min above max" % (sec.where(f, "min"), p.name))
        lim = db.type_limits(p.type)
        if lim and lo is not None and hi is not None and (lo < lim[0] or hi > lim[1]):
            res.errors.append("%s: %s: range %s .. %s outside the limits of %s" % (
                sec.where(f, "min"), p.name, sec.get("min"), sec.get("max"), p.type))
        vals = p.val if p.is_list else [p.val]
        for k, v in enumerate(vals):
            if v is None:
                continue
            x = v.v
            if p.type in db.FLOAT_TYPES and not math.isfinite(float(x)):
                res.errors.append("%s: %s is not finite" % (sec.where(f, "value"), p.name))
            if (lo is not None and x < lo) or (hi is not None and x > hi):
                res.errors.append("%s: %s%s = %s outside its range %s .. %s" % (
                    sec.where(f, "value"), p.name, "[%d]" % k if p.is_list else "",
                    db.format_number(x), sec.get("min"), sec.get("max")))
    return ev


def evaluate(ev, text):
    try:
        return ev.value(text)
    except EVAL_ERRORS:
        return None


def bound(ev, text):
    t = text.strip()
    if not t:
        return None
    if t in ("inf", "+inf"):
        return float("inf")
    if t == "-inf":
        return float("-inf")
    v = evaluate(ev, t)
    return None if v is None else v.v


def expanded_float(ev, text, depth=0):
    """True when the expression, with its macros expanded, contains a floating constant (it is
    then not an integer constant expression in C99)."""
    if depth > 30:
        return True
    try:
        toks = db.Evaluator.tokens(text)
    except db.EvalError:
        return True
    for kind, t in toks:
        if kind == "num" and db.is_float_text(re.sub(r"[fFlLuU]+$", "", t)):
            return True
        if kind == "id" and t in ev.macros and t not in db.CAST_TYPES:
            if expanded_float(ev, ev.macros[t][1], depth + 1):
                return True
        if kind == "id" and t in db.CAST_TYPES and db.CAST_TYPES[t][0] == "f":
            return True
        if kind == "id" and t == "sizeof":
            return True
    return False


# ---- Headers ----------------------------------------------------------------------------------

def unit_shown(u):
    return u and u not in ("-", "?")


def sentence(t):
    t = " ".join(t.split()).strip()
    if not t:
        return ""
    return t if t.endswith((".", "!", "?")) else t + "."


def param_doc(p):
    sec = p.sec
    first = sec.text("desc")
    if first == "?":
        first = "(no description)"
    unit = sec.get("unit")
    if unit_shown(unit):
        first = first + ", " + unit
    extra = []
    if sec.text("rationale"):
        extra.append(sentence(sec.text("rationale")))
    rng = range_text(p)
    if rng:
        extra.append(rng)
    src = sec.text("source")
    extra.append("Source: %s." % src.rstrip("."))
    if sec.get("dal"):
        extra.append("DAL %s." % sec.get("dal"))
    if sec.get("status") != "reviewed":
        extra.append("Status: %s." % sec.get("status"))
    if sec.get("override") == "yes":
        extra.append("Build option: may be set with -D%s=<value>." % p.name)
    out = ["/**"] + db.c_comment_lines(sentence(first)) + [" *"]
    if sec.get("doc"):
        out += db.doc_lines(sec.get("doc")) + [" *"]
    out += db.c_comment_lines(" ".join(extra)) + [" */"]
    return out


def range_text(p):
    """'Valid range 1 .. 16 ticks.' when the range is narrower than the type allows."""
    if not p.numeric:
        return ""
    sec = p.sec
    lo, hi = sec.get("min"), sec.get("max")
    lim = db.type_limits(p.type)
    if lim and p.lo == lim[0] and p.hi == lim[1]:
        return ""
    if not lim and lo == "-inf" and hi == "inf":
        return ""
    u = sec.get("unit")
    return "Valid range %s .. %s%s." % (lo, hi, " " + u if unit_shown(u) else "")


def static_assert_lines(p, ev):
    """AZOS_STATIC_ASSERT of an integer parameter with a range narrower than its type."""
    if p.type not in db.INT_TYPES or p.is_list or p.lo is None or p.hi is None:
        return []
    lim = db.type_limits(p.type)
    conds = []
    suffix = db.INT_TYPES[p.type][2]
    if p.lo > lim[0]:
        conds.append("(%s) >= %s" % (p.name, bound_c(p.sec.get("min"), p.lo, suffix)))
    if p.hi < lim[1]:
        conds.append("(%s) <= %s" % (p.name, bound_c(p.sec.get("max"), p.hi, suffix)))
    if not conds or expanded_float(ev, p.c_value):
        return []
    cond = " && ".join("(%s)" % c for c in conds) if len(conds) > 1 else conds[0]
    return ["AZOS_STATIC_ASSERT(%s, prm_%s);" % (cond, p.name)]


def bound_c(text, value, suffix):
    t = text.strip()
    if re.match(r"^-?\d+$", t):
        n = int(t)
        s = "%d%s" % (abs(n), suffix)
        return "(-%s)" % s if n < 0 else s
    return "(%s)" % t


def llr_lines(ident, trace, text):
    """@llr and @trace tags (wrapped @llr text indented, as tools/trace.py reads it)."""
    out = db.wrap_words("@llr %s %s" % (ident, text), 100, " * ", " *      ")
    out.append(" * @trace %s" % (trace or "?"))
    return out


def gen_header(f, params, ev):
    head = f.head
    path = head.get("header")
    out = ["/* %s. */" % db.banner(f.path, db.GEN_PARAMS)]
    out.append("/**")
    out.append(" * @file %s" % os.path.basename(path))
    brief = head.text("brief") or "Parameters."
    blines = db.wrap_words(brief, 100, " * @brief ", " *        ")
    out.extend(blines)
    doc = head.get("doc")
    if doc:
        out.append(" *")
        out.extend(db.doc_lines(doc))
    out.append(" *")
    dom = head.get("domain")
    dal = head.get("dal", "-")
    note = "Domain: %s%s." % (dom, (", DAL " + dal) if dal != "-" else "")
    out.append(" * " + note + " Every value, its unit, range and source is defined in "
               "%s;" % f.path)
    out.append(" * change it there and run python %s (docs/design/parameters.md)." % db.GEN_PARAMS)
    if head.get("llr"):
        out.append(" *")
        out.extend(llr_lines(head.get("llr"), head.get("trace"),
                             "%s shall define each parameter of %s with the value and type "
                             "written there, and the compilation shall stop when an integer "
                             "parameter is outside its min .. max range."
                             % (os.path.basename(path), f.path)))
    out.append(" */")
    guard = head.get("guard")
    out.append("#ifndef %s" % guard)
    out.append("#define %s" % guard)
    mine = [p for p in params if p.file is f]
    asserts = []
    for p in mine:
        asserts.extend(static_assert_lines(p, ev))
    includes = [i.strip() for i in head.get("include").split("\n") if i.strip()]
    if asserts and not any("azos_types.h" in i or "azos_limits.h" in i for i in includes):
        includes.append('"azos/azos_types.h"')
    if includes:
        out.append("")
        for inc in includes:
            out.append("#include %s" % inc)
    by_name = {p.name: p for p in mine}
    for s in f.sections:
        if s.kind == "group":
            out.append("")
            out.append(db.group_comment(s.name))
            if s.get("doc"):
                out.append("")
                out.append("/*")
                out.extend(db.c_comment_lines(s.get("doc")))
                out.append(" */")
        elif s.kind == "item":
            p = by_name[s.name]
            out.append("")
            out.extend(param_doc(p))
            if s.get("override") == "yes":
                out.append("#ifndef %s" % p.name)
            name = p.name
            if p.type == "macro":
                name = "%s(%s)" % (p.name, ", ".join(a.strip() for a in s.get("args").split(",")))
            out.extend(db.define_lines(name, p.c_value or p.value))
            if s.get("override") == "yes":
                out.append("#endif")
    if asserts:
        out.append("")
        out.append(db.group_comment("Range checks (generated from min and max)"))
        out.append("")
        out.extend(asserts)
    checks = [s for s in f.sections if s.kind == "check"]
    if checks:
        out.append("")
        out.append(db.group_comment("Consistency checks"))
        out.append("")
        for s in checks:
            out.append("#if %s" % " ".join(s.get("fail_if").split()))
            out.append("#error %s" % " ".join(s.get("error").split()))
            out.append("#endif")
    after = [i.strip() for i in head.get("include_after").split("\n") if i.strip()]
    if after:
        out.append("")
        for inc in after:
            out.append("#include %s" % inc)
    out.append("")
    out.append("#endif /* %s */" % guard)
    return "\n".join(out) + "\n"


# ---- Unit-test table -------------------------------------------------------------------------

def include_name(path):
    best = None
    for d in INCLUDE_DIRS:
        if path.startswith(d + "/"):
            r = path[len(d) + 1:]
            if best is None or len(r) < len(best):
                best = r
    return best or path


def c_double(x):
    if isinstance(x, float):
        if math.isinf(x):
            return "-1.0e308" if x < 0 else "1.0e308"
        return repr(float(x)) if "e" in repr(float(x)) or "." in repr(float(x)) else repr(x) + ".0"
    return "%d.0" % x


def gen_test_table(files, params):
    out = ["/* %s. */" % db.banner("params/", db.GEN_PARAMS),
           "/**",
           " * @file params_table.h",
           " * @brief Every numeric parameter of the database as the compiler sees it, with the",
           " *        value the generator evaluated and the valid range (tests/unit/test_params.c).",
           " *",
           " * kind: 0 integer (exact), 1 binary32, 2 binary64.",
           " */",
           "#ifndef PARAMS_TABLE_H",
           "#define PARAMS_TABLE_H",
           ""]
    for f in files:
        out.append('#include "%s"' % include_name(f.head.get("header")))
    out += ["",
            "/** One parameter: name, compiled value, database value, range and kind. */",
            "typedef struct {",
            "    const char *name;",
            "    double c_value;",
            "    double db_value;",
            "    double min;",
            "    double max;",
            "    int kind;",
            "} prm_row_t;",
            "",
            "/** Parameters checked by the unit tests. */",
            "static const prm_row_t k_param_rows[] = {"]
    n = 0
    for p in params:
        if not p.numeric or p.is_list or p.val is None or p.lo is None or p.hi is None:
            continue
        kind = 0 if p.type in db.INT_TYPES else (1 if db.FLOAT_TYPES[p.type][1] == 32 else 2)
        out.append('    { "%s", (double)(%s), %s, %s, %s, %d },' % (
            p.name, p.name, c_double(p.val.v), c_double(p.lo), c_double(p.hi), kind))
        n += 1
    out += ["};", "",
            "/** Number of rows of k_param_rows. */",
            "#define PRM_ROWS %du" % n, "",
            "#endif /* PARAMS_TABLE_H */"]
    return "\n".join(out) + "\n"


# ---- Document --------------------------------------------------------------------------------

def gen_doc(files, params, unused, text):
    by_file = {}
    for p in params:
        by_file.setdefault(p.file.path, []).append(p)
    summary = []
    rows = []
    tot = {"n": 0, "assumed": 0, "imported": 0, "reviewed": 0, "narrow": 0, "unused": 0}
    for f in files:
        ps = by_file.get(f.path, [])
        st = {k: sum(1 for p in ps if p.sec.get("status") == k) for k in db.STATUSES}
        narrow = sum(1 for p in ps if range_text(p))
        un = sum(1 for p in ps if p.name in unused)
        dal = f.head.get("dal", "-")
        rows.append([db.md_code(f.path), db.md_code(f.head.get("header")),
                     db.md_cell(f.head.get("domain") + (" " + dal if dal != "-" else "")),
                     str(len(ps)), str(st["assumed"]), str(st["imported"]), str(st["reviewed"]),
                     str(narrow), str(un)])
        tot["n"] += len(ps)
        for k in db.STATUSES:
            tot[k] += st[k]
        tot["narrow"] += narrow
        tot["unused"] += un
    rows.append(["**total**", "", "", str(tot["n"]), str(tot["assumed"]), str(tot["imported"]),
                 str(tot["reviewed"]), str(tot["narrow"]), str(tot["unused"])])
    summary.extend(db.md_table(["Database file", "Generated header", "Domain", "Parameters",
                                "Assumed", "Imported", "Reviewed", "Range set", "Unused"], rows))
    summary.append("")
    summary.append("*Assumed*: unit or source not identified when the header was imported; "
                   "*Imported*: taken from the header comment, not reviewed yet; *Range set*: "
                   "valid range narrower than the type (the others still carry the limits of "
                   "their type, or -inf .. inf); *Unused*: named nowhere in the sources.")
    text = db.replace_generated(text, "parameter-summary", db.GEN_PARAMS, summary)
    tables = []
    for f in files:
        ps = by_file.get(f.path, [])
        tables.append("### %s" % f.path)
        tables.append("")
        dal = f.head.get("dal", "-")
        tables.append("Header `%s`; domain %s%s; %d parameters. %s" % (
            f.head.get("header"), f.head.get("domain"), (", DAL " + dal) if dal != "-" else "",
            len(ps), db.md_cell(f.head.text("brief"))))
        tables.append("")
        rows = []
        for p in ps:
            s = p.sec
            v = p.c_value or p.value
            ev_txt = ""
            if p.val is not None and not p.is_list:
                ev_txt = db.format_number(p.val.v)
                if ev_txt == re.sub(r"[uUfFlL]+$", "", v).strip("()"):
                    ev_txt = ""
            rng = "%s .. %s" % (s.get("min"), s.get("max")) if p.numeric else ""
            lim = db.type_limits(p.type)
            if p.numeric and not range_text(p):
                rng = "(type)" if lim else "any"
            rows.append([db.md_code(p.name), db.md_code(v if len(v) < 60 else v[:57] + "..."),
                         db.md_cell(ev_txt), db.md_cell(s.get("type")),
                         db.md_cell(s.get("unit")), db.md_cell(rng),
                         db.md_cell(s.text("source")), db.md_cell(s.get("status")),
                         db.md_cell(s.text("desc"))])
        tables.extend(db.md_table(["Name", "Value", "Evaluates to", "Type", "Unit", "Range",
                                   "Source", "Status", "Meaning"], rows))
        tables.append("")
    text = db.replace_generated(text, "parameter-tables", db.GEN_PARAMS, tables)
    return text


# ---- Usage -----------------------------------------------------------------------------------

def find_unused(files, params):
    gen = {f.head.get("header") for f in files} | {TEST_TABLE}
    used = set()
    for path, code in db.source_texts().items():
        if path in gen:
            continue
        used.update(re.findall(r"[A-Za-z_]\w*", code))
    for p in params:
        for key in ("value", "min", "max"):
            used.update(n for n in re.findall(r"[A-Za-z_]\w*", p.sec.get(key)) if n != p.name)
    for f in files:
        for s in f.sections:
            if s.kind == "check":
                used.update(re.findall(r"[A-Za-z_]\w*", s.get("fail_if")))
    return [p.name for p in params if p.name not in used]


def find_redefined(files, params, res):
    """A parameter must not be defined again in a hand-written file."""
    gen = {f.head.get("header") for f in files} | {TEST_TABLE}
    names = {p.name: p for p in params}
    for path, code in db.source_texts(exts=(".h", ".c")).items():
        if path in gen:
            continue
        for m in re.finditer(r"^\s*#\s*define\s+([A-Za-z_]\w*)", code, re.M):
            p = names.get(m.group(1))
            if p is not None:
                line = code.count("\n", 0, m.start()) + 1
                res.errors.append("%s:%d: %s is defined again here; it belongs to %s"
                                  % (path, line, p.name, p.file.path))


def main(argv):
    ap = argparse.ArgumentParser(description="Generate the parameter headers and tables.")
    ap.add_argument("--check", action="store_true",
                    help="exit 1 when generated files are out of date or the database has errors")
    ap.add_argument("--quiet", action="store_true", help="no warnings list")
    args = ap.parse_args(argv)
    files, params, res = load()
    if res.errors:
        for e in res.errors:
            print("gen_params: error: " + e)
        return 1
    ev = validate(files, params, res)
    find_redefined(files, params, res)
    unused = find_unused(files, params)
    changed = []
    if not res.errors:
        for f in files:
            db.sync_file(f.head.get("header"), gen_header(f, params, ev), args.check, changed)
        db.sync_file(TEST_TABLE, gen_test_table(files, params), args.check, changed)
        doc_old = db.read_text(DOC_PATH) if os.path.exists(os.path.join(db.ROOT, DOC_PATH)) else \
            "# Parameter database\n"
        db.sync_file(DOC_PATH, gen_doc(files, params, set(unused), doc_old), args.check, changed)
    n_assumed = sum(1 for p in params if p.sec.get("status") == "assumed")
    if not args.quiet:
        for n in res.notes:
            print("gen_params: note: " + n)
        if unused:
            print("gen_params: warning: %d parameter(s) used nowhere: %s"
                  % (len(unused), " ".join(unused)))
    for e in res.errors:
        print("gen_params: error: " + e)
    print("gen_params: %d files, %d parameters (%d assumed), %d not evaluated, %d unused"
          % (len(files), len(params), n_assumed, len(res.notes), len(unused)))
    if res.errors:
        return 1
    if args.check:
        if changed:
            for c in changed:
                print("gen_params: out of date: %s" % c)
            print("gen_params: FAILED: run python tools/gen_params.py and commit the result")
            return 1
        print("gen_params: OK (generated files in step with the database)")
        return 0
    for c in changed:
        print("wrote %s" % c)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
