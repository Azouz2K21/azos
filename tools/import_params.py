#!/usr/bin/env python3
"""Import hand-written parameter headers into the parameter database (params/*.ini).

Reads each hand-written header (no "GENERATED from" banner): its #defines with their comments,
the section comments (groups), #include lines, build options (#ifndef NAME / #define NAME /
#endif) and consistency checks (#if ... #error ... #endif), and merges them into the database
file whose [file] section names that header (or the one given by import = ...).

Re-runnable: run it again after merging a branch that changed a hand-written header (take that
branch's version of the header, run this script, then python tools/gen_params.py):

  * a parameter that is new in the header is added after the one that precedes it there;
  * a changed value (or literal type) replaces the database value;
  * the unit, description, rationale and source of an entry whose status is not "reviewed" are
    taken again from the header comment; a reviewed entry keeps its text (the difference is
    reported);
  * a parameter that is no longer in the header is removed (--keep keeps it);
  * every other line of the database file, comments included, stays as it is.

Units and sources are read from the comments with simple rules (", unit." at the end, keywords
such as "datasheet", "ICAO", "Model choice"). An entry whose unit or source the rules cannot
find gets status = assumed, for review.

Usage:
    python tools/import_params.py                  every hand-written parameter header
    python tools/import_params.py sim/heli_params.h [...]
    python tools/import_params.py --dry-run        report only
    python tools/import_params.py --keep           do not remove parameters missing in a header
"""

import argparse
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import azos_db as db  # noqa: E402

# Headers that hold parameters, and the database file of each when it is created. A header that
# is not listed and matches *_params.h gets params/<directory>_<name>.ini.
KNOWN = [
    # (source header, database file, generated header, domain, DAL)
    ("kernel/include/azos/azos_limits.h", "params/kernel.ini", None, "airborne", "A"),
    ("kernel/include/azos/azos_faults.h", "params/kernel_faults.ini",
     "kernel/include/azos/azos_fault_params.h", "airborne", "A"),
    ("hal/drivers/bus_params.h", "params/hal_bus.ini", None, "airborne", "A"),
    ("apps/fcs/include/fcs_act_params.h", "params/fcs_act.ini", None, "airborne", "A"),
    ("apps/fcs/include/fcs_cue_params.h", "params/fcs_cue.ini", None, "airborne", "A"),
    ("apps/fcs/include/fcs_drivetrain_params.h", "params/fcs_drivetrain.ini", None, "airborne", "B"),
    ("apps/fcs/include/fcs_envelope_params.h", "params/fcs_envelope.ini", None, "airborne", "A"),
    ("apps/fcs/include/fcs_filter_params.h", "params/fcs_filter.ini", None, "airborne", "A"),
    ("apps/fcs/include/fcs_fms_params.h", "params/fcs_fms.ini", None, "airborne", "A"),
    ("apps/fcs/include/fcs_guid_params.h", "params/fcs_guid.ini", None, "airborne", "A"),
    ("apps/fcs/include/fcs_nav_params.h", "params/fcs_nav.ini", None, "airborne", "A"),
    ("apps/fcs/include/fcs_ccdl_params.h", "params/fcs_ccdl.ini", None, "airborne", "A"),
    ("apps/fcs/include/fcs_maint_params.h", "params/fcs_maint.ini", None, "airborne", "B"),
    ("ports/host/azos_port_host_params.h", "params/port_host.ini", None, "airborne", "A"),
]
PARAM_GLOBS = ("kernel", "hal", "apps", "ports", "sim")

# What a header held besides parameters moves to a companion header, which the generated header
# includes at its end so that its users still find everything there.
INCLUDE_AFTER = {
    "hal/drivers/bus_params.h": '"bus_faults.h"',     # BP_FLT_* codes: faults/hal_bus.ini
    "sim/pad_params.h": '"pad_tables.h"',             # table types and tables (hand-written)
}

# Names in the fault-catalogue header that its generator writes itself (not parameters).
TEMPLATE_NAMES = {"AZOS_FAULT_ENUM", "AZOS_FAULT_DEF", "AZOS_KERNEL_FAULTS"}

# Unit from the end of a name when the comment gives none (the project's naming convention).
NAME_UNITS = [
    ("_US", "us"), ("_MS", "ms"), ("_HZ", "Hz"), ("_DEG", "deg"), ("_RAD", "rad"),
    ("_BAR", "bar"), ("_PCT", "%"), ("_KG", "kg"), ("_KGH", "kg/h"), ("_MPS", "m/s"),
    ("_BYTES", "bytes"), ("_BITS", "bits"), ("_SHIFT", "bit"), ("_MASK", "mask"),
    ("_DEG_C", "deg C"), ("_DEGC", "deg C"), ("_NM", "N m"), ("_KW", "kW"), ("_RPM", "rpm"),
]

UNIT_RE = re.compile(
    r"^(?:1/s\^?2?|1/s|1/\w+|[%]|-|"
    r"(?:deg|rad|m|s|ms|us|Hz|kHz|MHz|bar|psi|Pa|hPa|kPa|K|N|kg|g|A|mA|V|mV|W|kW|J|nT|uT|"
    r"rpm|ft|kt|kts|lb|in|frames|ticks|bytes|bits|bit|steps|words|records|samples|points|"
    r"counts?|fraction|ratio|lever|units?|degC|deg C|mm|km|cm|L|l|h|min|dB|g's|ppm|"
    r"ohm|Ohm|kOhm|mOhm|H|mH|uF|F|Wb|T|mT|N m|N/m|Nm|m\^2|m\^3|m2|m3|kg m\^2|"
    r"in/s|ft/s|ft/min|fpm|knots|NM|nm|cycles|revs?|items|entries|messages|frames/s|"
    r"m/s|m/s\^2|m/s2|rad/s|rad/s\^2|deg/s|kg/s|kg/h|kg/l|kg/m\^3|J/\(kg K\)|"
    r"%/s|1/rev|per rev)\b)"
    r"(?:[ /^*.\w()%-]*)$")

# Integer parameters that are codes, indices or registers have no physical unit.
CODE_WORDS = re.compile(r"\b(index|offset|register|identifier|id|code|label|format|channel|"
                        r"chip select|ssm|flag|bit|bits|mask|command|status|state|mode|word|"
                        r"address|opcode|type|selector|pattern|value of|byte)\b", re.I)
COUNT_WORDS = re.compile(r"^(number of|most|fewest|largest number|smallest number|count|"
                         r"how many)\b", re.I)

DATASHEET_WORDS = ("datasheet", "data sheet", "STIM300", "NEO-M8", "HMR2300", "probe data",
                   "manufacturer", "ADIS", "ublox", "u-blox", "Honeywell")
STANDARD_WORDS = ("ICAO", "ISA ", "ISA,", "ISA)", "WMM", "ARINC", "CS 29", "CS 27", "CS-29",
                  "CS-27", "MIL-", "DO-1", "DO-2", "IEEE", "ISO ", "RFC", "SAE", "CiA", "IEC ",
                  "CIGI", "AUTOSAR", "standard", "Gamepad API", "USB HID", "HID ")
ICD_WORDS = ("ICD", "interface control", "docs/icd", "input.js", "ground station", "protocol")
ANALYSIS_WORDS = ("analysis", "measured", "sigma", "Sized", "sized", "margin", "computed",
                  "derived", "worst case", "Worst case", "noise", "gives", "about ", "budget")
DESIGN_WORDS = ("design", "Design", "Model choice", "model choice", "choice", "chosen", "tuned",
                "tuning", "as before", "release", "Typical", "typical", "class figure",
                "Class figure", "assumed")
DEFINITION_NAMES = re.compile(r"(_TO_|_PER_|(^|_)PI(_F)?$|_TWO_PI|D2R$|R2D$|_DEG_TURN$)")


class Define(object):
    def __init__(self, name, params, value, comment, line, override=False):
        self.name, self.params, self.value = name, params, value
        self.comment, self.line, self.override = comment, line, override


def clean_comment(raw):
    """Text of a /* */ or /** */ comment without markers and leading stars."""
    s = raw.strip()
    for p in ("/**<", "/**", "/*"):
        if s.startswith(p):
            s = s[len(p):]
            break
    if s.endswith("*/"):
        s = s[:-2]
    lines = []
    for ln in s.split("\n"):
        ln = ln.strip()
        if ln.startswith("*"):
            ln = ln[1:]
            if ln.startswith(" "):
                ln = ln[1:]
        lines.append(ln.rstrip())
    while lines and not lines[0].strip():
        lines.pop(0)
    while lines and not lines[-1].strip():
        lines.pop()
    return "\n".join(lines)


GROUP_ONE = re.compile(r"^/\*\s*-{2,}\s*(.*?)\s*-*\s*\*/$")


def parse_header(text):
    """Model of a hand-written parameter header."""
    lines = text.split("\n")
    model = {"brief": "", "doc": "", "guard": "", "includes": [], "events": [], "other": []}
    n = len(lines)
    i = 0
    pending = None          # (comment text, end line index) of the last comment block
    shared = None           # leading comment shared by consecutive defines
    prev_define_end = -2
    guard = None
    while i < n:
        line = lines[i]
        s = line.strip()
        if not s:
            i += 1
            continue
        if s.startswith("/*"):
            j = i
            while "*/" not in lines[j]:
                j += 1
            raw = "\n".join(lines[i:j + 1])
            rest = lines[j].split("*/", 1)[1].strip()
            m = GROUP_ONE.match(raw.strip()) if i == j else None
            if "@file" in raw:
                body = clean_comment(raw)
                body = re.sub(r"^@file\s+\S+\s*\n?", "", body)
                if "@brief" in body:
                    body = body.split("@brief", 1)[1]
                paras = re.split(r"\n\s*\n", body.strip(), 1)
                model["brief"] = " ".join(paras[0].split())
                model["doc"] = paras[1].strip("\n") if len(paras) > 1 else ""
                model["doc"] = "\n".join(l.rstrip() for l in model["doc"].split("\n"))
                pending = None
            elif m:
                model["events"].append(("group", m.group(1).strip(), ""))
                pending = shared = None
            elif s.startswith("/* ====") or s.startswith("/* ----") or s.startswith("/*----"):
                body = [l.strip().lstrip("*").strip() for l in lines[i + 1:j]]
                body = [l for l in body if l and not re.match(r"^[=\-]+$", l)]
                title = body[0] if body else ""
                doc = " ".join(body[1:])
                if title.endswith(".") or len(title) > 80:
                    # a sentence: the first one is the title, the rest the group text
                    sent = re.split(r"(?<=\.)\s+", " ".join(body), 1)
                    title = sent[0].rstrip(".")
                    doc = sent[1] if len(sent) > 1 else ""
                model["events"].append(("group", title, doc))
                pending = shared = None
            else:
                pending = (clean_comment(raw), j)
                shared = None
            if rest and not rest.startswith("/*"):
                model["other"].append((i + 1, rest))
            i = j + 1
            continue
        if s.startswith("#"):
            d = re.match(r"#\s*(\w+)\s*(.*)$", s)
            directive, arg = d.group(1), d.group(2)
            if directive == "ifndef" and guard is None and i + 1 < n and \
                    re.match(r"\s*#\s*define\s+%s\s*$" % re.escape(arg.strip()), lines[i + 1]):
                guard = arg.strip()
                model["guard"] = guard
                i += 2
                continue
            if directive == "endif":
                i += 1
                continue
            if directive == "include":
                model["includes"].append(arg.split("/*")[0].strip())
                i += 1
                continue
            if directive == "ifndef":
                name = arg.strip()
                k = i + 1
                if k < n and re.match(r"\s*#\s*define\s+%s\b" % re.escape(name), lines[k]):
                    d2, k2 = read_define(lines, k)
                    d2.override = True
                    if d2.comment is None:
                        if pending and pending[1] == i - 1:
                            d2.comment = shared = pending[0]
                        elif shared is not None and prev_define_end == i - 1:
                            d2.comment = shared
                        else:
                            d2.comment, shared = "", None
                    else:
                        shared = None
                    model["events"].append(("define", d2))
                    pending = None
                    # skip to the matching #endif
                    while k2 < n and not re.match(r"\s*#\s*endif", lines[k2]):
                        k2 += 1
                    prev_define_end = k2
                    i = k2 + 1
                    continue
            if directive in ("if", "ifdef"):
                cond = arg
                k = i + 1
                msg = None
                while k < n and not re.match(r"\s*#\s*endif", lines[k]):
                    mm = re.match(r'\s*#\s*error\s+(".*")\s*$', lines[k])
                    if mm:
                        msg = mm.group(1)
                    k += 1
                if msg is not None and directive == "if":
                    model["events"].append(("check", cond.strip(), msg))
                else:
                    model["other"].append((i + 1, s))
                i = k + 1
                pending = None
                continue
            if directive == "define":
                d2, k2 = read_define(lines, i)
                if d2.comment is None:
                    if pending and pending[1] == i - 1:
                        d2.comment = pending[0]
                        shared = pending[0]
                    elif shared is not None and prev_define_end == i - 1:
                        d2.comment = shared
                    else:
                        d2.comment = ""
                        shared = None
                else:
                    shared = None
                model["events"].append(("define", d2))
                pending = None
                prev_define_end = k2 - 1
                i = k2
                continue
            model["other"].append((i + 1, s))
            i += 1
            continue
        # anything else (typedef, extern, ...) is not a parameter
        k = i
        if "{" in s and "}" not in s:
            depth = 0
            while k < n:
                depth += lines[k].count("{") - lines[k].count("}")
                if depth <= 0 and k > i:
                    break
                k += 1
        model["other"].append((i + 1, s))
        pending = shared = None
        i = k + 1
    return model


def read_define(lines, i):
    """Define at line i (continuations and a trailing comment that may span lines)."""
    text = lines[i]
    k = i
    while text.rstrip().endswith("\\") and k + 1 < len(lines):
        k += 1
        text = text.rstrip()[:-1] + " " + lines[k].strip()
    comment = None
    if "/*" in text:
        pos = text.index("/*")
        code, cm = text[:pos], text[pos:]
        while "*/" not in cm and k + 1 < len(lines):
            k += 1
            cm += "\n" + lines[k]
        comment = clean_comment(cm.split("*/", 1)[0] + "*/")
        text = code
    m = re.match(r"\s*#\s*define\s+([A-Za-z_]\w*)(\(([^)]*)\))?\s*(.*)$", text)
    params = None
    if m.group(2) is not None:
        params = [p.strip() for p in m.group(3).split(",") if p.strip()]
    value = " ".join(m.group(4).split())
    return Define(m.group(1), params, value, comment, i + 1), k + 1


# ---- Comment -> description, unit, rationale, source ------------------------------------------

def norm(v):
    """A value with its white space folded (line breaks of wrapped values do not count)."""
    return " ".join((v or "").split())


def same(a, b):
    return norm(a) == norm(b)


def split_comment(text, name, value, is_int=False):
    """(desc, unit, rationale) from a parameter comment: the first sentence is the description,
    a parenthesis at its end and the following sentences the rationale, and ', unit' at the end
    of the description the unit."""
    t = " ".join(text.split()).strip().rstrip(".").strip()
    rest = ""
    sent = split_sentence(t)
    if sent:
        t, rest = sent
    paren = ""
    if t.endswith(")"):
        depth, k = 0, len(t) - 1
        while k >= 0:
            if t[k] == ")":
                depth += 1
            elif t[k] == "(":
                depth -= 1
                if depth == 0:
                    break
            k -= 1
        if k > 0 and re.search(r"[A-Za-z]{3,}", t[k + 1:-1]):
            paren = t[k + 1:-1].strip()
            t = t[:k].strip()
    rationale = ". ".join(x for x in (paren, rest.rstrip(".")) if x)
    unit = ""
    k = t.rfind(", ")
    if k >= 0:
        cand = t[k + 2:].strip()
        if len(cand) <= 24 and UNIT_RE.match(cand):
            unit, t = cand, t[:k].strip()
    if not unit:
        unit = derived_unit(name, value)
    if not unit and is_int and t:
        if COUNT_WORDS.search(t):
            unit = "count"
        elif CODE_WORDS.search(t) or CODE_WORDS.search(name.replace("_", " ")):
            unit = "-"
    return t, unit, rationale


def split_sentence(t):
    """(first sentence, rest) when the text has more than one sentence."""
    for m in re.finditer(r"\.\s+(?=[A-Z])", t):
        before = t[:m.start()]
        # not after an abbreviation or a single capital (e.g. "approx.", "Fig. 3", "U.S.")
        last = before.split()[-1] if before.split() else ""
        if re.match(r"^(e\.g|i\.e|approx|Fig|No|vs|cf|etc|Eq|Ref)$", last):
            continue
        if before.count("(") > before.count(")"):
            continue
        return before.strip(), t[m.end():].strip()
    return None


def derived_unit(name, value):
    if "_PER_" in name or "_TO_" in name:
        return ""
    if "FCS_HALF_FRAMES(" in value:
        return "half-rate frames"
    if "FCS_FRAMES(" in value:
        return "frames"
    if "FMS_STEPS(" in value:
        return "FMS steps"
    for suffix, unit in sorted(NAME_UNITS, key=lambda x: -len(x[0])):
        if name.endswith(suffix):
            return unit
    return ""


def kind_of(text):
    """(source kind, the words that show it) from one text, or (None, None)."""
    def has(words):
        for w in words:
            if w in text:
                return w
        return None
    for kind, words in (("datasheet", DATASHEET_WORDS), ("standard", STANDARD_WORDS),
                        ("icd", ICD_WORDS), ("assumed", ("assumed", "Assumed")),
                        ("design", DESIGN_WORDS), ("analysis", ANALYSIS_WORDS)):
        w = has(words)
        if w:
            return kind, w
    return None, None


def reference(text, word):
    """The clause of the text that holds the word (for the source reference)."""
    for part in re.split(r"[();]|(?<=\.)\s", text):
        if word in part and part.strip():
            r = " ".join(part.split()).strip(" ,.:")
            return r if len(r) <= 70 else r[:67].rsplit(" ", 1)[0] + "..."
    return ""


def classify_source(name, text, context):
    """'kind' or 'kind: reference' from the parameter comment, then its group and file text."""
    if DEFINITION_NAMES.search(name) or re.match(r"^(pi|Pi|Two pi|Degrees (per|in)|Radians per|"
                                                 r"Metres per|Microseconds per|Bits in|"
                                                 r"Percent per|Tenths per|One half|Parts per|"
                                                 r"Seconds per|Knots per|Feet per)", text):
        return "definition"
    kind, w = kind_of(text)
    if kind:
        ref = reference(text, w)
        if ref and ref.lower() != w.strip().lower():
            return "%s: %s" % (kind, ref)
        return kind
    for ctx in context:
        kind, w = kind_of(ctx)
        if kind:
            r = " ".join(ctx.split())
            if len(r) > 70:
                r = r[:70].rsplit(" ", 1)[0] + "..."
            return "%s: %s" % (kind, r.rstrip(" ,.:"))
    return "assumed"


RANGE01 = re.compile(r"(^|[^\d.])0\s*\.\.\s*1([^\d.]|$)")


# ---- Type and value ---------------------------------------------------------------------------

def infer(d, airborne, ev):
    """(type, stored value, value text for evaluation) of a define."""
    v = d.value
    if d.params is not None:
        return "macro", v
    if db.is_string_value(v):
        return "string", v
    sp = db.split_number(v)
    if sp is not None:
        neg, num, suf = sp
        t = db.literal_type(suf, db.is_float_text(num), airborne)
        if t is not None and same_literal(db.emit_literal(neg + num, t), strip_outer(v, neg)):
            return t, neg + num
    if v.startswith("{") and v.endswith("}"):
        items = db.split_top(v.strip()[1:-1], ",")
        et = expr_type(items[0].strip(), airborne, ev) if items else None
        return (et or ("azos_s32" if airborne else "int")) + "[]", v
    return expr_type(v, airborne, ev) or ("azos_s32" if airborne else "int"), v


def same_literal(a, b):
    """Literal texts equal but for the case of the suffix (MISRA C:2012 Rule 7.3: upper-case L)."""
    if a is None or b is None:
        return False
    ma = re.match(r"^(.*?)([uUlL]*)(\)?)$", a)
    mb = re.match(r"^(.*?)([uUlL]*)(\)?)$", b)
    return (ma.group(1) == mb.group(1) and ma.group(2).lower() == mb.group(2).lower()
            and ma.group(3) == mb.group(3))


def strip_outer(v, neg):
    """The literal as the generator writes it, to compare with the header text."""
    t = v.strip()
    if neg:
        return t if t.startswith("(") else "(" + t + ")"
    while t.startswith("(") and t.endswith(")") and db.balanced(t[1:-1]):
        t = t[1:-1].strip()
    return t


def expr_type(v, airborne, ev):
    try:
        val = ev.value(v)
    except (db.EvalError, RecursionError, ValueError, OverflowError, TypeError, ZeroDivisionError):
        val = None
    if val is not None:
        if val.k == "f":
            return "azos_f32" if airborne else "float"
        if val.k == "d":
            return "azos_f64" if airborne else "double"
        if val.k == "u":
            if val.bits > 32:
                return "azos_u64" if airborne else "unsigned long long"
            return "azos_u32" if airborne else "unsigned"
        if val.bits > 32:
            return "azos_s64" if airborne else "long long"
        return "azos_s32" if airborne else "int"
    if re.search(r"\d\.\d*f|\de-?\d+f", v):
        return "azos_f32" if airborne else "float"
    if re.search(r"\d\.\d*|\de-?\d+", v):
        return "azos_f64" if airborne else "double"
    if re.search(r"\b(0x[0-9A-Fa-f]+|\d+)[uU]\b", v):
        return "azos_u32" if airborne else "unsigned"
    return None


def default_range(t, stored, comment):
    base, is_list = db.base_type(t)
    if base in ("string", "macro"):
        return None, None
    sp = db.split_number(stored) if not is_list else None
    if RANGE01.search(comment or "") and sp is not None:
        x = float(db.number_value(sp[1], sp[0]))
        if 0.0 <= x <= 1.0:
            return "0", "1"
    lim = db.type_limits(base)
    if lim:
        lo, hi = str(lim[0]), str(lim[1])
        # "At most 16." / "at least 2" in the comment narrows the range (checked at build time)
        m = AT_MOST.search(comment or "")
        if m:
            hi = m.group(1)
        m = AT_LEAST.search(comment or "")
        if m:
            lo = m.group(1)
        if sp is not None:
            x = db.number_value(sp[1], sp[0])
            if not (int(lo) <= x <= int(hi)):
                return str(lim[0]), str(lim[1])     # the words were about something else
        return lo, hi
    return "-inf", "inf"


AT_MOST = re.compile(r"\b[Aa]t most (\d+)\b(?!\s*(?:%|\.\d|[a-zA-Z]))")
AT_LEAST = re.compile(r"\b[Aa]t least (\d+)\b(?!\s*(?:%|\.\d|[a-zA-Z]))")


def split_doc(comment):
    """(prose, verbatim): paragraphs from the first table, list or code block on are kept
    verbatim (doc key); the paragraphs before them are prose."""
    paras = re.split(r"\n\s*\n", comment or "")
    for k, p in enumerate(paras):
        first = p.lstrip()
        if first.startswith(("|", "@code", "- ", "* ")) or re.match(r"^\d+\.\s", first):
            if k == 0:
                return "", "\n\n".join(paras).strip()
            return "\n\n".join(paras[:k]), "\n\n".join(paras[k:]).strip()
    return comment or "", ""


def entry_pairs(d, airborne, ev, context=(), status_override=None):
    t, stored = infer(d, airborne, ev)
    is_int = db.base_type(t)[0] in db.INT_TYPES
    prose, verbatim = split_doc(d.comment)
    desc, unit, rationale = split_comment(prose, d.name, d.value, is_int)
    own = bool(desc)
    if not desc and context and context[0]:
        # no comment of its own: the group title describes it
        gdesc, gunit, _ = split_comment(context[0], d.name, d.value, is_int)
        desc = "(%s)" % gdesc if gdesc else ""
        unit = unit or gunit
    src = classify_source(d.name, " ".join((d.comment or "").split()), context)
    if d.override and src == "assumed":
        src = "design: build option"
    lo, hi = default_range(t, stored, d.comment)
    if t in ("string", "macro"):
        unit = unit or "-"
    status = "assumed" if (not unit or src.startswith("assumed") or not own) else "imported"
    pairs = [("type", t)]
    if d.params is not None:
        pairs.append(("args", ", ".join(d.params)))
    pairs += [("value", stored), ("unit", unit or "?"), ("min", lo), ("max", hi),
              ("desc", desc or "?"), ("rationale", rationale or None),
              ("doc", verbatim or None), ("source", src)]
    if d.override:
        pairs.append(("override", "yes"))
    pairs.append(("status", status_override or status))
    return pairs


# ---- Merge ------------------------------------------------------------------------------------

def db_file_for(header, existing):
    """(database path, generated header) for a source header."""
    for dbf in existing:
        h = dbf.head
        if h is None:
            continue
        if h.get("import") == header or (not h.get("import") and h.get("header") == header):
            return dbf.path, h.get("header")
    for src, path, gen, _, _ in KNOWN:
        if src == header:
            return path, gen or header
    parts = header.split("/")
    base = parts[-1][:-len("_params.h")] if parts[-1].endswith("_params.h") else parts[-1][:-2]
    top = parts[0] if parts[0] != "apps" else "fcs"
    if parts[0] == "sim" and len(parts) > 2:
        top = "sim"
    name = base if base.startswith(top + "_") else "%s_%s" % (top, base)
    return "params/%s.ini" % name, header


def domain_of(header):
    for src, _, _, dom, dal in KNOWN:
        if src == header:
            return dom, dal
    if header.startswith(("kernel/", "hal/", "apps/", "ports/")):
        return "airborne", "A"
    return "simulator", "-"


def fault_names():
    """Names defined by the fault catalogue database (not parameters)."""
    out = set()
    for f in db.load_dir(db.FAULTS_DIR):
        for s in f.items():
            out.add(s.name)
    return out


def is_fault_code(name, value):
    for pat_name, pat_value in FAULT_CODE_DEFINES:
        if re.match(pat_name, name) and re.match(pat_value, value):
            return True
    return False


# HAL bus fault codes are #defines in bus_params.h; the fault catalogue owns them.
FAULT_CODE_DEFINES = [(r"^BP_FLT_\w+$", r"^0x0[0-9A-Fa-f]{3}[uU]?$")]


def import_header(header, existing, ev, faults, args, report):
    text = db.read_text(header)
    if db.is_generated(text):
        return False
    model = parse_header(text)
    path, gen_header = db_file_for(header, existing)
    domain, dal = domain_of(header)
    airborne = domain == "airborne"
    defines = [e[1] for e in model["events"] if e[0] == "define"
               and e[1].name not in TEMPLATE_NAMES and e[1].name not in faults
               and not is_fault_code(e[1].name, e[1].value)]
    for no, s in model["other"]:
        if header.endswith("azos_faults.h"):
            continue
        report.append("  %s:%d: not a parameter, left out (keep it in a hand-written header): %s"
                      % (header, no, s[:70]))
    full = os.path.join(db.ROOT, path)
    new_file = not os.path.exists(full)
    if new_file:
        lines = ["# Parameter database: %s." % (gen_header or header),
                 "# Format: docs/design/parameters.md section 2. Generate the header with "
                 "python tools/gen_params.py.", ""]
        moved = bool(gen_header and gen_header != header)
        if moved:
            # The parameters leave a header that stays (generated by another tool): the new
            # header gets its own guard and a brief that says where it comes from.
            head = [("header", gen_header), ("guard", guard_of(gen_header)),
                    ("domain", domain), ("dal", dal),
                    ("brief", "Parameters of %s (constants that are not catalogue entries)."
                     % os.path.basename(header)),
                    ("import", header)]
        else:
            head = [("header", header), ("guard", model["guard"] or guard_of(header)),
                    ("domain", domain), ("dal", dal), ("brief", model["brief"] or None),
                    ("doc", model["doc"] or None)]
        inc = [x for x in model["includes"]]
        if inc:
            head.append(("include", "\n".join(inc)))
        if header in INCLUDE_AFTER:
            head.append(("include_after", INCLUDE_AFTER[header]))
        if airborne:
            # the requirement the generated header implements (docs/design/parameters.md)
            stem = os.path.splitext(os.path.basename(path))[0]
            head += [("llr", "LLR-PRM-%s-001" % stem.upper().replace("_", "-")),
                     ("trace", "HLR-AZOS-060")]
        lines += db.format_section("file", head)
        tdb = db.TextDb("\n".join(lines) + "\n")
    else:
        tdb = db.TextDb(db.read_text(path))
    cur = db.parse_db(path, tdb.text())
    known = {s.name: s for s in cur.items()}
    groups = {s.name for s in cur.sections if s.kind == "group"}
    checks = [s for s in cur.sections if s.kind == "check"]
    added = changed = removed = 0
    last = "file"
    seen = set()
    events = [e for e in model["events"] if e[0] != "define" or e[1] in defines]
    group_ctx = ""
    for ev_ in events:
        if ev_[0] == "group":
            title, gdoc = ev_[1], ev_[2]
            group_ctx = (title + " " + gdoc).strip()
            hdr = "group: %s" % title
            if title not in groups:
                tdb.insert_after(last, db.format_section(hdr, [("doc", gdoc or None)]))
                groups.add(title)
            last = hdr
            continue
        if ev_[0] == "check":
            continue
        d = ev_[1]
        seen.add(d.name)
        pairs = entry_pairs(d, airborne, ev, (group_ctx,))
        if d.name not in known:
            tdb.insert_after(last, db.format_section(d.name, pairs))
            added += 1
            report.append("  + %s %s" % (path, d.name))
        else:
            sec = known[d.name]
            pd = dict(pairs)
            diffs = []
            for key in ("type", "args", "value", "override"):
                newv = pd.get(key)
                oldv = sec.get(key) if key in sec.keys else None
                if same(newv, oldv):
                    continue
                diffs.append(key)
                if newv is None:
                    tdb.remove_key(d.name, key)
                else:
                    tdb.set_key(d.name, key, newv, order=db.PARAM_KEY_ORDER)
            if sec.get("status") != "reviewed":
                for key in ("unit", "desc", "rationale", "doc", "source", "status", "min", "max"):
                    if key in ("min", "max") and "type" not in diffs:
                        continue
                    newv = pd.get(key)
                    oldv = sec.get(key) if key in sec.keys else None
                    if not same(newv, oldv):
                        if key in ("source", "status") and oldv and newv == "assumed" \
                                and oldv != "assumed":
                            continue       # a classification made by hand is kept
                        diffs.append(key)
                        if newv is None:
                            tdb.remove_key(d.name, key)
                        else:
                            tdb.set_key(d.name, key, newv, order=db.PARAM_KEY_ORDER)
            elif d.comment and " ".join(d.comment.split()) != "":
                desc, unit, _ = split_comment(d.comment, d.name, d.value)
                if desc != sec.text("desc") or unit != sec.get("unit"):
                    report.append("  ! %s %s: reviewed entry kept; header comment differs: %s"
                                  % (path, d.name, " ".join(d.comment.split())[:60]))
            if diffs:
                changed += 1
                report.append("  ~ %s %s: %s" % (path, d.name, ", ".join(diffs)))
        last = d.name
    # consistency checks are replaced as a whole
    model_checks = [e for e in model["events"] if e[0] == "check"]
    if [norm(c.get("fail_if")) + "|" + norm(c.get("error")) for c in checks] != \
            [norm(c[1]) + "|" + norm(c[2]) for c in model_checks]:
        for c in checks:
            tdb.remove("check: %s" % c.name)
        tail = None
        for k, c in enumerate(model_checks, 1):
            tdb.insert_after(tail, db.format_section("check: %d" % k,
                                                     [("fail_if", c[1]), ("error", c[2])]))
            tail = "check: %d" % k
        if checks or model_checks:
            report.append("  ~ %s: %d consistency checks" % (path, len(model_checks)))
    if not args.keep:
        for name in known:
            if name not in seen:
                tdb.remove(name)
                removed += 1
                report.append("  - %s %s (no longer in %s)" % (path, name, header))
    if not new_file and model["includes"]:
        head = cur.head
        inc = "\n".join(model["includes"])
        if head is not None and head.get("include") != inc:
            tdb.set_key("file", "include", inc, after="doc")
            report.append("  ~ %s: includes" % path)
    report.append("%s -> %s: %d new, %d changed, %d removed%s" % (
        header, path, added, changed, removed, " (new file)" if new_file else ""))
    if not args.dry_run:
        db.write_text(path, tdb.text())
    return True


def guard_of(header):
    return re.sub(r"[^A-Z0-9]", "_", os.path.basename(header).upper())


def candidate_headers(existing):
    out = []
    for src, _, _, _, _ in KNOWN:
        out.append(src)
    for f in existing:
        h = f.head
        if h is not None:
            out.append(h.get("import") or h.get("header"))
    for top in PARAM_GLOBS:
        for base, subdirs, files in os.walk(os.path.join(db.ROOT, top)):
            subdirs.sort()
            for f in sorted(files):
                if f.endswith("_params.h"):
                    out.append(db.rel(os.path.join(base, f)))
    seen, res = set(), []
    for h in out:
        if h and h not in seen and os.path.exists(os.path.join(db.ROOT, h)):
            seen.add(h)
            res.append(h)
    return res


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("headers", nargs="*", help="headers to import (default: every hand-written one)")
    ap.add_argument("--dry-run", action="store_true", help="report only, write nothing")
    ap.add_argument("--keep", action="store_true",
                    help="keep parameters that are no longer in the header")
    args = ap.parse_args(argv)
    existing = db.load_dir(db.PARAMS_DIR)
    headers = [h.replace("\\", "/") for h in args.headers] or candidate_headers(existing)
    skip_gen = set()
    for f in existing:
        h = f.head
        if h is not None and h.get("header"):
            skip_gen.add(h.get("header"))
    ev = db.context_evaluator()
    faults = fault_names()
    report = []
    done = 0
    for h in headers:
        if import_header(h, existing, ev, faults, args, report):
            done += 1
    for line in report:
        print(line)
    print("import_params: %d hand-written header(s) imported%s" % (
        done, " (dry run)" if args.dry_run else ""))
    if done and not args.dry_run:
        print("next: python tools/gen_params.py")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
