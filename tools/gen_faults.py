#!/usr/bin/env python3
"""Generate the fault catalogues from the fault catalogue database (faults/*.ini).

One database file per catalogue (code space), one section per fault code with its code, name,
severity, text, detail, source subsystem, detection, crew alert, maintenance message, response
and HLRs. The format is described in docs/design/fault-catalogue.md section 1. This script
writes:

    kernel/include/azos/azos_faults.h   kernel catalogue (AZOS_KERNEL_FAULTS X-macro, enum)
    hal/drivers/bus_faults.h            HAL bus fault codes (BP_FLT_*, BP_FAULTS X-macro and
                                        BP_FAULTS_MAINT, the same codes with their maintenance message)
    apps/fcs/include/fcs_faults.h       flight-software fault codes (fcs_fault_t, FCS_FAULTS and
                                        FCS_FAULTS_MAINT)
    groundstation/js/fault_catalogue.js the same catalogues for the ground station
    docs/design/fault-catalogue.md      the tables (between the generated-block markers)

    python tools/gen_faults.py           write the generated files
    python tools/gen_faults.py --check   exit 1 when a generated file is out of date or the
                                         database has an error (CI)

Checks: every entry has a code, severity, text and status; codes are unique within their
catalogue and inside its code range; names are unique across the catalogues; and every
identifier with a catalogue's prefix (AZOS_FLT_, BP_FLT_, FLT_) that the sources use is a fault
of that catalogue (or a parameter, or a name the generator defines).

Plain Python 3.6 or later, standard library only.
"""

import argparse
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import azos_db as db  # noqa: E402

DOC_PATH = "docs/design/fault-catalogue.md"
JS_PATH = "groundstation/js/fault_catalogue.js"
SEVERITIES = [("INFO", "Information only."),
              ("ADVISORY", "Degradation without immediate effect."),
              ("CAUTION", "Degradation that needs attention."),
              ("WARNING", "Loss of a function or of protection."),
              ("FATAL", "Loss of the module.")]
SEV_NAMES = [s for s, _ in SEVERITIES]
CAT_KEYS = {"header", "guard", "template", "prefix", "xmacro", "enum_type", "none", "dal",
            "space", "import", "brief", "doc", "code_min", "code_max", "width", "code_type",
            "reserved", "llr", "trace"}
FAULT_KEYS = {"code", "severity", "log_sev", "text", "detail", "source", "detection", "alert",
              "maint", "response", "hlr", "status"}
REQUIRED = ("code", "severity", "text", "source", "status")
TEMPLATES = ("kernel", "enum", "defines")
GENERATED_NAMES = {"AZOS_FLT_END_"}


class Fault(object):
    def __init__(self, f, sec):
        self.file, self.sec, self.name = f, sec, sec.name
        self.code = None


def load():
    files = db.load_dir(db.FAULTS_DIR)
    errors, warnings = [], []
    faults = []
    for f in files:
        errors.extend(f.errors)
        head = f.head
        if head is None or head.kind != "catalogue" or f.sections[0] is not head:
            errors.append("%s:1: the first section must be [catalogue]" % f.path)
            continue
        for k in head.keys:
            if k not in CAT_KEYS:
                errors.append("%s: unknown key '%s' in [catalogue]" % (head.where(f, k), k))
        for k in ("header", "guard", "template", "prefix", "xmacro"):
            if not head.get(k):
                errors.append("%s: [catalogue] has no %s" % (head.where(f), k))
        if head.get("template") not in TEMPLATES:
            errors.append("%s: template is one of %s" % (head.where(f, "template"),
                                                         ", ".join(TEMPLATES)))
        if head.get("template") == "enum" and not head.get("enum_type"):
            errors.append("%s: an enum catalogue needs enum_type" % head.where(f))
        lo = parse_int(head.get("code_min")) if head.get("code_min") else 1
        hi = parse_int(head.get("code_max")) if head.get("code_max") else None
        width = parse_int(head.get("width")) if head.get("width") else None
        ctype = head.get("code_type")
        if ctype:
            if ctype not in db.INT_TYPES or not ctype.startswith("azos_u"):
                errors.append("%s: code_type is an unsigned project type (azos_u8 .. azos_u32)"
                              % head.where(f, "code_type"))
            elif width and db.INT_TYPES[ctype][1] != width:
                errors.append("%s: code_type %s is not %d bits wide (width)"
                              % (head.where(f, "code_type"), ctype, width))
            elif hi is not None and hi >= (1 << db.INT_TYPES[ctype][1]):
                errors.append("%s: code_max does not fit code_type %s"
                              % (head.where(f, "code_max"), ctype))
        reserved = reserved_ranges(head.get("reserved"))
        codes = {}
        for s in f.sections:
            if s.kind == "group":
                for k in s.keys:
                    if k != "doc":
                        errors.append("%s: unknown key '%s' in a group" % (s.where(f, k), k))
                continue
            if s.kind != "item":
                if s.kind != "catalogue":
                    errors.append("%s: unexpected [%s]" % (s.where(f), s.name))
                continue
            flt = Fault(f, s)
            faults.append(flt)
            for k in s.keys:
                if k not in FAULT_KEYS:
                    errors.append("%s: unknown key '%s' in [%s]" % (s.where(f, k), k, s.name))
            for k in REQUIRED:
                if not s.get(k).strip():
                    errors.append("%s: [%s] has no %s" % (s.where(f), s.name, k))
            if not s.name.startswith(head.get("prefix")):
                errors.append("%s: %s does not start with the catalogue prefix %s"
                              % (s.where(f), s.name, head.get("prefix")))
            if s.get("severity") not in SEV_NAMES:
                errors.append("%s: severity is one of %s" % (s.where(f, "severity"),
                                                             ", ".join(SEV_NAMES)))
            if s.get("status") not in db.STATUSES:
                errors.append("%s: status is one of %s" % (s.where(f, "status"),
                                                           ", ".join(db.STATUSES)))
            code = parse_int(s.get("code"))
            if code is None:
                errors.append("%s: code is a decimal or 0x hexadecimal number" % s.where(f, "code"))
                continue
            flt.code = code
            if code in codes:
                errors.append("%s: code %s of %s already used by %s" % (
                    s.where(f, "code"), s.get("code"), s.name, codes[code]))
            codes[code] = s.name
            if code < lo or (hi is not None and code > hi):
                errors.append("%s: code %s of %s outside the catalogue range %s .. %s" % (
                    s.where(f, "code"), s.get("code"), s.name, head.get("code_min") or "1",
                    head.get("code_max") or "-"))
            for a, b in reserved:
                if a <= code <= b:
                    errors.append("%s: code %d of %s is in the reserved range %d-%d (%s)" % (
                        s.where(f, "code"), code, s.name, a, b, head.where(f, "reserved")))
            if width and code >= (1 << width):
                warnings.append("%s: code %d of %s does not fit the %d-bit code of this log"
                                % (s.where(f, "code"), code, s.name, width))
            for h in s.get("hlr").split():
                if h != "?" and not re.match(r"^HLR-[A-Z]+-\d{3}$", h):
                    errors.append("%s: '%s' is not an HLR ID" % (s.where(f, "hlr"), h))
    seen = {}
    for flt in faults:
        if flt.name in seen:
            errors.append("%s: %s already defined at %s" % (flt.sec.where(flt.file), flt.name,
                                                            seen[flt.name]))
        seen[flt.name] = flt.sec.where(flt.file)
    return files, faults, errors, warnings


def reserved_ranges(text):
    """[(first, last)] of 'a-b' (or single codes) before the first ':' of a reserved key."""
    out = []
    for tok in re.split(r"[,\s]+", (text or "").split(":")[0]):
        m = re.match(r"^(0x[0-9A-Fa-f]+|\d+)(?:-(0x[0-9A-Fa-f]+|\d+))?$", tok)
        if m:
            a = parse_int(m.group(1))
            out.append((a, parse_int(m.group(2)) if m.group(2) else a))
    return out


def parse_int(t):
    t = (t or "").strip()
    try:
        if t.lower().startswith("0x"):
            return int(t, 16)
        return int(t)
    except ValueError:
        return None


def check_hlrs(faults, errors):
    """Every HLR named by a fault exists in the SRS."""
    srs = db.read_text("docs/do178c/SRS-HLR.md")
    known = set(re.findall(r"^###\s+(HLR-[A-Z]+-\d{3})", srs, re.M))
    for flt in faults:
        for h in flt.sec.get("hlr").split():
            if h != "?" and h not in known:
                errors.append("%s: %s names %s, which is not in SRS-HLR.md"
                              % (flt.sec.where(flt.file, "hlr"), flt.name, h))


def check_usage(files, faults, errors):
    """Identifiers with a catalogue prefix used in the sources must be in that catalogue."""
    names = {flt.name for flt in faults}
    params = set()
    for f in db.load_dir(db.PARAMS_DIR):
        params.update(s.name for s in f.items())
    generated = {f.head.get("header") for f in files if f.head}
    known = names | params | GENERATED_NAMES
    for f in files:
        if f.head and f.head.get("none"):
            known.add(f.head.get("none"))
    prefixes = [(f.head.get("prefix"), f.path) for f in files if f.head]
    for path, code in db.source_texts().items():
        if path in generated:
            continue
        for prefix, dbpath in prefixes:
            for m in re.finditer(r"\b(%s\w+)\b" % re.escape(prefix), code):
                n = m.group(1)
                if n not in known:
                    line = code.count("\n", 0, m.start()) + 1
                    errors.append("%s:%d: %s is not in the fault catalogue %s (add it there)"
                                  % (path, line, n, dbpath))
                    known.add(n)


# ---- C headers -------------------------------------------------------------------------------

def c_string(s):
    return '"%s"' % s.replace("\\", "\\\\").replace('"', '\\"')


def code_c(flt, suffix="u"):
    t = flt.sec.get("code").strip()
    return t + suffix


def fault_comment(flt):
    s = flt.sec
    t = s.text("text").rstrip(".") + "."
    if s.get("detail"):
        t += " Detail: %s." % s.text("detail").rstrip(".")
    return t


def head_block(f, path, brief_default):
    head = f.head
    out = ["/* %s. */" % db.banner(f.path, db.GEN_FAULTS), "/**",
           " * @file %s" % os.path.basename(path)]
    out.extend(db.wrap_words(head.text("brief") or brief_default, 100, " * @brief ",
                             " *        "))
    if head.get("doc"):
        out.append(" *")
        out.extend(db.doc_lines(head.get("doc")))
    out.append(" *")
    out.extend(db.c_comment_lines(
        "Code space: %s. Every code, its severity, text, detection, crew alert and maintenance "
        "message is defined in %s; change it there and run python %s "
        "(docs/design/fault-catalogue.md)." % (head.text("space"), f.path, db.GEN_FAULTS)))
    out.append(" */")
    return out


def xmacro_lines(f, faults, comment, llr=None):
    head = f.head
    out = ["", "/**"] + db.c_comment_lines(comment)
    if llr:
        out.append(" *")
        out.extend(llr)
    out.append(" */")
    rows = ["#define %s(X)" % head.get("xmacro")]
    suffix = "u"
    for flt in faults:
        first = "    X(%s, %s, AZOS_SEV_%s," % (flt.name, code_c(flt, suffix), flt.sec.get("severity"))
        raw = flt.sec.text("text")
        text = c_string(raw)
        if len(first) + 1 + len(text) + 1 <= 97:
            rows.append(first + " " + text + ")")
        else:
            rows.append(first)
            # long texts as adjacent string literals (the compiler joins them)
            chunks = db.wrap_words(raw, 96 - 6 - 3, "", "")
            for k, ch in enumerate(chunks):
                last = k + 1 == len(chunks)
                rows.append("      %s%s" % (c_string(ch + ("" if last else " ")),
                                           ")" if last else ""))
    width = max(len(r) for r in rows) + 1
    width = max(width, 100 - 1)
    for k, r in enumerate(rows):
        if k + 1 < len(rows):
            out.append(r.ljust(width) + "\\")
        else:
            out.append(r)
    return out


def has_maint(faults):
    """Every entry of the catalogue has a maintenance message (the FCS and HAL catalogues)."""
    return bool(faults) and all(flt.sec.get("maint") for flt in faults)


def maint_name(f):
    """Name of the X-macro of maintenance messages: the catalogue's X-macro + _MAINT."""
    return f.head.get("xmacro") + "_MAINT"


def maint_text(f):
    """The sentence the catalogue's LLR adds for its maintenance X-macro, or ''."""
    return " %s shall list the same faults in the same order with their maintenance message." \
        % maint_name(f)


def maint_xmacro_lines(f, faults):
    """X(name, code, maintenance message) of every fault: the names the maintenance page, the
    maintenance port and the bus monitor show (sim/devices/busmon.c, fcs_maint.c)."""
    out = ["", "/**"] + db.c_comment_lines(
        "The codes above as X(name, code, maintenance message): the name the maintenance port, the "
        "maintenance page and the bus monitor show (maint in %s)." % f.path) + [" */"]
    rows = ["#define %s(X)" % maint_name(f)]
    for flt in faults:
        rows.append("    X(%s, %s, %s)" % (flt.name, code_c(flt), c_string(flt.sec.text("maint"))))
    width = max(max(len(r) for r in rows) + 1, 100 - 1)
    for k, r in enumerate(rows):
        out.append(r.ljust(width) + "\\" if k + 1 < len(rows) else r)
    return out


def llr_lines(f, text):
    """@llr and @trace tags of a generated catalogue (the requirement ID from [catalogue] llr)."""
    head = f.head
    if not head.get("llr"):
        return []
    # trace.py reads wrapped @llr text from lines indented by at least two spaces
    out = db.wrap_words("@llr %s %s" % (head.get("llr"), text), 100, " * ", " *      ")
    out.append(" * @trace %s" % (head.get("trace") or "?"))
    return out


def gen_kernel(f, faults):
    head = f.head
    path = head.get("header")
    out = head_block(f, path, "Central fault catalogue of the AZOS kernel.")
    guard = head.get("guard")
    out += ["#ifndef %s" % guard, "#define %s" % guard, "",
            '#include "azos/azos_types.h"', '#include "azos/azos_fault_params.h"', "",
            "/** Fault severity. */", "typedef enum {"]
    for k, (s, meaning) in enumerate(SEVERITIES):
        first = "    AZOS_SEV_%s%s," % (s, " = 0" if k == 0 else "")
        out.append("%-24s/**< %s */" % (first, meaning))
    out.append("%-24s/**< Number of severities. */" % "    AZOS_SEV_COUNT")
    out += ["} azos_severity_t;", "",
            "/** One catalogue entry. */",
            "typedef struct {",
            "    azos_u16 code;            /**< Fault code. */",
            "    azos_u8 severity;         /**< azos_severity_t. */",
            "    const azos_char *name;    /**< Symbolic name. */",
            "    const azos_char *meaning; /**< Meaning and content of the detail field. */",
            "} azos_fault_def_t;", "",
            "/** Expand a catalogue entry into an enumeration constant. */",
            "#define AZOS_FAULT_ENUM(name, code, sev, text) name = (code),",
            "/** Expand a catalogue entry into an azos_fault_def_t initialiser. */",
            "#define AZOS_FAULT_DEF(name, code, sev, text) "
            "{ (code), (azos_u8)(sev), #name, (text) },"]
    out += xmacro_lines(f, faults, "Kernel catalogue: X(name, code, severity, meaning).",
                        llr_lines(f, "%s shall list every fault of the kernel catalogue %s, in its "
                                  "order, with the code, severity and meaning written there."
                                  % (head.get("xmacro"), f.path)))
    out += ["", "/** Kernel fault codes. */",
            "enum { %s(AZOS_FAULT_ENUM) AZOS_FLT_END_ };" % head.get("xmacro"), "",
            "#endif /* %s */" % guard]
    return "\n".join(out) + "\n"


def groups_of(f):
    """[(group section or None, [fault sections])] in file order."""
    out = [(None, [])]
    for s in f.sections:
        if s.kind == "group":
            out.append((s, []))
        elif s.kind == "item":
            out[-1][1].append(s)
    return [g for g in out if g[1]]


def member_lines(decl, comment, indent, width=100, col=34):
    """'decl /**< comment */' on one line when it fits, else the comment above the member."""
    one = "%-*s /**< %s */" % (col - 1, decl, comment) if len(decl) < col - 1 else \
        "%s /**< %s */" % (decl, comment)
    if len(one) <= width:
        return [one]
    short = "%s/** %s */" % (indent, comment)
    if len(short) <= width:
        return [short, decl]
    return ["%s/**" % indent] + db.c_comment_lines(comment, width, indent + " * ") + \
        ["%s */" % indent, decl]


def group_lines(group, indent):
    """Comment of a group: its doc when it has one, else its title."""
    text = group.text("doc") or group.name
    lines = db.wrap_words(text, 100 - 3, indent + "/* ", indent + "   ")
    lines[-1] += " */"
    return lines


def gen_enum(f, faults):
    head = f.head
    path = head.get("header")
    by = {flt.name: flt for flt in faults}
    out = head_block(f, path, "Fault codes of the flight software.")
    guard = head.get("guard")
    out += ["#ifndef %s" % guard, "#define %s" % guard, ""]
    ctype = head.get("code_type")
    if ctype:
        out += ["#include \"azos/azos_types.h\"", ""]
    out += ["/** Fault codes recorded in the fault log. */", "typedef enum {"]
    none = head.get("none")
    entries = []
    if none:
        entries.append((None, "%s = 0" % none, "No fault."))
    for group, secs in groups_of(f):
        for k, s in enumerate(secs):
            flt = by[s.name]
            entries.append((group if k == 0 else None,
                            "%s = %s" % (flt.name, s.get("code").strip()), fault_comment(flt)))
    for k, (group, decl, cm) in enumerate(entries):
        if group is not None:
            out.extend(group_lines(group, "    "))
        comma = "," if k + 1 < len(entries) else ""
        out.extend(member_lines("    %s%s" % (decl, comma), cm, "    "))
    out.append("} %s;" % head.get("enum_type"))
    if ctype:
        bits = db.INT_TYPES[ctype][1]
        name = re.sub(r"_t$", "", head.get("enum_type")) + "_code_t"
        out += ["", "/**"] + db.c_comment_lines(
            "A code of %s as it is stored (fault log entries, NVM fault records): %d bits, so "
            "codes up to %s (code_type in %s)." % (head.get("enum_type"), bits,
                                                   head.get("code_max"), f.path)) + \
            [" */", "typedef %s %s;" % (ctype, name)]
    maint = has_maint(faults)
    out += xmacro_lines(f, faults, "The codes above as X(name, code, severity, text), for tables "
                        "of names and severities (severity on the AZOS scale of azos_faults.h).",
                        llr_lines(f, "%s and %s shall define every fault of %s with the code "
                                  "written there, and %s shall list them in its order with their "
                                  "severity and text.%s" % (head.get("enum_type"), head.get("xmacro"),
                                                            f.path, head.get("xmacro"),
                                                            maint_text(f) if maint else "")))
    if maint:
        out += maint_xmacro_lines(f, faults)
    out += ["", "#endif /* %s */" % guard]
    return "\n".join(out) + "\n"


def gen_defines(f, faults):
    head = f.head
    path = head.get("header")
    by = {flt.name: flt for flt in faults}
    out = head_block(f, path, "Fault codes.")
    guard = head.get("guard")
    out += ["#ifndef %s" % guard, "#define %s" % guard]
    for group, secs in groups_of(f):
        out.append("")
        if group is not None:
            out.append(db.group_comment(group.name))
            if group.get("doc"):
                out.append("")
                out.append("/*")
                out.extend(db.c_comment_lines(group.get("doc"), 100, " * "))
                out.append(" */")
            out.append("")
        for s in secs:
            flt = by[s.name]
            out.extend(member_lines("#define %s %s" % (flt.name, code_c(flt)), fault_comment(flt),
                                    "", col=40))
    maint = has_maint(faults)
    out += xmacro_lines(f, faults, "The codes above as X(name, code, severity, text).",
                        llr_lines(f, "The %s codes and %s shall define every fault of %s with "
                                  "the code written there, and %s shall list them in its order "
                                  "with their severity and text.%s" % (
                                      head.get("prefix") + "*", head.get("xmacro"), f.path,
                                      head.get("xmacro"), maint_text(f) if maint else "")))
    if maint:
        out += maint_xmacro_lines(f, faults)
    out += ["", "#endif /* %s */" % guard]
    return "\n".join(out) + "\n"


# ---- Ground station --------------------------------------------------------------------------

def js_str(s):
    return "'%s'" % (s or "").replace("\\", "\\\\").replace("'", "\\'")


def gen_js(files, faults):
    out = ["// %s." % db.banner("faults/", db.GEN_FAULTS),
           "// Fault catalogues of AZOS for the ground station: code -> name, severity, text, "
           "crew alert and",
           "// maintenance message, one table per code space (docs/design/fault-catalogue.md).",
           "",
           "/** Severities of the AZOS fault log, lowest first. */",
           "export const SEVERITIES = Object.freeze([%s]);" % ", ".join(js_str(s) for s in SEV_NAMES),
           "",
           "/** Catalogues by id: code space and the faults by code. */",
           "export const FAULT_CATALOGUES = Object.freeze({"]
    for f in files:
        cid = os.path.splitext(os.path.basename(f.path))[0]
        out.append("  %s: Object.freeze({" % cid)
        out.append("    space: %s," % js_str(f.head.text("space")))
        out.append("    codes: Object.freeze({")
        for flt in faults:
            if flt.file is not f:
                continue
            s = flt.sec
            out.append("      %s: { name: %s, sev: %s, text: %s, detail: %s, alert: %s, maint: %s },"
                       % (s.get("code").strip(), js_str(flt.name), js_str(s.get("severity")),
                          js_str(s.text("text")), js_str(s.text("detail")),
                          js_str("" if s.text("alert") == "none" else s.text("alert")),
                          js_str(s.text("maint"))))
        out.append("    }),")
        out.append("  }),")
    out += ["});", "",
            "/** The entry of a code in a catalogue ('kernel', 'hal_bus', 'fcs'), or null. */",
            "export function faultInfo(catalogue, code) {",
            "  const c = FAULT_CATALOGUES[catalogue];",
            "  return (c && c.codes[code]) || null;",
            "}", "",
            "/** Display name of a code: the maintenance message, else the symbolic name. */",
            "export function faultName(catalogue, code) {",
            "  const f = faultInfo(catalogue, code);",
            "  if (!f) return `0x${Number(code).toString(16).padStart(4, '0').toUpperCase()}`;",
            "  return f.maint || f.name;",
            "}", ""]
    return "\n".join(out)


# ---- Document --------------------------------------------------------------------------------

def gen_doc(files, faults, text):
    rows = []
    tot = [0, 0, 0, 0]
    for f in files:
        fs = [x for x in faults if x.file is f]
        st = [sum(1 for x in fs if x.sec.get("status") == k) for k in db.STATUSES]
        rows.append([db.md_code(f.path), db.md_code(f.head.get("header")),
                     db.md_cell(f.head.text("space")), str(len(fs))] + [str(n) for n in st] +
                    [db.md_cell(f.head.text("reserved") or "-")])
        tot[0] += len(fs)
        for k in range(3):
            tot[k + 1] += st[k]
    rows.append(["**total**", "", "", str(tot[0]), str(tot[1]), str(tot[2]), str(tot[3]), ""])
    summary = db.md_table(["Database file", "Generated header", "Code space", "Codes", "Assumed",
                           "Imported", "Reviewed", "Reserved"], rows)
    by_sev = {s: sum(1 for x in faults if x.sec.get("severity") == s) for s in SEV_NAMES}
    summary += ["", "Severities: " + ", ".join("%s %d" % (s, by_sev[s]) for s in SEV_NAMES) + "."]
    text = db.replace_generated(text, "fault-summary", db.GEN_FAULTS, summary)
    tables = []
    for f in files:
        fs = [x for x in faults if x.file is f]
        tables.append("### %s" % f.path)
        tables.append("")
        tables.append("Header `%s`; %s; %d codes." % (f.head.get("header"),
                                                       db.md_cell(f.head.text("space")), len(fs)))
        tables.append("")
        rows = []
        for x in sorted(fs, key=lambda y: y.code):
            s = x.sec
            text_ = s.text("text")
            if s.text("detail"):
                text_ += " Detail: " + s.text("detail") + "."
            rows.append([db.md_code(s.get("code")), db.md_code(x.name), s.get("severity"),
                         db.md_cell(text_), db.md_cell(s.text("alert")),
                         db.md_cell(s.text("maint")), db.md_cell(s.text("detection")),
                         db.md_cell(s.text("response") or "-"), db.md_cell(s.text("hlr")),
                         s.get("status")])
        tables.extend(db.md_table(["Code", "Name", "Severity", "Text", "Crew alert", "Maintenance",
                                   "Detection", "Response", "HLR", "Status"], rows))
        tables.append("")
    text = db.replace_generated(text, "fault-tables", db.GEN_FAULTS, tables)
    return text


TEST_TABLE = "tests/unit/faults_table.h"


def include_of(path):
    for d in ("kernel/include/", "apps/fcs/include/", "apps/vision/include/", "apps/backup/", "apps/monitor/", "apps/ecu/", "hal/drivers/"):
        if path.startswith(d):
            return path[len(d):]
    return path


def gen_test_table(files, faults):
    """Every fault of the database with the code the compiler sees (tests/unit/test_params.c)."""
    out = ["/* %s. */" % db.banner("faults/", db.GEN_FAULTS), "/**",
           " * @file faults_table.h",
           " * @brief Every fault code of the database as the compiler sees it, with the code,",
           " *        severity and text the database gives (tests/unit/test_params.c).",
           " */",
           "#ifndef FAULTS_TABLE_H", "#define FAULTS_TABLE_H", ""]
    for f in files:
        out.append('#include "%s"' % include_of(f.head.get("header")))
    out += ["",
            "/** One fault: catalogue, name, compiled code, database code, severity, text and",
            "    maintenance message (\"\" when the entry has none). */",
            "typedef struct {",
            "    const char *catalogue;",
            "    const char *name;",
            "    unsigned long c_code;",
            "    unsigned long db_code;",
            "    int db_sev;",
            "    const char *db_text;",
            "    const char *db_maint;",
            "} flt_row_t;", "",
            "/** Faults checked by the unit tests, in database order per catalogue. */",
            "static const flt_row_t k_fault_rows[] = {"]
    for x in faults:
        cid = os.path.splitext(os.path.basename(x.file.path))[0]
        out.append('    { "%s", "%s", (unsigned long)(%s), %dul, %d, %s, %s },'
                   % (cid, x.name, x.name, x.code, SEV_NAMES.index(x.sec.get("severity")),
                      c_string(x.sec.text("text")), c_string(x.sec.text("maint") or "")))
    out += ["};", "", "/** Number of rows of k_fault_rows. */",
            "#define FAULT_ROWS %du" % len(faults), "",
            "#endif /* FAULTS_TABLE_H */"]
    return "\n".join(out) + "\n"


def main(argv):
    ap = argparse.ArgumentParser(description="Generate the fault catalogues.")
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)
    files, faults, errors, warnings = load()
    if not errors:
        check_hlrs(faults, errors)
        check_usage(files, faults, errors)
    changed = []
    if not errors:
        for f in files:
            fs = [x for x in faults if x.file is f]
            t = f.head.get("template")
            gen = {"kernel": gen_kernel, "enum": gen_enum, "defines": gen_defines}[t]
            db.sync_file(f.head.get("header"), gen(f, fs), args.check, changed)
        db.sync_file(JS_PATH, gen_js(files, faults), args.check, changed)
        db.sync_file(TEST_TABLE, gen_test_table(files, faults), args.check, changed)
        old = db.read_text(DOC_PATH) if os.path.exists(os.path.join(db.ROOT, DOC_PATH)) else \
            "# Fault catalogue\n"
        db.sync_file(DOC_PATH, gen_doc(files, faults, old), args.check, changed)
    for w in warnings:
        print("gen_faults: warning: " + w)
    for e in errors:
        print("gen_faults: error: " + e)
    n_assumed = sum(1 for x in faults if x.sec.get("status") == "assumed")
    print("gen_faults: %d catalogues, %d fault codes (%d assumed)" % (len(files), len(faults),
                                                                       n_assumed))
    if errors:
        return 1
    if args.check:
        if changed:
            for c in changed:
                print("gen_faults: out of date: %s" % c)
            print("gen_faults: FAILED: run python tools/gen_faults.py and commit the result")
            return 1
        print("gen_faults: OK (generated files in step with the database)")
        return 0
    for c in changed:
        print("wrote %s" % c)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
