#!/usr/bin/env python3
"""Generate the alert advice table from the alert advice database (advice/*.ini).

One entry per crew-alerting (CAS) message of the flight software: why the alert is on, what the
pilot does (at most three steps), the source of the procedure, and optionally the injected failures
and fault records that name its direct cause and the live values worth showing. The format is
described in docs/design/alert-advice.md section 1. This script writes:

    sim/advice_table.h, sim/advice_table.c   the table the simulator serves with the status
                                             (sim/advice.c), in the order of the CAS table
    docs/design/alert-advice.md              the sources and the tables (between the generated-block
                                             markers)

    python tools/gen_advice.py           write the generated files
    python tools/gen_advice.py --check   exit 1 when a generated file is out of date or the
                                         database has an error (CI, make params-check)

Checks: every message of the CAS table (apps/fcs/src/fcs_lane.c k_cas) has exactly one entry and
every entry a message of that table, with the same text; an entry's section is named after its
message; "why" is one short sentence and "do" one to three short steps; each source, fault code
(faults/fcs.ini), parameter (params/*.ini) and signal (sim/sitl_main.c) it names exists.

Plain Python 3.6 or later, standard library only.
"""

import argparse
import fnmatch
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import azos_db as db  # noqa: E402

ADVICE_DIR = "advice"
GEN_ADVICE = "tools/gen_advice.py"
FAULTS_DB = "faults/fcs.ini"
DOC_HOW = 'docs/design/alert-advice.md, "How to add an alert"'

WHY_MAX = 110       # characters of a "why" (one line of the overlay card at 1080p)
STEP_MAX = 84       # characters of one step of a "do"
STEPS_MAX = 3
CAUSE_WHY_MAX = 100
LABEL_MAX = 12
VALUES_MAX = 4

FILE_KEYS = {"table", "doc", "cas", "signals", "brief"}
SRC_KEYS = {"short", "title", "ref", "used"}
ENTRY_KEYS = {"message", "why", "do", "source", "cause", "fault", "values", "follows"}
ENTRY_REQUIRED = ("message", "why", "do", "source")
SRC_PREFIX = "SRC_"
LEVELS = ("WARNING", "CAUTION", "ADVISORY")
# first word of the text of an injected failure (status "injected": sim/sitl_main.c injected_list)
INJECT_WORDS = ("eng", "hyd", "act", "mce", "tr", "lane", "bus", "fuel", "oil", "chip", "freewheel",
                "vib", "imu", "ahrs", "air", "radalt", "gnss", "incept", "lvdt", "nr", "pitot",
                "static", "tat", "mag", "imu_hw", "elec", "common", "bcu", "mon")
LIMIT_KINDS = {"min": "ADVICE_LIMIT_MIN", "max": "ADVICE_LIMIT_MAX"}


def slug(message):
    """Section name of a message: its text in upper case, other characters as one underscore."""
    return "_".join(re.findall(r"[A-Za-z0-9]+", message)).upper()


def cas_table(path):
    """[(text, level)] of the CAS table k_cas, in its order; None when it is not found."""
    full = os.path.join(db.ROOT, path)
    if not os.path.isfile(full):
        return None
    m = re.search(r"k_cas\[CAS_COUNT\]\s*=\s*\{(.*?)\n\};", db.read_text(path), re.S)
    if not m:
        return None
    return re.findall(r'\{\s*"([^"]+)"\s*,\s*CAS_(WARNING|CAUTION|ADVISORY)\s*\}', m.group(1))


def signal_patterns(path):
    """Regular expressions of the signal names the simulator sends (sim/sitl_main.c): literal
    names and the formats of the names built with snprintf; None when the file is not there."""
    full = os.path.join(db.ROOT, path)
    if not os.path.isfile(full):
        return None
    text = db.read_text(path)
    names = set(re.findall(r'"((?:sim|fcs|fms|obs|act)\.[A-Za-z0-9_.%]+)"', text))
    for prefix, macro in (("raw%c.", "RN"), ("lane%c.", "LN")):
        names.update(prefix + s for s in re.findall(r'\b%s\("([A-Za-z0-9_]+)"\)' % macro, text))
    out = []
    for n in sorted(names):
        rx = re.escape(n).replace("%d", r"\d+").replace("%c", "[A-Za-z]").replace("%s", r"\w+")
        out.append(re.compile("^" + rx + "$"))
    return out


def include_of(header):
    """How a C file of the simulator includes a generated header."""
    for d in ("kernel/include/", "apps/fcs/include/", "hal/include/", "hal/drivers/", "sim/",
              "ports/host/"):
        if header.startswith(d):
            return header[len(d):]
    return header


def param_headers():
    """{parameter name: header that defines it} of the parameter database."""
    out = {}
    for f in db.load_dir(db.PARAMS_DIR):
        head = f.head
        if head is None or not head.get("header"):
            continue
        for s in f.items():
            out[s.name] = head.get("header")
    return out


def fault_names():
    """[(name, code)] of the FCS fault catalogue, in its order ([] when it is not there)."""
    full = os.path.join(db.ROOT, FAULTS_DB)
    if not os.path.isfile(full):
        return []
    return [(s.name, s.get("code").strip()) for s in db.parse_db(FAULTS_DB).items()]


class Entry(object):
    def __init__(self, f, sec):
        self.file, self.sec, self.name = f, sec, sec.name
        self.message = sec.text("message")
        self.level = ""
        self.why = sec.text("why")
        self.steps = []
        self.sources = []     # [(SRC id, detail)]
        self.causes = []      # [(pattern, why or "")]
        self.faults = []      # [(FLT name, lo, hi)]; lo -1: any detail
        self.values = []      # [(label, signal, unit, kind or "", parameter or "")]
        self.follows = []     # [message]: alerts this one is a consequence of


def lines_of(sec, key):
    return [l.strip() for l in sec.get(key).split("\n") if l.strip()]


def template(text, level):
    """The lines a missing message needs, for the error message."""
    return ("    Add to %s/cas.ini, in the group that fits (level: %s):\n"
            "        [%s]\n"
            "        message   = %s\n"
            "        why       = <what the aircraft has detected: one short sentence, plain words>\n"
            "        do        = <first step, in the imperative>\n"
            "            <second step>\n"
            "            <third step (three at most)>\n"
            "        source    = SRC_AZOS: <the requirement or parameter that makes the action right here>\n"
            "            SRC_HFH: <section of the handbook the procedure comes from, if any>\n"
            "    optional: cause (injected failures), fault (FLT_ codes), values (live values),\n"
            "    follows (the alert this one is a consequence of); then run\n"
            "    python %s and commit advice/, sim/advice_table.[ch] and docs/design/alert-advice.md\n"
            "    (%s)." % (ADVICE_DIR, level.lower(), slug(text), text, GEN_ADVICE, DOC_HOW))


def load():
    files = db.load_dir(ADVICE_DIR)
    errors = []
    sources, entries = [], []
    head = None
    for f in files:
        errors.extend(f.errors)
        for s in f.sections:
            if s.kind == "file":
                if head is not None:
                    errors.append("%s: a second [file] (one per database)" % s.where(f))
                head = (f, s)
                for k in s.keys:
                    if k not in FILE_KEYS:
                        errors.append("%s: unknown key '%s' in [file]" % (s.where(f, k), k))
            elif s.kind == "group":
                for k in s.keys:
                    if k != "doc":
                        errors.append("%s: unknown key '%s' in a group" % (s.where(f, k), k))
            elif s.kind == "item" and s.name.startswith(SRC_PREFIX):
                for k in s.keys:
                    if k not in SRC_KEYS:
                        errors.append("%s: unknown key '%s' in [%s]" % (s.where(f, k), k, s.name))
                for k in ("short", "title", "ref", "used"):
                    if not s.text(k):
                        errors.append("%s: source [%s] has no %s" % (s.where(f), s.name, k))
                sources.append((f, s))
            elif s.kind == "item":
                entries.append(Entry(f, s))
            else:
                errors.append("%s: unexpected [%s]" % (s.where(f), s.name))
    if head is None:
        errors.append("%s: no [file] section (table, doc, cas, signals)" % ADVICE_DIR)
        return None, sources, entries, errors
    for k in ("table", "doc", "cas"):
        if not head[1].get(k):
            errors.append("%s: [file] has no %s" % (head[1].where(head[0]), k))
    return head, sources, entries, errors


def check_entry(e, src_ids, faults, params, signals, errors):
    f, s = e.file, e.sec
    for k in s.keys:
        if k not in ENTRY_KEYS:
            errors.append("%s: unknown key '%s' in [%s]" % (s.where(f, k), k, s.name))
    for k in ENTRY_REQUIRED:
        if not s.text(k):
            errors.append("%s: [%s] has no %s" % (s.where(f), s.name, k))
    if e.message and s.name != slug(e.message):
        errors.append("%s: the section of the message \"%s\" is named [%s], not [%s]"
                      % (s.where(f), e.message, slug(e.message), s.name))
    if e.why:
        if "\n" in s.get("why").strip() and len(e.why) > WHY_MAX:
            pass  # reported as too long below
        if len(e.why) > WHY_MAX:
            errors.append("%s: why of [%s] has %d characters, at most %d (one line for a pilot)"
                          % (s.where(f, "why"), s.name, len(e.why), WHY_MAX))
        if not e.why.endswith("."):
            errors.append("%s: why of [%s] is one sentence ending with a full stop"
                          % (s.where(f, "why"), s.name))
    e.steps = lines_of(s, "do")
    if len(e.steps) > STEPS_MAX:
        errors.append("%s: do of [%s] has %d steps, at most %d (one per line)"
                      % (s.where(f, "do"), s.name, len(e.steps), STEPS_MAX))
    for st in e.steps:
        if len(st) > STEP_MAX:
            errors.append("%s: a step of [%s] has %d characters, at most %d: \"%s\""
                          % (s.where(f, "do"), s.name, len(st), STEP_MAX, st))
        if not st.endswith(".") or not st[0].isupper():
            errors.append("%s: a step of [%s] starts with a capital and ends with a full stop: "
                          "\"%s\"" % (s.where(f, "do"), s.name, st))
    for line in lines_of(s, "source"):
        m = re.match(r"^(%s[A-Z0-9_]+)\s*:\s*(.+)$" % SRC_PREFIX, line)
        if not m:
            errors.append("%s: source of [%s]: each line is '%sID: where in it', got \"%s\""
                          % (s.where(f, "source"), s.name, SRC_PREFIX, line))
        elif m.group(1) not in src_ids:
            errors.append("%s: source %s of [%s] is not a [%s...] section of the database"
                          % (s.where(f, "source"), m.group(1), s.name, SRC_PREFIX))
        else:
            e.sources.append((m.group(1), m.group(2).strip()))
    for line in lines_of(s, "cause"):
        pat, _, why = line.partition(":")
        pat, why = " ".join(pat.split()), why.strip()
        words = pat.split()
        if not words or not all(re.match(r"^(\*|[A-Za-z0-9_]+)$", w) for w in words):
            errors.append("%s: cause of [%s]: a pattern is words of an injected failure, * for any "
                          "word, got \"%s\"" % (s.where(f, "cause"), s.name, pat))
            continue
        if words[0] not in INJECT_WORDS:
            errors.append("%s: cause of [%s]: \"%s\" is not the first word of an injected failure "
                          "(%s)" % (s.where(f, "cause"), s.name, words[0], ", ".join(INJECT_WORDS)))
        if len(why) > CAUSE_WHY_MAX or why.endswith("."):
            errors.append("%s: cause of [%s]: the text after ':' has at most %d characters and no "
                          "full stop: \"%s\"" % (s.where(f, "cause"), s.name, CAUSE_WHY_MAX, why))
        e.causes.append((pat, why))
    names = [n for n, _ in faults]
    for tok in re.split(r"[,\s]+", s.get("fault").strip()):
        if not tok:
            continue
        m = re.match(r"^([A-Z][A-Z0-9_*]*)(?::(\d+)(?:-(\d+))?)?$", tok)
        if not m:
            errors.append("%s: fault of [%s]: '%s' is not NAME, NAME:detail or NAME:first-last"
                          % (s.where(f, "fault"), s.name, tok))
            continue
        lo = int(m.group(2)) if m.group(2) else -1
        hi = int(m.group(3)) if m.group(3) else lo
        if hi < lo or hi > 255:
            errors.append("%s: fault of [%s]: details of '%s' are first-last within 0..255"
                          % (s.where(f, "fault"), s.name, tok))
            continue
        match = [n for n in names if fnmatch.fnmatchcase(n, m.group(1))]
        if not match:
            errors.append("%s: fault %s of [%s] is not in %s" % (s.where(f, "fault"), m.group(1),
                                                                 s.name, FAULTS_DB))
        e.faults.extend((n, lo, hi) for n in match)
    rows = lines_of(s, "values")
    if len(rows) > VALUES_MAX:
        errors.append("%s: values of [%s]: at most %d" % (s.where(f, "values"), s.name, VALUES_MAX))
    for line in rows:
        parts = [p.strip() for p in line.split("|")]
        if len(parts) not in (3, 4) or not all(parts[:3]):
            errors.append("%s: values of [%s]: each line is 'LABEL | signal | unit' with an "
                          "optional '| min PARAMETER' or '| max PARAMETER', got \"%s\""
                          % (s.where(f, "values"), s.name, line))
            continue
        label, sig, unit = parts[:3]
        kind, par = "", ""
        if len(label) > LABEL_MAX:
            errors.append("%s: values of [%s]: label \"%s\" has more than %d characters"
                          % (s.where(f, "values"), s.name, label, LABEL_MAX))
        if signals is not None and not any(rx.match(sig) for rx in signals):
            errors.append("%s: values of [%s]: %s is not a signal of the simulator's schema"
                          % (s.where(f, "values"), s.name, sig))
        if len(parts) == 4:
            m = re.match(r"^(min|max)\s+([A-Za-z_][A-Za-z0-9_]*)$", parts[3])
            if not m:
                errors.append("%s: values of [%s]: a limit is 'min PARAMETER' or 'max PARAMETER', "
                              "got \"%s\"" % (s.where(f, "values"), s.name, parts[3]))
                continue
            kind, par = m.group(1), m.group(2)
            if par not in params:
                errors.append("%s: values of [%s]: %s is not a parameter of %s/*.ini"
                              % (s.where(f, "values"), s.name, par, db.PARAMS_DIR))
        e.values.append((label, sig, unit, kind, par))
    e.follows = lines_of(s, "follows")


def check(head, sources, entries, errors):
    """Order the entries as the CAS table and check them; returns (ordered entries, cas table)."""
    hf, hs = head
    cas = cas_table(hs.get("cas"))
    if cas is None:
        errors.append("%s: the CAS table k_cas[CAS_COUNT] was not found in %s"
                      % (hs.where(hf, "cas"), hs.get("cas")))
        return [], []
    src_ids = {s.name for _, s in sources}
    faults = fault_names()
    params = param_headers()
    signals = signal_patterns(hs.get("signals")) if hs.get("signals") else None
    by_msg = {}
    for e in entries:
        check_entry(e, src_ids, faults, params, signals, errors)
        if not e.message:
            continue
        if e.message in by_msg:
            errors.append("%s: the message \"%s\" already has the entry at %s"
                          % (e.sec.where(e.file), e.message, by_msg[e.message].sec.where(by_msg[e.message].file)))
            continue
        by_msg[e.message] = e
    texts = {t for t, _ in cas}
    for e in entries:
        if e.message and e.message not in texts:
            errors.append("%s: [%s] is for the message \"%s\", which is not in the CAS table of %s "
                          "(removed or renamed there? the text must be the same, letter for letter)"
                          % (e.sec.where(e.file, "message"), e.name, e.message, hs.get("cas")))
    ordered = []
    for text, level in cas:
        e = by_msg.get(text)
        if e is None:
            errors.append("%s: the crew alert \"%s\" (CAS_%s) has no advice entry.\n%s"
                          % (hs.get("cas"), text, level, template(text, level)))
            continue
        e.level = level
        ordered.append(e)
    for e in ordered:
        for text in e.follows:
            other = by_msg.get(text)
            if text == e.message or other is None or text not in texts:
                errors.append("%s: follows of [%s]: \"%s\" is not another message of the CAS table "
                              "(one message per line, letter for letter)"
                              % (e.sec.where(e.file, "follows"), e.name, text))
            elif other.follows:
                errors.append("%s: follows of [%s]: \"%s\" follows an alert itself (no chains: name "
                              "the first alert)" % (e.sec.where(e.file, "follows"), e.name, text))
    used = {sid for e in ordered for sid, _ in e.sources}
    for f, s in sources:
        if s.name not in used:
            errors.append("%s: source [%s] is used by no entry" % (s.where(f), s.name))
    return ordered, cas


# ---- Generated C --------------------------------------------------------------------------------

def c_string(s):
    return '"%s"' % s.replace("\\", "\\\\").replace('"', '\\"')


def source_text(e, sources):
    short = {s.name: s.text("short") for _, s in sources}
    return "; ".join("%s: %s" % (short[sid], detail) for sid, detail in e.sources)


def gen_header(head, n):
    path = head[1].get("table")[:-2] + ".h"
    guard = "SIM_" + os.path.basename(path).replace(".", "_").upper()
    out = ["/* %s. */" % db.banner(ADVICE_DIR + "/", GEN_ADVICE), "/**",
           " * @file %s" % os.path.basename(path),
           " * @brief Size of the alert advice table (advice_table.c): one entry per crew-alerting message.",
           " */",
           "#ifndef %s" % guard, "#define %s" % guard, "",
           "/** Entries of advice_table, in the order of the CAS table (fcs_cas_t). */",
           "#define ADVICE_ENTRIES %du" % n, "",
           "#endif /* %s */" % guard]
    return path, "\n".join(out) + "\n"


def gen_table(head, sources, entries):
    params = param_headers()
    incs = sorted({include_of(params[p]) for e in entries for _, _, _, _, p in e.values if p})
    out = ["/* %s. */" % db.banner(ADVICE_DIR + "/", GEN_ADVICE), "/**",
           " * @file %s" % os.path.basename(head[1].get("table"))]
    out.extend(db.wrap_words(head[1].text("brief") or "Advice of the crew alerts.", 100, " * @brief ",
                             " *        "))
    out += [" *"]
    out.extend(db.c_comment_lines(
        "One entry per message of the CAS table (%s), in its order: why, do, source, the injected "
        "failures and fault records that name the cause, the live values. Every text is defined in "
        "%s/; change it there and run python %s (docs/design/alert-advice.md). Test equipment: "
        "not airborne software." % (head[1].get("cas"), ADVICE_DIR, GEN_ADVICE)))
    out += [" */", '#include "advice.h"', '#include "fcs_faults.h"']
    out += ['#include "%s"' % i for i in incs]
    out.append("")
    for k, e in enumerate(entries):
        if e.causes:
            out.append("static const advice_cause_t k_cause_%d[] = { /* %s */" % (k, e.message))
            for pat, why in e.causes:
                out.append("    { %s, %s }," % (c_string(pat), c_string(why)))
            out.append("};")
        if e.faults:
            out.append("static const advice_fault_ref_t k_fault_%d[] = { /* %s */" % (k, e.message))
            for name, lo, hi in e.faults:
                out.append("    { (uint16_t)%s, %s, %s }," % (
                    name, "ADVICE_FAULT_ANY" if lo < 0 else str(lo), "ADVICE_FAULT_ANY" if lo < 0 else str(hi)))
            out.append("};")
        if e.values:
            out.append("static const advice_value_t k_value_%d[] = { /* %s */" % (k, e.message))
            for label, sig, unit, kind, par in e.values:
                out.append("    { %s, %s, %s, %s, %s }," % (
                    c_string(label), c_string(sig), c_string(unit),
                    LIMIT_KINDS.get(kind, "ADVICE_LIMIT_NONE"), "(double)(%s)" % par if par else "0.0"))
            out.append("};")
        if e.follows:
            number = {x.message: i for i, x in enumerate(entries)}
            out.append("static const uint8_t k_follows_%d[] = { /* %s */" % (k, e.message))
            for text in e.follows:
                out.append("    %du, /* %s */" % (number[text], text))
            out.append("};")
    out += ["", "const advice_entry_t advice_table[ADVICE_ENTRIES] = {"]
    for k, e in enumerate(entries):
        steps = ", ".join(c_string(s) for s in e.steps)
        out.append("    { %s, /* %d, %s */" % (c_string(e.message), k, e.level.lower()))
        out.append("      %s," % c_string(e.why))
        out.append("      { %s }, %du," % (steps, len(e.steps)))
        out.append("      %s," % c_string(source_text(e, sources)))
        out.append("      %s, %du, %s, %du, %s, %du, %s, %du }," % (
            "k_cause_%d" % k if e.causes else "NULL", len(e.causes),
            "k_fault_%d" % k if e.faults else "NULL", len(e.faults),
            "k_value_%d" % k if e.values else "NULL", len(e.values),
            "k_follows_%d" % k if e.follows else "NULL", len(e.follows)))
    out += ["};", ""]
    return "\n".join(out)


# ---- Document -----------------------------------------------------------------------------------

def gen_doc(sources, entries, text):
    rows = [[db.md_code(s.name), db.md_cell(s.text("short")), db.md_cell(s.text("title")),
             db.md_cell(s.text("ref")), db.md_cell(s.text("used")),
             str(sum(1 for e in entries if any(sid == s.name for sid, _ in e.sources)))]
            for _, s in sources]
    body = db.md_table(["ID", "Shown as", "Document", "Where", "Used for", "Entries"], rows)
    n = {lv: sum(1 for e in entries if e.level == lv) for lv in LEVELS}
    plural = {"WARNING": "warnings", "CAUTION": "cautions", "ADVISORY": "advisories"}
    body += ["", "%d entries: %s." % (len(entries), ", ".join("%d %s" % (n[lv], plural[lv] if n[lv] != 1
                                                                          else lv.lower())
                                                                for lv in LEVELS))]
    text = db.replace_generated(text, "advice-sources", GEN_ADVICE, body)
    rows = []
    for e in entries:
        do = " ".join("%d. %s" % (i + 1, s) for i, s in enumerate(e.steps))
        cause = "; ".join(db.md_code(p) for p, _ in e.causes)
        fl = []
        for name, lo, hi in e.faults:
            fl.append(name if lo < 0 else "%s:%d" % (name, lo) if lo == hi else "%s:%d-%d" % (name, lo, hi))
        vals = "; ".join("%s (%s%s)" % (sig, unit, ", %s %s" % (kind, par) if par else "")
                         for _, sig, unit, kind, par in e.values)
        src = "; ".join("%s: %s" % (sid, d) for sid, d in e.sources)
        msg = db.md_code(e.message)
        if e.follows:
            msg += " (follows %s)" % ", ".join(db.md_code(t) for t in e.follows)
        rows.append([msg, e.level.lower(), db.md_cell(e.why), db.md_cell(do),
                     db.md_cell(src), cause or "-", db.md_cell(", ".join(fl)) or "-",
                     db.md_cell(vals) or "-"])
    table = db.md_table(["Message", "Level", "Why", "Do", "Source", "Injected failures that name the cause",
                         "Fault records", "Live values"], rows)
    return db.replace_generated(text, "advice-table", GEN_ADVICE, table)


def main(argv):
    ap = argparse.ArgumentParser(description="Generate the alert advice table.")
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)
    head, sources, entries, errors = load()
    ordered, cas = ([], [])
    if head is not None and not errors:
        ordered, cas = check(head, sources, entries, errors)
    changed = []
    if head is not None and not errors:
        hpath, htext = gen_header(head, len(ordered))
        db.sync_file(hpath, htext, args.check, changed)
        db.sync_file(head[1].get("table"), gen_table(head, sources, ordered), args.check, changed)
        doc = head[1].get("doc")
        old = db.read_text(doc) if os.path.exists(os.path.join(db.ROOT, doc)) else "# Alert advice\n"
        db.sync_file(doc, gen_doc(sources, ordered, old), args.check, changed)
    for e in errors:
        print("gen_advice: error: " + e)
    print("gen_advice: %d crew alerts in the CAS table, %d advice entries, %d sources"
          % (len(cas), len(entries), len(sources)))
    if errors:
        print("gen_advice: FAILED (%d error%s)" % (len(errors), "" if len(errors) == 1 else "s"))
        return 1
    if args.check:
        if changed:
            for c in changed:
                print("gen_advice: out of date: %s" % c)
            print("gen_advice: FAILED: run python %s and commit the result" % GEN_ADVICE)
            return 1
        print("gen_advice: OK (every crew alert has its advice; generated files in step)")
        return 0
    for c in changed:
        print("wrote %s" % c)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
