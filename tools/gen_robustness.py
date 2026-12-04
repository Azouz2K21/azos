#!/usr/bin/env python3
"""Generate the robustness table from the robustness database (robustness/robustness.ini).

One section per item: a discrete input, an analog validity check or a monitor (a family of
fault codes). Each says how the item is protected against glitches and chatter: debounce or
persistence, hysteresis, latch and reset rule, stale or frozen data detection, chatter
protection of its crew alert, power-up state, what happens on failure, its requirements and its
tests. The format and the rules are in docs/design/robustness.md section 1. This script writes
the generated blocks of docs/design/robustness.md (the table, the parameters it names and the
summary) and checks that the database tells the truth about the code:

  * every fault code of every catalogue (faults/*.ini) is covered by an item, and every pattern
    of an item matches a fault code;
  * every cockpit push button of the HAL (HAL_BTN_* in hal/include/hal.h) is covered by an item;
  * every parameter written {NAME} in a text exists in params/*.ini (its value and unit are
    written into the table, so the table changes when the parameter does), and is used in a
    source file that raises one of the item's fault codes, in a file the item names, or in the
    text of a low-level requirement that names one of its fault codes;
  * every requirement named exists (HLR in docs/do178c/SRS-HLR.md, LLR in an @llr tag), and every
    test named is a test function in tests/.

    python tools/gen_robustness.py            write docs/design/robustness.md
    python tools/gen_robustness.py --check    exit 1 when the document is out of date or a check
                                              fails (run by make params-check and the tool tests)
    python tools/gen_robustness.py --facts PATTERN
                                              print, for the fault codes matching PATTERN, the
                                              LLRs that name them, the files that raise them and
                                              the time-like parameters both use (an aid for
                                              writing an entry)

Plain Python 3.6 or later, standard library only.
"""

import argparse
import fnmatch
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import azos_db as db  # noqa: E402

TOOL = "tools/gen_robustness.py"
DB_DIR = "robustness"
DOC = "docs/design/robustness.md"
SRS = "docs/do178c/SRS-HLR.md"
HAL_H = "hal/include/hal.h"
SRC_DIRS = ("kernel", "ports", "hal", "apps")
KINDS = ("discrete", "analog", "monitor", "function")
STATUSES = ("ok", "fixed", "accepted", "open")
TEXT_KEYS = ("debounce", "hysteresis", "latch", "stale", "chatter", "powerup", "failure")
REQUIRED = ("kind", "source") + TEXT_KEYS + ("status",)
ALLOWED = set(REQUIRED) | {"faults", "inputs", "files", "note", "hlr", "tests"}
MAX_TESTS = 4
COLUMNS = ("Item", "Source", "Debounce or persistence", "Hysteresis", "Latch and reset",
           "Stale or frozen data", "Chatter (CAS, voice)", "Power-up", "On failure",
           "Requirements", "Tests")
PARAM_REF = re.compile(r"\{([A-Z][A-Z0-9_]*)\}")
IDENT = re.compile(r"\b[A-Z][A-Z0-9_]{3,}\b")
HLR_RE = re.compile(r"^HLR-[A-Z]+-\d{3}$")
LLR_RE = re.compile(r"^LLR-[A-Z0-9]+(?:-[A-Z0-9]+)*-\d{3}$")
LLR_TAG = re.compile(r"@llr\s+(LLR-[A-Z0-9-]+)\s*(.*)$")
TEST_FN = re.compile(r"^static\s+void\s+([A-Za-z_]\w*)\s*\(\s*void\s*\)", re.M)
FRAMES_MACRO = re.compile(r"^FCS_(HALF_)?FRAMES\(\s*([A-Za-z0-9_]+?)u?\s*\)$")
TIME_UNIT = re.compile(r"frame|tick|cycle|sample|count|^s$|^ms$|^us$|second|minute", re.I)
WORD = re.compile(r"\w+")


class Item(object):
    def __init__(self, f, sec, group):
        self.file, self.sec, self.name, self.group = f, sec, sec.name, group
        self.faults = []       # fault names covered
        self.params = []       # parameter names referenced, in order
        self.reqs = []         # requirements: named, then those of the fault catalogue entries
        self.tests = []        # tests: named, then those that use the fault names


def words(text):
    return [w for w in re.split(r"[\s,]+", text or "") if w]


def load_params():
    out = {}
    for f in db.load_dir(db.PARAMS_DIR):
        for s in f.items():
            out[s.name] = s
    return out


def load_faults():
    out = {}
    for f in db.load_dir(db.FAULTS_DIR):
        cat = os.path.splitext(os.path.basename(f.path))[0]
        for s in f.items():
            out[s.name] = (cat, s)
    return out


def load_hlrs():
    ids = set()
    for line in db.read_text(SRS).split("\n"):
        m = re.match(r"^###\s+(HLR-[A-Z]+-\d{3})\b", line)
        if m:
            ids.add(m.group(1))
    return ids


def load_llrs():
    """{LLR id: (text, path)} from the @llr tags of the flight sources."""
    out = {}
    for d in SRC_DIRS:
        for base, subdirs, files in os.walk(os.path.join(db.ROOT, d)):
            subdirs.sort()
            for fn in sorted(files):
                if not fn.endswith((".c", ".h")):
                    continue
                p = db.rel(os.path.join(base, fn))
                cur = None
                for line in db.read_text(p).split("\n"):
                    s = line.strip()
                    m = LLR_TAG.search(s)
                    if m:
                        cur = m.group(1)
                        out[cur] = [m.group(2), p]
                    elif cur and s.startswith("*") and not s.startswith("*/") and "@" not in s:
                        out[cur][0] += " " + s.lstrip("* ").strip()
                    else:
                        cur = None
    return {k: (" ".join(v[0].split()), v[1]) for k, v in out.items()}


def load_tests():
    """{test function: its body} of every test file (a body runs to the next function)."""
    out = {}
    for base, subdirs, files in os.walk(os.path.join(db.ROOT, "tests")):
        subdirs.sort()
        for fn in sorted(files):
            if not fn.endswith(".c"):
                continue
            text = db.strip_c_comments(db.read_text(db.rel(os.path.join(base, fn))))
            starts = [(m.start(), m.group(1)) for m in TEST_FN.finditer(text)]
            for i, (pos, name) in enumerate(starts):
                end = starts[i + 1][0] if i + 1 < len(starts) else len(text)
                out[name] = text[pos:end]
    return out


class Uses(object):
    """Which texts of a {key: text} use a name as a whole word (the expression \\bname\\b).

    The checks ask this for every fault code against every source file, test function and
    low-level requirement: searching each text for each name is a million searches. A name that
    is one word (letters, digits and '_') is found by \\bname\\b in a text exactly when it is one
    of the text's words, so the words of every text are listed once and each question is one
    look-up. Any other name is searched for in every text."""

    def __init__(self, texts):
        self.texts = texts
        self.index = None  # {word: [keys, in the order of the texts]}, made at the first question

    def keys(self, name):
        """Keys of the texts that use the name, in the order of the texts."""
        if WORD.fullmatch(name) is None:
            pat = re.compile(r"\b%s\b" % re.escape(name))
            return [k for k, t in self.texts.items() if pat.search(t)]
        if self.index is None:
            self.index = {}
            for k, t in self.texts.items():
                for w in set(WORD.findall(t)):
                    self.index.setdefault(w, []).append(k)
        return list(self.index.get(name, ()))


def tests_of(name, tests):
    """Test functions whose body uses a fault name, in name order (tests: Uses of load_tests)."""
    return sorted(tests.keys(name))


def hal_buttons():
    return sorted(set(re.findall(r"\b(HAL_BTN_[A-Z0-9_]+)\s*=", db.read_text(HAL_H))))


def raising_files(sources, name):
    """Source files (comments removed, generated headers skipped) that use a fault name
    (sources: Uses of the source texts)."""
    return sources.keys(name)


def load_items():
    files = db.load_dir(DB_DIR)
    errors, items = [], []
    for f in files:
        errors.extend(f.errors)
        group = ""
        for s in f.sections:
            if s.kind == "group":
                group = s.name
            elif s.kind == "item":
                items.append(Item(f, s, group))
    return files, items, errors


def shown(name, params, with_unit=True):
    """A parameter's value as the table shows it: FCS_FRAMES(t) and FCS_HALF_FRAMES(t) (a time in ms
    turned into 160 Hz or 80 Hz frames) are written as the time, with the unit of the time; other
    values with their unit unless with_unit is false."""
    p = params[name]
    v = p.get("value")
    m = FRAMES_MACRO.match(v)
    if m:
        arg = m.group(2)
        if arg in params:
            arg = params[arg].get("value")
        if re.match(r"^\d+$", arg):
            return "%s ms (%s Hz frames)" % (arg, "80" if m.group(1) else "160")
    unit = p.get("unit")
    return v + ("" if unit in ("", "-") or not with_unit else " " + unit)


def render(text, params):
    def sub(m):
        if m.group(1) not in params:
            return m.group(0)
        return "%s = %s" % (m.group(1), shown(m.group(1), params))
    return " ".join(PARAM_REF.sub(sub, text or "").split())


def check(items, params, faults, hlrs, llrs, tests, sources):
    errors = []
    src_uses, test_uses = Uses(sources), Uses(tests)
    llr_uses = Uses({k: t for k, (t, _) in llrs.items()})
    names = set()
    covered = {}
    btn_cov = set()
    for it in items:
        s, f = it.sec, it.file
        if it.name in names:
            errors.append("%s: item [%s] defined twice" % (s.where(f), it.name))
        names.add(it.name)
        for k in s.keys:
            if k not in ALLOWED:
                errors.append("%s: unknown key '%s'" % (s.where(f, k), k))
        for k in REQUIRED:
            if not s.text(k):
                errors.append("%s: [%s] needs '%s'" % (s.where(f), it.name, k))
        if s.get("kind") and s.get("kind") not in KINDS:
            errors.append("%s: kind must be one of %s" % (s.where(f, "kind"), ", ".join(KINDS)))
        if s.get("status") and s.get("status") not in STATUSES:
            errors.append("%s: status must be one of %s" % (s.where(f, "status"), ", ".join(STATUSES)))
        if s.get("status") in ("fixed", "accepted", "open") and not s.text("note"):
            errors.append("%s: a %s item says what was done or why in 'note'" % (s.where(f), s.get("status")))
        if s.get("kind") == "monitor" and not s.text("faults"):
            errors.append("%s: a monitor names its fault codes in 'faults'" % s.where(f))
        for pat in words(s.get("faults")):
            hit = sorted(n for n in faults if fnmatch.fnmatchcase(n, pat))
            if not hit:
                errors.append("%s: '%s' matches no fault code of faults/*.ini" % (s.where(f, "faults"), pat))
            for n in hit:
                if n not in it.faults:
                    it.faults.append(n)
                covered.setdefault(n, []).append(it.name)
        for w in words(s.get("inputs")):
            if w.startswith("HAL_BTN_"):
                btn_cov.add(w)
            if not src_uses.keys(w):
                errors.append("%s: input %s is not an identifier of the flight sources" % (s.where(f, "inputs"), w))
        for w in words(s.get("hlr")):
            ok = (HLR_RE.match(w) and w in hlrs) or (LLR_RE.match(w) and w in llrs)
            if not ok:
                errors.append("%s: requirement %s does not exist" % (s.where(f, "hlr"), w))
        for w in words(s.get("tests")):
            if w not in tests:
                errors.append("%s: test %s is not a test function in tests/" % (s.where(f, "tests"), w))
        files = set(words(s.get("files")))
        for p in files:
            if not os.path.exists(os.path.join(db.ROOT, p)):
                errors.append("%s: file %s does not exist" % (s.where(f, "files"), p))
        texts = []
        for n in it.faults:
            files.update(raising_files(src_uses, n))
            texts.extend(llrs[k][0] for k in llr_uses.keys(n))
        body = "\n".join(db.strip_c_comments(db.read_text(p)) for p in sorted(files)
                         if os.path.exists(os.path.join(db.ROOT, p)))
        body += "\n" + "\n".join(texts)
        for k in TEXT_KEYS + ("source", "note"):
            for m in PARAM_REF.finditer(s.get(k)):
                p = m.group(1)
                if p not in it.params:
                    it.params.append(p)
                if p not in params:
                    errors.append("%s: {%s} is not a parameter of params/*.ini" % (s.where(f, k), p))
                elif not re.search(r"\b%s\b" % p, body):
                    errors.append("%s: {%s} is used neither where the item's faults are raised, nor in "
                                  "its 'files', nor in an LLR that names its faults" % (s.where(f, k), p))
    for it in items:
        s = it.sec
        it.reqs = words(s.get("hlr"))
        it.tests = words(s.get("tests"))
        found = []
        for n in it.faults:
            for w in words(faults[n][1].get("hlr")):
                if (HLR_RE.match(w) or LLR_RE.match(w)) and w not in it.reqs:
                    it.reqs.append(w)
            for t in tests_of(n, test_uses):
                if t not in it.tests and t not in found:
                    found.append(t)
        it.tests += found[:max(0, MAX_TESTS - len(it.tests))]
        if not it.reqs:
            errors.append("%s: [%s] has no requirement: name one in 'hlr'" % (s.where(it.file), it.name))
        if not it.tests:
            errors.append("%s: [%s] has no test: name one in 'tests'" % (s.where(it.file), it.name))
    for n in sorted(faults):
        if n not in covered:
            cat, sec = faults[n]
            errors.append("%s: fault %s (faults/%s.ini) is in no item of %s/" % (TOOL, n, cat, DB_DIR))
    for b in hal_buttons():
        if b not in btn_cov:
            errors.append("%s: push button %s (%s) is in no item's 'inputs'" % (TOOL, b, HAL_H))
    return errors


def codes_text(it, faults):
    if not it.faults:
        return ""
    by_cat = {}
    for n in it.faults:
        cat, s = faults[n]
        by_cat.setdefault(cat, []).append(s.get("code"))
    parts = []
    for cat in sorted(by_cat):
        parts.append("%s %s" % (cat, ", ".join(by_cat[cat])))
    return "; ".join(parts)


def table(items, params, faults):
    rows = []
    for it in items:
        s = it.sec
        head = "**%s** (%s)" % (db.md_cell(it.name.replace("_", " ").lower()), s.get("kind"))
        if it.faults:
            head += "<br>%s: %s" % (db.md_cell(" ".join(words(s.get("faults")))), db.md_cell(codes_text(it, faults)))
        if s.get("inputs"):
            head += "<br>inputs: %s" % db.md_cell(" ".join(words(s.get("inputs"))))
        status = s.get("status")
        if status != "ok":
            head += "<br>*%s:* %s" % (status, db.md_cell(render(s.get("note"), params)))
        cells = [head, db.md_cell(render(s.get("source"), params))]
        cells += [db.md_cell(render(s.get(k), params)) for k in TEXT_KEYS]
        cells.append(db.md_cell(" ".join(it.reqs)))
        cells.append(db.md_cell(" ".join(it.tests)))
        rows.append(["%s" % db.md_cell(it.group)] + cells)
    return db.md_table(("Area",) + COLUMNS, rows)


def param_table(items, params):
    used = {}
    for it in items:
        for p in it.params:
            used.setdefault(p, []).append(it.name)
    rows = []
    for p in sorted(used):
        s = params[p]
        rows.append(["`%s`" % p, db.md_cell(shown(p, params, False)), db.md_cell(s.get("unit")),
                     db.md_cell(s.text("rationale") or s.text("desc")), db.md_cell(", ".join(used[p]))])
    return db.md_table(("Parameter", "Value", "Unit", "Why this value", "Items"), rows)


def summary(items, faults):
    n = len(items)
    by_kind = {k: sum(1 for i in items if i.sec.get("kind") == k) for k in KINDS}
    by_status = {k: sum(1 for i in items if i.sec.get("status") == k) for k in STATUSES}
    label = {"discrete": "discrete input", "analog": "analog validity check", "monitor": "monitor",
             "function": "function"}
    ncat = len(set(c for c, _ in faults.values()))
    lines = ["%d item%s: %s; %d fault codes of %d catalogue%s covered." % (
        n, "" if n == 1 else "s", ", ".join("%d %s%s" % (by_kind[k], label[k], "" if by_kind[k] == 1 else "s") for k in KINDS),
        len(faults), ncat, "" if ncat == 1 else "s")]
    lines.append("")
    lines.append("Status: %d as found and sufficient, %d fixed by the robustness audit, %d left as "
                 "they are with the reason in the row, %d with a fix still to come." % (
                     by_status["ok"], by_status["fixed"], by_status["accepted"], by_status["open"]))
    return lines


def facts(pattern, faults, llrs, sources, params, tests):
    hit = sorted(n for n in faults if fnmatch.fnmatchcase(n, pattern))
    src_uses, test_uses = Uses(sources), Uses(tests)
    llr_uses = Uses({k: t for k, (t, _) in llrs.items()})
    for n in hit:
        cat, s = faults[n]
        ids = sorted(llr_uses.keys(n))
        files = raising_files(src_uses, n)
        found = set(IDENT.findall(s.text("detection")))
        for k in ids:
            found.update(IDENT.findall(llrs[k][0]))
        timed = sorted(p for p in found if p in params and TIME_UNIT.search(params[p].get("unit") or ""))
        print("%s %s %s sev=%s alert=%s" % (cat, s.get("code"), n, s.get("severity"), s.text("alert")))
        print("    llr: %s" % " ".join(ids))
        print("    files: %s" % " ".join(files))
        print("    time params: %s" % " ".join("%s=%s%s" % (p, params[p].get("value"), params[p].get("unit"))
                                              for p in timed))
        print("    tests: %s" % " ".join(tests_of(n, test_uses)[:4]))
        if s.text("response"):
            print("    response: %s" % s.text("response")[:160])


def main(argv):
    ap = argparse.ArgumentParser(description="Generate and check the robustness table.")
    ap.add_argument("--check", action="store_true", help="do not write; exit 1 when out of date or wrong")
    ap.add_argument("--facts", metavar="PATTERN", help="print what the code says about these fault codes")
    args = ap.parse_args(argv)
    params = load_params()
    faults = load_faults()
    llrs = load_llrs()
    sources = db.source_texts(dirs=SRC_DIRS)
    sources = {p: t for p, t in sources.items() if not db.is_generated(db.read_text(p))}
    if args.facts:
        facts(args.facts, faults, llrs, sources, params, load_tests())
        return 0
    files, items, errors = load_items()
    if not items:
        errors.append("%s: no items in %s/*.ini" % (TOOL, DB_DIR))
    errors += check(items, params, faults, load_hlrs(), llrs, load_tests(), sources)
    for e in errors:
        print("gen_robustness: error: %s" % e)
    if errors:
        return 1
    text = db.read_text(DOC) if os.path.exists(os.path.join(db.ROOT, DOC)) else "# Robustness\n"
    text = db.replace_generated(text, "robustness-summary", TOOL, summary(items, faults))
    text = db.replace_generated(text, "robustness-table", TOOL, table(items, params, faults))
    text = db.replace_generated(text, "robustness-params", TOOL, param_table(items, params))
    changed = []
    db.sync_file(DOC, text, args.check, changed)
    if args.check and changed:
        print("gen_robustness: error: %s is out of date: run python %s" % (DOC, TOOL))
        return 1
    for p in changed:
        print("wrote %s" % p)
    print("gen_robustness: %d items, %d fault codes covered" % (len(items), len(faults)))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
