#!/usr/bin/env python3
"""Rewrite the counts that the documents quote, from the sources.

A count in a Markdown file sits between two markers that do not show on the rendered page:

    <!--n:hlr-->366<!--/n-->                                 one count
    <!--n:loc_lanes sp-->31 928<!--/n-->                     sp: thousands apart with a space
    <!--n:file_cases:tests/unit/test_geo.c-->9 (9)<!--/n-->  a count with an argument
    <!--n:date-->2026-12-02<!--/n-->                         today, when a count of the file changed

Usage:
    python tools/refresh_counts.py           rewrite the files whose counts changed
    python tools/refresh_counts.py --check   exit 1 when a count is out of date (CI)
    python tools/refresh_counts.py --list    print every count without an argument

Only files tracked by git are counted: a new file counts once it is added (git add).

The counts:
    hlr, hlr_lanes (AZOS, HAL and FCS), hlr_added (since release 1.1.0), hlr_pre:<AZOS|HAL|FCS|BCU|MON|VIS>, hlr_dal:<A-D>
    llr, llr_tested, llr_untested, llr_tested_pct, llr_area:<area>, llr_untested_area:<area>,
    llr_funcs, llr_funcs_area:<area>   (area: kernel, port, hal, fcs, backup, monitor, vision)
    cases, cases_unit, cases_scn, tagged, tagged_unit, tagged_scn, untagged,
    file_cases:<test file> ("cases (tagged)"), test_files_unit, test_files_scn, tool_tests
    params, params_assumed, params_assumed_air, params_assumed_sim, faults, faults_assumed
    loc_lanes (the lanes' hand-written code: kernel, host port, HAL drivers and interface, FCS),
    loc_laws (apps/fcs/lanes), loc_common, pct_common, pct_laws,
    loc_backup, loc_backup_code, loc_monitor, loc_monitor_code (hand-written files; _code: without
    comments and blank lines), loc:<folder> (every .c and .h file under it, generated included),
    loc_tests, loc_gs (ground station without vendor/), loc_ig, loc_py
    waivers, waivers_magic, waivers_magic_air, waivers_magic_sim, waivers_fault
"""
import datetime
import importlib.util
import os
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOLS = os.path.join(ROOT, "tools")
MARK = re.compile(r"<!--n:([a-z_]+)(?::([^ >]+))?((?: [a-z]+)*)-->(.*?)<!--/n-->")
AREAS = (("kernel", "kernel/"), ("port", "ports/"), ("hal", "hal/"), ("backup", "apps/backup/"),
         ("monitor", "apps/monitor/"), ("vision", "apps/vision/"), ("fcs", "apps/fcs/"))
LANE_DIRS = ("kernel/", "ports/host/", "hal/drivers/", "hal/include/", "apps/fcs/")
CASES = re.compile(r"static const ut_case_t (\w+)\[\]\s*=\s*\{(.*?)\};", re.S)
CASE = re.compile(r'\{\s*"[^"]*"\s*,\s*(\w+)\s*\}', re.S)
GENERATED = re.compile(r"(_params\.h|_faults\.h|azos_limits\.h|func_names|crc_tables)")  # made by tools/gen_*.py
WAIVER = re.compile(r"rules:\s*allow\s+([A-Z, ]+?)\s*--\s*\S")


def module(name, path):
    sys.path.insert(0, TOOLS)
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def tracked(*prefixes):
    out = subprocess.check_output(["git", "ls-files", "--"] + list(prefixes), cwd=ROOT,
                                  universal_newlines=True)
    return [p for p in out.splitlines() if os.path.isfile(os.path.join(ROOT, p))]


def text(rel):
    with open(os.path.join(ROOT, rel), encoding="utf-8", errors="replace") as fh:
        return fh.read()


def generated(rel):
    return GENERATED.search(rel) is not None


def code_lines(src):
    """Lines with code: no comment, not blank."""
    s = re.sub(r"/\*.*?\*/", lambda m: "\n" * m.group(0).count("\n"), src, flags=re.S)
    s = re.sub(r"//[^\n]*", "", s)
    return sum(1 for line in s.splitlines() if line.strip())


def area(path):
    path = path.replace("\\", "/")
    for name, prefix in AREAS:
        if path.startswith(prefix):
            return name
    return "other"


def pct(n, d):
    return "%.1f" % (100.0 * n / d) if d else "0.0"


def counts():
    c = {}
    os.chdir(ROOT)
    # requirements, as tools/trace.py reads them
    tr = module("azos_trace", os.path.join(TOOLS, "trace.py"))
    found = tr.Findings()
    llrs, _ = tr.parse_sources(found)
    hlrs = tr.parse_srs(found)
    tests = tr.parse_tests(found)
    tr.link(llrs, hlrs, tests, found)
    L = list(llrs.values()) if isinstance(llrs, dict) else list(llrs)
    H = list(hlrs.values()) if isinstance(hlrs, dict) else list(hlrs)
    c["hlr"] = len(H)
    for h in H:
        pre = "hlr_pre:" + h.ident.split("-")[1]
        dal = "hlr_dal:" + h.fields.get("DAL", "?").strip()[:1]
        c[pre] = c.get(pre, 0) + 1
        c[dal] = c.get(dal, 0) + 1
    c["hlr_added"] = c["hlr"] - 86  # HLRs added since release 1.1.0, which had 86
    c["hlr_lanes"] = sum(c.get("hlr_pre:" + p, 0) for p in ("AZOS", "HAL", "FCS"))
    c["llr"] = len(L)
    c["llr_tested"] = sum(1 for x in L if x.tests)
    c["llr_untested"] = c["llr"] - c["llr_tested"]
    c["llr_tested_pct"] = pct(c["llr_tested"], c["llr"])
    funcs = set()
    for name, _ in AREAS:
        c["llr_area:" + name] = c["llr_untested_area:" + name] = c["llr_funcs_area:" + name] = 0
    for x in L:
        a = area(x.path)
        c["llr_area:" + a] = c.get("llr_area:" + a, 0) + 1
        if not x.tests:
            c["llr_untested_area:" + a] = c.get("llr_untested_area:" + a, 0) + 1
        if (x.path, x.function) not in funcs:
            funcs.add((x.path, x.function))
            c["llr_funcs_area:" + a] = c.get("llr_funcs_area:" + a, 0) + 1
    c["llr_funcs"] = len(funcs)
    # test cases, as the two test programs count them (their case tables; not "on_demand")
    tagged = set((t.path.replace("\\", "/"), t.function) for t in tests)
    for kind, key in (("unit", "unit"), ("scenarios", "scn")):
        n = k = files = 0
        for rel in sorted(tracked("tests/%s/*.c" % kind)):
            names = []
            for m in CASES.finditer(text(rel)):
                if m.group(1) != "on_demand":
                    names += CASE.findall(m.group(2))
            if not names:
                continue
            t = sum(1 for f in names if (rel, f) in tagged)
            c["file_cases:" + rel] = "%d (%d)" % (len(names), t)
            n, k, files = n + len(names), k + t, files + 1
        c["cases_" + key], c["tagged_" + key], c["test_files_" + key] = n, k, files
    c["cases"] = c["cases_unit"] + c["cases_scn"]
    c["tagged"] = c["tagged_unit"] + c["tagged_scn"]
    c["untagged"] = c["cases"] - c["tagged"]
    c["tool_tests"] = len(re.findall(r"^    def test_", text("tests/tools/test_data_tools.py"), re.M))
    # parameter and fault databases
    gp = module("azos_gen_params", os.path.join(TOOLS, "gen_params.py"))
    _, params, _ = gp.load()
    c["params"] = len(params)
    assumed = [p for p in params if p.sec.get("status") == "assumed"]
    c["params_assumed"] = len(assumed)
    c["params_assumed_air"] = sum(1 for p in assumed if p.file.head.get("domain") == "airborne")
    c["params_assumed_sim"] = c["params_assumed"] - c["params_assumed_air"]
    gf = module("azos_gen_faults", os.path.join(TOOLS, "gen_faults.py"))
    faults = gf.load()[1]
    c["faults"] = len(faults)
    c["faults_assumed"] = sum(1 for f in faults if f.sec.get("status") == "assumed")
    # lines
    src = {rel: text(rel) for rel in tracked("*.c", "*.h")}
    lines = {rel: len(t.splitlines()) for rel, t in src.items()}

    def hand(prefixes):
        return [r for r in src if r.startswith(prefixes) and not generated(r)]
    c["loc_lanes"] = sum(lines[r] for r in hand(LANE_DIRS))
    c["loc_laws"] = sum(lines[r] for r in hand(("apps/fcs/lanes/",)))
    c["loc_common"] = c["loc_lanes"] - c["loc_laws"]
    c["pct_common"] = pct(c["loc_common"], c["loc_lanes"])
    c["pct_laws"] = pct(c["loc_laws"], c["loc_lanes"])
    for name in ("backup", "monitor"):
        fs = hand(("apps/%s/" % name,))
        c["loc_" + name] = sum(lines[r] for r in fs)
        c["loc_%s_code" % name] = sum(code_lines(src[r]) for r in fs)
    for top in ("kernel", "ports", "hal", "apps/fcs", "apps/backup", "apps/monitor", "apps/vision",
                "sim"):
        c["loc:" + top] = sum(n for r, n in lines.items() if r.startswith(top + "/"))
    c["loc_tests"] = sum(n for r, n in lines.items() if r.startswith("tests/"))
    gs = [r for r in tracked("groundstation/*.js", "groundstation/*.html", "groundstation/*.css")
          if "/vendor/" not in r]
    c["loc_gs"] = sum(len(text(r).splitlines()) for r in gs)
    c["loc_ig"] = sum(len(text(r).splitlines())
                      for r in tracked("ig/unreal/AzosIG/Source/*.cpp", "ig/unreal/AzosIG/Source/*.h",
                                       "ig/unreal/AzosIG/Source/*.cs"))
    c["loc_py"] = sum(len(text(r).splitlines()) for r in tracked("*.py", "*.pyw"))
    # coding rule waivers (tools/check_rules.py)
    magic_air = magic_sim = fault = lines_w = 0
    for rel, t in src.items():
        if not rel.startswith(("kernel/", "hal/", "apps/", "ports/", "sim/")):
            continue
        for line in t.splitlines():
            m = WAIVER.search(line)
            if not m:
                continue
            lines_w += 1
            rules = {r.strip() for r in m.group(1).split(",") if r.strip()}
            if "MAGIC" in rules:
                if rel.startswith("sim/"):
                    magic_sim += 1
                else:
                    magic_air += 1
            if "FAULT" in rules:
                fault += 1
    c["waivers"] = lines_w
    c["waivers_magic"] = magic_air + magic_sim
    c["waivers_magic_air"], c["waivers_magic_sim"], c["waivers_fault"] = magic_air, magic_sim, fault
    return c


def fmt(value, opts):
    if isinstance(value, int) and "sp" in opts.split() and value >= 1000:
        return "{:,}".format(value).replace(",", " ")
    return str(value)


def refresh(path, c, today, changes=None):
    """The file's text before and after, and the unknown names; changes gets (name, old, new)."""
    old = text(path)
    missing = []

    def sub(m):
        name, arg, opts, cur = m.group(1), m.group(2), m.group(3), m.group(4)
        if name == "date":
            return m.group(0)
        key = name + (":" + arg if arg else "")
        if key not in c:
            missing.append(key)
            return m.group(0)
        value = fmt(c[key], opts)
        if changes is not None and value != cur:
            changes.append((key, cur, value))
        return "<!--n:%s%s%s-->%s<!--/n-->" % (name, ":" + arg if arg else "", opts, value)
    new = MARK.sub(sub, old)
    if new != old:
        new = re.sub(r"<!--n:date-->(.*?)<!--/n-->", "<!--n:date-->%s<!--/n-->" % today, new)
    return old, new, missing


def main(argv):
    check = "--check" in argv
    c = counts()
    if "--list" in argv:
        for k in sorted(c):
            if ":" not in k or k.startswith(("hlr_", "llr_", "loc:")):
                print("%-28s %s" % (k, c[k]))
        return 0
    today = datetime.date.today().isoformat()
    stale, errors = [], []
    for rel in tracked("*.md"):
        if "<!--n:" not in text(rel):
            continue
        changes = []
        old, new, missing = refresh(rel, c, today, changes)
        errors += ["%s: no count named %s" % (rel, k) for k in missing]
        if new != old:
            stale.append((rel, changes))
            if not check:
                with open(os.path.join(ROOT, rel), "w", encoding="utf-8", newline="\n") as fh:
                    fh.write(new)
    for e in errors:
        print("refresh_counts: " + e)
    if check:
        for rel, changes in stale:
            print("refresh_counts: %s quotes counts that are out of date "
                  "(run python tools/refresh_counts.py)" % rel)
            for key, was, now in changes:
                print("    %s: %s, now %s" % (key, was, now))
        if not stale:
            print("refresh_counts: every quoted count is up to date")
        return 1 if stale or errors else 0
    names = [rel for rel, _ in stale]
    print("refresh_counts: %d files rewritten%s" % (len(names), ": " + ", ".join(names) if names else ""))
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
