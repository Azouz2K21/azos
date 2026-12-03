#!/usr/bin/env python3
"""Coding-rule checker for AZOS.

Four project rules are checked in the C sources:

  TYPES  Airborne code (kernel/, hal/, apps/, ports/) uses only the project's own type names.
         Built-in C types (int, unsigned, char, float, double, bool, size_t, uint8_t, ...) may
         appear only in the central types header and in each port's type mapping, so that a new
         processor changes one file (MISRA C:2012 Dir 4.6).
  MAGIC  No numeric constant other than 0 and 1 is written in code. Every other value lives in the
         parameter database (params/*.ini) or the fault catalogue database (faults/*.ini), named,
         with its unit, range and source; the headers generated from them (banner "GENERATED
         from ... - do not edit") are exempt, as are the types headers, the file catalogue
         *_files.h and data-only lookup tables (*_tables.c/h, *_params.c). A hand-written
         *_params.h is not exempt. Checked in airborne code and in the simulator.
  FAULT  Every failure path reports a fault. A statement that returns or assigns an error status
         (AZOS_E_* except AZOS_E_EMPTY, HAL_E_*) must follow a fault-report call (azos_hm_report,
         azos_hm_raise / AZOS_HM_RAISE, which log the 8-field record with the call site, fcs_fault_set,
         the FCS_FAULT* and HAL fault macros, the fault-log service) in the same block. An unbraced "if (...) return AZOS_E_x;" never
         passes: give it a block and report first.
  BARE   The two units that run without an operating system and compute in integers, the backup
         control unit (apps/backup) and the lane monitor (apps/monitor), use no floating point
         (float, double, azos_f32, azos_f64, <math.h>, a constant with a decimal point or an
         exponent), no dynamic memory (malloc, calloc, realloc, free, alloca, <stdlib.h>) and no
         recursion (no function reaches itself through the functions of its unit, across its
         files; calls through pointers are not followed). HLR-BCU-001, HLR-MON-001. This rule
         is not a ratchet: it has no baseline, and one finding fails the check.

--check also compares the pilot's eye point the image generator is sent (sim/ig_params.h IG_EYE_*)
with the one the ground station's 3D view and glTF model use (AIRCRAFT.EYE in
groundstation/js/visual_config.js), and the cockpit view's resting look and glance at the panel
(IG_VIEW_*, IG_FOV_DEFAULT_DEG, IG_GLANCE_*) with CAMERA.COCKPIT and CAMERA.FOV.COCKPIT there, so
the two cockpit views stay the same, and the Fenestron gear ratio (IG_TR_GEAR_RATIO) with
AIRCRAFT.TR_RATIO there, TrGearRatio of the Unreal IG and TR_GEAR of tools/mock_cigi_ig.py.

A finding can be waived on its own line with a comment naming the rule and the reason:
    x = buf[2];  /* rules: allow MAGIC -- byte 2 of the ARINC 429 word, ICD table 4 */

The existing code does not meet the rules yet, so the check is a ratchet: tools/rules_baseline.json
holds the number of findings per rule and file, and --check fails when any count grows or a new
file has findings. When a change removes findings, --update-baseline records the lower counts.

Usage:
    python tools/check_rules.py                  summary per rule and area
    python tools/check_rules.py --check          ratchet against the baseline (CI)
    python tools/check_rules.py --update-baseline
    python tools/check_rules.py --list MAGIC [path-prefix]   every finding with its line
"""
import json
import math
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BASELINE = os.path.join(ROOT, "tools", "rules_baseline.json")

AIRBORNE = ("kernel/", "hal/", "apps/", "ports/")
SCOPE = {
    "TYPES": AIRBORNE,
    "MAGIC": AIRBORNE + ("sim/",),
    "FAULT": AIRBORNE,
    "BARE": ("apps/backup/", "apps/monitor/"),
}
# Rules without a baseline: any finding fails --check, and --update-baseline never records one.
ZERO = ("BARE",)

# Files where the rule does not apply: they are where the types and the constants are defined.
TYPES_HOME = re.compile(r"(^|/)(azos_types\.h|azos_port_types\.h|[a-z0-9_]*_port_types\.h)$")
# Where values are defined, so the MAGIC rule does not apply inside them: the headers generated
# from the parameter and fault catalogue databases (recognised by their banner, not their name),
# the types headers, the file catalogue and data-only lookup tables. A hand-written *_params.h is
# checked like any other file: its values belong in params/*.ini.
TABLE_HOME = re.compile(r"(^|/)(azos_types\.h|[a-z0-9_]*port_types\.h|[a-z0-9_]*_files\.h|"
                        r"[a-z0-9_]*_tables\.[ch]|[a-z0-9_]*_params\.c)$")
# Banner of a generated file (tools/azos_db.py banner()), looked for in its first lines.
GENERATED = re.compile(r"GENERATED from \S+ by tools/gen_\w+\.py - do not edit")

BUILTIN = re.compile(
    r"\b(int|unsigned|signed|long|short|char|float|double|bool|_Bool|size_t|ssize_t|ptrdiff_t|"
    r"u?int(?:8|16|32|64)_t|u?int_(?:least|fast)(?:8|16|32|64)_t|u?intptr_t|u?intmax_t)\b")

NUMBER = re.compile(
    r"(?<![A-Za-z0-9_.])"
    r"(0[xX][0-9a-fA-F]+[uUlL]*|(?:\d+\.\d*|\.\d+|\d+)(?:[eE][+-]?\d+)?[fFuUlL]*)"
    r"(?![A-Za-z0-9_.])")

# AZOS_E_EMPTY is not a failure: "no message waiting" is a normal answer of a queuing port.
ERROR_STATUS = r"(?:AZOS_E_(?!EMPTY\b)[A-Z_]+|HAL_E_[A-Z_]+)"
ERROR_STMT = re.compile(r"\breturn\b[^;]*\b" + ERROR_STATUS + r"\b[^;]*;|[^=!<>]=\s*" + ERROR_STATUS + r"\b")
REPORT_CALL = re.compile(
    r"\b(azos_hm_report|azos_hm_raise|AZOS_HM_RAISE|azos_fault_[a-z_]+|AZOS_FAULT[A-Z_]*|FCS_FAULT[A-Z_]*|fcs_fault_set|"
    r"hal_fault_[a-z_]+|HAL_FAULT[A-Z_]*)\s*\(")
WAIVER = re.compile(r"rules:\s*allow\s+([A-Z, ]+?)\s*--\s*\S")


def strip(src):
    """Blank out comments, string and character literals, keeping every newline in place."""
    out = []
    i, n = 0, len(src)
    while i < n:
        c = src[i]
        if c == "/" and i + 1 < n and src[i + 1] == "/":
            j = src.find("\n", i)
            j = n if j < 0 else j
            out.append(" " * (j - i))
            i = j
        elif c == "/" and i + 1 < n and src[i + 1] == "*":
            j = src.find("*/", i + 2)
            j = n if j < 0 else j + 2
            out.append(re.sub(r"[^\n]", " ", src[i:j]))
            i = j
        elif c in "\"'":
            j = i + 1
            while j < n and src[j] != c and src[j] != "\n":
                j += 2 if src[j] == "\\" else 1
            j = min(j + 1, n)
            out.append(c + re.sub(r"[^\n]", " ", src[i + 1:j - 1]) + c if j - i >= 2 else src[i:j])
            i = j
        else:
            out.append(c)
            i += 1
    return "".join(out)


def waivers(src):
    """Line number -> set of rules waived on that line."""
    w = {}
    for no, line in enumerate(src.splitlines(), 1):
        m = WAIVER.search(line)
        if m:
            w[no] = {r.strip() for r in m.group(1).split(",") if r.strip()}
    return w


def line_of(text, pos):
    return text.count("\n", 0, pos) + 1


def is_zero_or_one(lit):
    s = lit.rstrip("uUlLfF") if not lit.lower().startswith("0x") else lit.rstrip("uUlL")
    try:
        v = int(s, 16) if s.lower().startswith("0x") else float(s)
    except ValueError:
        return False
    return v in (0.0, 1.0)


def find_types(code):
    for m in BUILTIN.finditer(code):
        yield line_of(code, m.start()), m.group(1)


def find_magic(code):
    for m in NUMBER.finditer(code):
        start = code.rfind("\n", 0, m.start()) + 1
        if re.match(r"\s*#\s*(include|line|pragma)\b", code[start:m.start()]):
            continue
        if not is_zero_or_one(m.group(1)):
            yield line_of(code, m.start()), m.group(1)


def enclosing_block_start(code, pos):
    depth = 0
    for i in range(pos - 1, -1, -1):
        c = code[i]
        if c == "}":
            depth += 1
        elif c == "{":
            if depth == 0:
                return i
            depth -= 1
    return 0


def find_faults(code):
    for m in ERROR_STMT.finditer(code):
        pos = m.start()
        stmt = max(code.rfind(";", 0, pos), code.rfind("{", 0, pos), code.rfind("}", 0, pos)) + 1
        head = code[stmt:pos].strip()
        if re.match(r"(if|else|while|for)\b", head):
            region = code[stmt:pos]  # unbraced body: nowhere to report
        else:
            region = code[enclosing_block_start(code, pos):pos]
        if not REPORT_CALL.search(region):
            yield line_of(code, pos), " ".join(m.group(0).split())[:70]


BARE_WORD = re.compile(r"\b(float|double|azos_f32|azos_f64|malloc|calloc|realloc|free|alloca)\b")
BARE_INCLUDE = re.compile(r"#\s*include\s*[<\"](math|stdlib|tgmath|fenv|complex)\.h[>\"]")
BARE_FLOAT = re.compile(r"(?<![A-Za-z0-9_.])(?:\d+\.\d*|\.\d+|\d+[eE][+-]?\d+)(?:[eE][+-]?\d+)?[fFlL]?(?![A-Za-z0-9_.])")
# A function definition at file level: name, parameter list, opening brace.
FUNC_DEF = re.compile(r"\b([A-Za-z_]\w*)\s*\(([^;{}()]|\([^()]*\))*\)\s*\{")
CALL = re.compile(r"\b([A-Za-z_]\w*)\s*\(")
NOT_A_FUNCTION = {"if", "for", "while", "switch", "return", "sizeof", "do", "else"}


def find_bare(code):
    """Floating point and dynamic memory in a file of a bare-metal unit (src is given for the includes)."""
    for m in BARE_WORD.finditer(code):
        yield line_of(code, m.start()), m.group(1)
    for m in BARE_FLOAT.finditer(code):
        start = code.rfind("\n", 0, m.start()) + 1
        if not re.match(r"\s*#\s*(include|line|pragma)\b", code[start:m.start()]):
            yield line_of(code, m.start()), "floating-point constant " + m.group(0)


def find_bare_includes(src):
    """The banned headers; looked for in the source itself, since strip() blanks the "..." of an include."""
    for m in BARE_INCLUDE.finditer(strip_comments(src)):
        yield line_of(src, m.start()), "#include of %s.h" % m.group(1)


def strip_comments(src):
    """Blank out comments only, keeping every newline in place."""
    return re.sub(r"/\*.*?\*/|//[^\n]*", lambda m: re.sub(r"[^\n]", " ", m.group(0)), src, flags=re.S)


def functions(code):
    """{name: (line, body)} of the functions defined in stripped code."""
    out = {}
    depth, i, n = 0, 0, len(code)
    while i < n:
        c = code[i]
        if c == "{":
            depth += 1
        elif c == "}":
            depth -= 1
        elif depth == 0:
            m = FUNC_DEF.match(code, i)
            if m and m.group(1) not in NOT_A_FUNCTION and (i == 0 or not (code[i - 1].isalnum() or code[i - 1] == "_")):
                j, d = m.end(), 1
                while j < n and d > 0:
                    d += (code[j] == "{") - (code[j] == "}")
                    j += 1
                out[m.group(1)] = (line_of(code, m.start()), code[m.end():j])
                i = j
                continue
        i += 1
    return out


def find_recursion(files):
    """files: {rel: stripped code} of ONE unit. Yields (rel, line, text) for every function that can
    reach itself through the functions the unit defines."""
    defs = {}
    for rel, code in files.items():
        for name, (ln, body) in functions(code).items():
            defs[name] = (rel, ln, body)
    calls = {name: {c for c in CALL.findall(body) if c in defs} for name, (_, _, body) in defs.items()}
    for name in sorted(defs):
        seen, todo = set(), list(calls[name])
        while todo:
            f = todo.pop()
            if f == name:
                rel, ln, _ = defs[name]
                yield rel, ln, "recursion: %s can call itself" % name
                break
            if f not in seen:
                seen.add(f)
                todo.extend(calls[f])


FINDERS = {"TYPES": find_types, "MAGIC": find_magic, "FAULT": find_faults, "BARE": find_bare}


def sources():
    for top in sorted({p.split("/")[0] for s in SCOPE.values() for p in s}):
        for d, _, files in os.walk(os.path.join(ROOT, top)):
            for f in sorted(files):
                if f.endswith((".c", ".h")):
                    yield os.path.relpath(os.path.join(d, f), ROOT).replace(os.sep, "/")


def scan():
    """{rule: {file: [(line, text), ...]}}"""
    found = {r: {} for r in FINDERS}
    units = {}
    for rel in sources():
        with open(os.path.join(ROOT, rel), encoding="utf-8", errors="replace") as fh:
            src = fh.read()
        code = strip(src)
        waived = waivers(src)
        if rel.startswith(SCOPE["BARE"]):
            units.setdefault(os.path.dirname(rel), {})[rel] = code
            extra = list(find_bare_includes(src))
            if extra:
                found["BARE"].setdefault(rel, []).extend(extra)
        for rule, finder in FINDERS.items():
            if not rel.startswith(SCOPE[rule]):
                continue
            if rule == "TYPES" and TYPES_HOME.search(rel):
                continue
            if rule == "MAGIC" and (TABLE_HOME.search(rel) or GENERATED.search(src[:600])):
                continue
            hits = [(ln, t) for ln, t in finder(code) if rule not in waived.get(ln, ()) or rule in ZERO]
            if hits:
                found[rule].setdefault(rel, []).extend(hits)
    for files in units.values():
        for rel, ln, text in find_recursion(files):
            found["BARE"].setdefault(rel, []).append((ln, text))
    return found


def counts(found):
    return {r: {f: len(h) for f, h in sorted(files.items())} for r, files in found.items() if r not in ZERO}


def area(rel):
    return rel.split("/")[0] + ("/" + rel.split("/")[1] if rel.startswith("apps/") else "")


def summary(found):
    areas = sorted({area(f) for files in found.values() for f in files})
    print("%-12s" % "area" + "".join("%9s" % r for r in FINDERS))
    for a in areas:
        print("%-12s" % a + "".join("%9d" % sum(len(h) for f, h in found[r].items() if area(f) == a)
                                    for r in FINDERS))
    print("%-12s" % "total" + "".join("%9d" % sum(len(h) for h in found[r].values()) for r in FINDERS))


def check(found):
    try:
        with open(BASELINE, encoding="utf-8") as fh:
            base = json.load(fh)
    except FileNotFoundError:
        print("check_rules: no baseline; run with --update-baseline first")
        return 1
    now = counts(found)
    worse, better = [], []
    for rule in ZERO:  # no baseline: a finding is a failure, whatever the baseline file says
        now[rule] = {f: len(h) for f, h in sorted(found[rule].items())}
    for rule in FINDERS:
        files = set(now[rule]) | (set() if rule in ZERO else set(base.get(rule, {})))
        for f in sorted(files):
            a, b = now[rule].get(f, 0), (0 if rule in ZERO else base.get(rule, {}).get(f, 0))
            if a > b:
                worse.append((rule, f, b, a))
            elif a < b:
                better.append((rule, f, b, a))
    for rule, f, b, a in worse:
        print("check_rules: %s %s: %d findings, baseline %d (all: --list %s %s)" % (rule, f, a, b, rule, f))
        for ln, t in found[rule][f][-12:]:
            print("    %s:%d  %s" % (f, ln, t))
    if better:
        print("check_rules: %d file(s) improved; run --update-baseline to lock the gain" % len(better))
    if worse:
        print("check_rules: FAILED (%d file(s) got worse). Fix them, or waive a line with "
              "/* rules: allow RULE -- reason */" % len(worse))
        return 1
    total = sum(sum(v.values()) for v in now.values())
    print("check_rules: OK (%d findings, none above the baseline)" % total)
    return 0


IG_PARAMS = os.path.join(ROOT, "sim", "ig_params.h")
VISUAL_CONFIG = os.path.join(ROOT, "groundstation", "js", "visual_config.js")
EYE_TOL_M = 1e-9


def check_eye():
    """IG_EYE_X/Y/Z_M must be AIRCRAFT.EYE [X, Y, Z] (X fwd, Y up, Z right) as (X, Z, -Y)."""
    with open(VISUAL_CONFIG, encoding="utf-8") as fh:
        js = fh.read()
    with open(IG_PARAMS, encoding="utf-8") as fh:
        h = fh.read()
    m = re.search(r"export const AIRCRAFT\s*=\s*\{.*?\bEYE:\s*\[([^\]]*)\]", js, re.S)
    ig = {k: re.search(r"#define\s+IG_EYE_%s_M\s+\(?\s*([-+0-9.eE]+)\s*\)?" % k, h) for k in "XYZ"}
    if not m or not all(ig.values()):
        print("check_rules: EYE: AIRCRAFT.EYE or IG_EYE_X/Y/Z_M not found")
        return 1
    X, Y, Z = (float(v) for v in m.group(1).split(","))
    want = {"X": X, "Y": Z, "Z": -Y}
    bad = [k for k in "XYZ" if abs(float(ig[k].group(1)) - want[k]) > EYE_TOL_M]
    if bad:
        print("check_rules: EYE: sim/ig_params.h IG_EYE_*_M (%s) differ from AIRCRAFT.EYE %s, which gives x %g, y %g, z %g"
              % (", ".join("%s %s" % (k, ig[k].group(1)) for k in "XYZ"), [X, Y, Z], want["X"], want["Y"], want["Z"]))
        return 1
    print("check_rules: EYE OK (IG_EYE_* = AIRCRAFT.EYE)")
    return check_view(js, h) | check_gear(js, h)


IG_HEADER = os.path.join(ROOT, "ig", "unreal", "AzosIG", "Source", "AzosIG", "Public", "AzosIG.h")
MOCK_IG = os.path.join(ROOT, "tools", "mock_cigi_ig.py")


def check_gear(js, h):
    """The Fenestron gear ratio has one value, IG_TR_GEAR_RATIO (params/sim_ig.ini): the ground
    station's AIRCRAFT.TR_RATIO, the Unreal IG's TrGearRatio and the mock IG's TR_GEAR equal it."""
    num = r"([-+]?[0-9.]+(?:[eE][-+]?[0-9]+)?)"
    m = re.search(r"#define\s+IG_TR_GEAR_RATIO\s+\(?\s*%s\s*\)?" % num, h)
    if not m:
        print("check_rules: GEAR: IG_TR_GEAR_RATIO not found in sim/ig_params.h")
        return 1
    want = float(m.group(1))
    others = []
    for path, pat, what in ((None, r"\bTR_RATIO:\s*" + num, "groundstation/js/visual_config.js TR_RATIO"),
                            (IG_HEADER, r"\bTrGearRatio\s*=\s*" + num, "AzosIG.h TrGearRatio"),
                            (MOCK_IG, r"^TR_GEAR\s*=\s*" + num, "tools/mock_cigi_ig.py TR_GEAR")):
        if path is None:
            text = js
        else:
            with open(path, encoding="utf-8") as fh:
                text = fh.read()
        g = re.search(pat, text, re.M)
        others.append((what, float(g.group(1)) if g else None))
    bad = [(w, v) for w, v in others if v is None or abs(v - want) > 1e-9]
    if bad:
        for w, v in bad:
            print("check_rules: GEAR: %s is %s, IG_TR_GEAR_RATIO is %g" % (w, "missing" if v is None else "%g" % v, want))
        return 1
    print("check_rules: GEAR OK (TR_RATIO, TrGearRatio, TR_GEAR = IG_TR_GEAR_RATIO %g)" % want)
    return 0


VIEW_TOL = 0.01      # deg, s
VIEW_ASPECT = 16.0 / 9.0  # the IG's FOV is horizontal: the ground station's vertical FOV at 16:9


def hfov(vfov_deg):
    """Horizontal FOV (deg) of a vertical one at VIEW_ASPECT."""
    return 2.0 * math.degrees(math.atan(VIEW_ASPECT * math.tan(math.radians(vfov_deg) / 2.0)))


def check_view(js, h):
    """The IG's cockpit view (sim/ig_params.h, sent over CIGI) = the ground station's CAMERA.COCKPIT:
    yaw is to the right there and to the left in the ground station, the FOV horizontal at 16:9."""
    num = r"([-+]?[0-9.]+(?:[eE][-+]?[0-9]+)?)"
    cam = re.search(r"export const CAMERA\s*=\s*\{(.*?)\n\};", js, re.S)
    cam = cam.group(1) if cam else ""
    fov = re.search(r"\bFOV:\s*\{[^}]*\bCOCKPIT:\s*" + num, cam)
    ck = re.search(r"\bCOCKPIT:\s*\{(.*?)\bGLANCE:\s*\{([^}]*)\}", cam, re.S)
    gs = {}
    if fov and ck:
        gs["FOV"] = float(fov.group(1))
        for k in ("BASE_YAW", "BASE_PITCH"):
            m = re.search(r"\b%s:\s*%s" % (k, num), ck.group(1))
            if m:
                gs[k] = float(m.group(1))
        for k in ("YAW", "PITCH", "FOV", "TIME_S", "HOLD_S"):
            m = re.search(r"\b%s:\s*%s" % (k, num), ck.group(2))
            if m:
                gs["GLANCE." + k] = float(m.group(1))
    pairs = (("IG_FOV_DEFAULT_DEG", "FOV", hfov, "CAMERA.FOV.COCKPIT at 16:9"),
             ("IG_VIEW_YAW_DEG", "BASE_YAW", lambda v: -v, "-CAMERA.COCKPIT.BASE_YAW"),
             ("IG_VIEW_PITCH_DEG", "BASE_PITCH", float, "CAMERA.COCKPIT.BASE_PITCH"),
             ("IG_GLANCE_YAW_DEG", "GLANCE.YAW", lambda v: -v, "-CAMERA.COCKPIT.GLANCE.YAW"),
             ("IG_GLANCE_PITCH_DEG", "GLANCE.PITCH", float, "CAMERA.COCKPIT.GLANCE.PITCH"),
             ("IG_GLANCE_FOV_DEG", "GLANCE.FOV", hfov, "CAMERA.COCKPIT.GLANCE.FOV at 16:9"),
             ("IG_GLANCE_TIME_S", "GLANCE.TIME_S", float, "CAMERA.COCKPIT.GLANCE.TIME_S"),
             ("IG_GLANCE_HOLD_S", "GLANCE.HOLD_S", float, "CAMERA.COCKPIT.GLANCE.HOLD_S"))
    bad = 0
    for name, key, conv, what in pairs:
        m = re.search(r"#define\s+%s\s+\(?\s*%s\s*\)?" % (name, num), h)
        if not m or key not in gs:
            print("check_rules: VIEW: %s or %s not found" % (name, what))
            bad = 1
            continue
        want = conv(gs[key])
        if abs(float(m.group(1)) - want) > VIEW_TOL:
            print("check_rules: VIEW: sim/ig_params.h %s %s differs from %s = %.4f" % (name, m.group(1), what, want))
            bad = 1
    if not bad:
        print("check_rules: VIEW OK (IG_VIEW_*, IG_FOV_DEFAULT_DEG, IG_GLANCE_* = CAMERA.COCKPIT)")
    return bad


def main(argv):
    found = scan()
    if "--update-baseline" in argv:
        with open(BASELINE, "w", encoding="utf-8", newline="\n") as fh:
            json.dump(counts(found), fh, indent=1, sort_keys=True)
            fh.write("\n")
        summary(found)
        return 0
    if "--check" in argv:
        return check(found) | check_eye()
    if "--list" in argv:
        i = argv.index("--list")
        rule = argv[i + 1] if i + 1 < len(argv) else ""
        prefix = argv[i + 2] if i + 2 < len(argv) else ""
        if rule not in FINDERS:
            print("rules: " + ", ".join(FINDERS))
            return 2
        for f, hits in sorted(found[rule].items()):
            if f.startswith(prefix):
                for ln, t in hits:
                    print("%s:%d  %s" % (f, ln, t))
        return 0
    summary(found)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
