#!/usr/bin/env python3
"""Import the hand-written fault code lists into the fault catalogue database (faults/*.ini).

Three catalogues exist today, each in its own code space:

    kernel   AZOS_KERNEL_FAULTS(X) X-macro list in kernel/include/azos/azos_faults.h
    hal_bus  BP_FLT_* #defines (0x0101-0x07FF) in hal/drivers/bus_params.h
    fcs      FLT_* enumerators of fcs_fault_t in apps/fcs/include/fcs_types.h

The importer reads a list only while it is still hand-written (no "GENERATED from" banner; for
the flight software, while fcs_types.h still holds the enumeration) and merges it into the
database the same way as tools/import_params.py: new codes are added, changed codes and texts
replace the old ones (the texts only while the entry is not "reviewed"), codes no longer in the
list are removed unless --keep is given, and everything else in the file stays as it is.

Each new entry is filled in from the sources: the maintenance names of fcs_maint.c
(fault_name) and of sim/devices/busmon.c, the functions that use the code (detection) and the
HLRs of their @trace tags, the HAL bus severity and source of the HAL_SITL_FAULT calls, and a
crew alert and severity for the flight-software codes from the CAS table (by name; such entries
get status = assumed for review).

Usage:
    python tools/import_faults.py              import every list that is still hand-written
    python tools/import_faults.py --strip      also replace the enumeration in fcs_types.h by
                                               #include "fcs_faults.h" (after an import)
    python tools/import_faults.py --dry-run | --keep
"""

import argparse
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import azos_db as db  # noqa: E402

SEVERITIES = ("INFO", "ADVISORY", "CAUTION", "WARNING", "FATAL")
HAL_SEV = {"BP_SEV_INFO": "INFO", "BP_SEV_WARNING": "ADVISORY", "BP_SEV_FAULT": "CAUTION"}

KERNEL_DOC = """Every point that detects a fault has its own code. A catalogue entry gives the code, its
severity, its name and its meaning, including what the record's detail field holds. The fault
log (azos_fault_raise, AZOS_FAULT) looks the severity up in the catalogue. The constants of the
fault log (code ranges, source field, record layout) are in azos_fault_params.h.

Code ranges:

| Range         | Catalogue                                         |
|---------------|---------------------------------------------------|
| 0x0001-0x0FFF | kernel and processor port (this file)             |
| 0x1000-0x1FFF | HAL                                               |
| 0x2000-0x7FFF | flight software                                   |

Pattern for another component (its catalogue is a file faults/<name>.ini of the fault
catalogue database, which generates the X() list):

@code
// app_faults.h: the catalogue, one X() entry per detection point
#define APP_FAULTS(X) \\
    X(APP_FLT_IMU_MISCOMPARE, 0x2001u, AZOS_SEV_CAUTION, "IMU miscompare. Detail: lane.")
enum { APP_FAULTS(AZOS_FAULT_ENUM) APP_FLT_END_ };

// app_faults.c: the table given to AZOS
const azos_fault_def_t app_fault_table[] = { APP_FAULTS(AZOS_FAULT_DEF) };

// configuration: cfg.faults = app_fault_table; cfg.n_faults = number of entries;
// each .c file:  #define AZOS_FILE_ID AZOS_FILE_FCS_NAV   (azos_files.h)
// detection:     (void)AZOS_FAULT(os, APP_FLT_IMU_MISCOMPARE, lane);
@endcode"""

CATALOGUES = [
    {"id": "kernel", "db": "faults/kernel.ini", "source": "kernel/include/azos/azos_faults.h",
     "header": "kernel/include/azos/azos_faults.h", "guard": "AZOS_FAULTS_H",
     "template": "kernel", "prefix": "AZOS_FLT_", "xmacro": "AZOS_KERNEL_FAULTS",
     "subsystem": "kernel", "dirs": ("kernel/src", "ports"), "dal": "A",
     "space": "AZOS fault log (azos_fault_raise, AZOS_FAULT): kernel range 0x0001-0x0FFF",
     "head": [("brief", "Central fault catalogue of the AZOS kernel."),
              ("doc", KERNEL_DOC), ("code_min", "0x0001"), ("code_max", "0x0FFF"),
              ("llr", "LLR-AZOS-CAT-001"), ("trace", "HLR-AZOS-061")]},
    {"id": "hal_bus", "db": "faults/hal_bus.ini", "source": "hal/drivers/bus_params.h",
     "header": "hal/drivers/bus_faults.h", "guard": "BUS_FAULTS_H", "template": "defines",
     "prefix": "BP_FLT_", "xmacro": "BP_FAULTS", "subsystem": "HAL bus drivers",
     "dirs": ("hal/sitl", "hal/drivers"), "dal": "A",
     "space": "HAL bus fault log of each lane (hal_sitl_bus_fault, HAL_SITL_FAULT): group "
              "(1-7) in the high byte, index (0-31) in the low byte",
     "head": [("brief", "Fault codes of the HAL bus drivers (ARINC 429, MIL-STD-1553B, RS-422 "
                        "and the other buses of bus_params.h)."),
              ("code_min", "0x0100"), ("code_max", "0x07FF"),
              ("llr", "LLR-HAL-CAT-001"), ("trace", "HLR-AZOS-061")]},
    {"id": "fcs", "db": "faults/fcs.ini", "source": "apps/fcs/include/fcs_types.h",
     "header": "apps/fcs/include/fcs_faults.h", "guard": "FCS_FAULTS_H", "template": "enum",
     "prefix": "FLT_", "xmacro": "FCS_FAULTS", "enum_type": "fcs_fault_t", "none": "FLT_NONE",
     "subsystem": "flight software", "dirs": ("apps/fcs/src", "apps/fcs/lanes"), "dal": "A",
     "space": "FCS fault log of partition P2 (fcs_fault_set, NVM fault records): 8-bit codes "
              "1-255",
     "head": [("brief", "Fault codes of the flight software (fault log of partition P2)."),
              ("code_min", "1"), ("code_max", "255"),
              ("llr", "LLR-FCS-CAT-001"), ("trace", "HLR-AZOS-061"),
              ("reserved", "230-239, 300-339: held for work in progress on other branches; "
                           "codes above 255 need a wider fcs_fault_entry_t::code")]},
]

# Crew alerts of flight-software faults, by fault name (CAS names of fcs_types.h). The importer
# takes the severity from the highest CAS level; entries so filled get status = assumed.
CAS_OF = {
    "FLT_ENG_FAIL": "CAS_ENG1_FAIL CAS_ENG2_FAIL",
    "FLT_ENG_FLAMEOUT": "CAS_ENG1_FAIL CAS_ENG2_FAIL CAS_ENG1_RELIGHT CAS_ENG2_RELIGHT",
    "FLT_ENG_START_ABORT": "CAS_ENG1_START_ABORT CAS_ENG2_START_ABORT",
    "FLT_ENG_OVERTEMP": "CAS_ENG1_OVERTEMP CAS_ENG2_OVERTEMP",
    "FLT_ENG_OVERTORQUE": "CAS_ENG1_OVERTQ CAS_ENG2_OVERTQ",
    "FLT_NR_LOW": "CAS_ROTOR_LOW", "FLT_NR_HIGH": "CAS_ROTOR_HIGH",
    "FLT_LAW_DEGRADED": "CAS_FCS_DEGRADED", "FLT_LAW_DIRECT": "CAS_FCS_DIRECT",
    "FLT_HYD_LOW": "CAS_HYD1 CAS_HYD2", "FLT_POWER_LOW": "CAS_POWER",
    "FLT_LANE_VOTED_OUT": "CAS_LANE_A CAS_LANE_B CAS_LANE_C", "FLT_IBIT_FAIL": "CAS_IBIT",
    "FLT_ENG_OIL_PRESS": "CAS_ENG1_OIL_PRESS CAS_ENG2_OIL_PRESS",
    "FLT_ENG_OIL_TEMP": "CAS_ENG1_OIL_TEMP CAS_ENG2_OIL_TEMP",
    "FLT_ENG_CHIP": "CAS_ENG1_CHIP CAS_ENG2_CHIP",
    "FLT_ENG_N2_HIGH": "CAS_ENG1_OVSPD CAS_ENG2_OVSPD",
    "FLT_ENG_OSP_TRIP": "CAS_ENG1_OVSPD CAS_ENG2_OVSPD",
    "FLT_FUEL_PRESS": "CAS_FUEL1_PRESS CAS_FUEL2_PRESS",
    "FLT_FUEL_FILTER": "CAS_FUEL1_FILTER CAS_FUEL2_FILTER",
    "FLT_FUEL_PUMP": "CAS_FUEL1_PUMP CAS_FUEL2_PUMP", "FLT_FUEL_XFER": "CAS_XFER_PUMP",
    "FLT_FUEL_LOW_LEVEL": "CAS_FUEL_LOW", "FLT_FUEL_LOW_QTY": "CAS_FUEL_LOW",
    "FLT_FUEL_LEAK": "CAS_FUEL_LEAK", "FLT_MGB_OIL_PRESS": "CAS_MGB_OIL_PRESS",
    "FLT_MGB_OIL_TEMP": "CAS_MGB_OIL_TEMP", "FLT_MGB_CHIP": "CAS_MGB_CHIP",
    "FLT_TGB_CHIP": "CAS_TGB_CHIP", "FLT_TGB_OIL_TEMP": "CAS_TGB_OIL_TEMP",
    "FLT_VIB_MR_1R": "CAS_VIBRATION", "FLT_VIB_MR_NR": "CAS_VIBRATION",
    "FLT_VIB_TR_SHAFT": "CAS_VIBRATION",
    "FLT_ACT_RAM_JAM": "CAS_ACT_FWD_FAIL CAS_ACT_LEFT_FAIL CAS_ACT_RIGHT_FAIL CAS_ACT_TAIL_FAIL",
    "FLT_ACT_SPOOL_JAM": "CAS_ACT_FWD_FAIL CAS_ACT_LEFT_FAIL CAS_ACT_RIGHT_FAIL CAS_ACT_TAIL_FAIL",
    "FLT_ACT_NO_CHANNEL": "CAS_ACT_FWD_FAIL CAS_ACT_LEFT_FAIL CAS_ACT_RIGHT_FAIL CAS_ACT_TAIL_FAIL",
    "FLT_ACT_BYPASS1": "CAS_ACT_FWD_DEG CAS_ACT_LEFT_DEG CAS_ACT_RIGHT_DEG CAS_ACT_TAIL_DEG",
    "FLT_ACT_BYPASS2": "CAS_ACT_FWD_DEG CAS_ACT_LEFT_DEG CAS_ACT_RIGHT_DEG CAS_ACT_TAIL_DEG",
    "FLT_SENSOR": "CAS_SENSOR_DEGRADED", "FLT_SENSOR_INVALID": "CAS_SENSOR_DEGRADED",
    "FLT_AIRSPEED_UNREL": "CAS_AIR_FAIL", "FLT_BARO_ALT_UNREL": "CAS_AIR_FAIL",
    "FLT_BARO_VS_UNREL": "CAS_AIR_FAIL", "FLT_NAV_GNSS_REJECT": "CAS_GNSS_FAIL",
}
# Codes that the software computes from a base code: {name prefix: (base, how)}.
CODE_FAMILIES = {
    "AZOS_FLT_REPORTED_": ("AZOS_FLT_REPORTED_FIRST",
                           "code AZOS_FLT_REPORTED_FIRST + error class of the report"),
}

# Functions that only turn a code into its name: not detection points.
NAMING_FUNCTIONS = {"fault_name", "busmon_fault_name"}
CAS_LEVEL_SEV = {"CAS_WARNING": "WARNING", "CAS_CAUTION": "CAUTION", "CAS_ADVISORY": "ADVISORY"}


# ---- Reading the lists -----------------------------------------------------------------------

def c_unescape_join(text):
    """The text of adjacent C string literals."""
    return "".join(re.findall(r'"((?:[^"\\]|\\.)*)"', text))


def read_kernel(text):
    """[(name, code, severity, meaning)] of the AZOS_KERNEL_FAULTS X-macro."""
    m = re.search(r"#\s*define\s+AZOS_KERNEL_FAULTS\(X\)(.*?)(?:\n\s*\n|\n/\*\*)", text, re.S)
    if not m:
        return []
    body = m.group(1).replace("\\\n", " ")
    out = []
    for mm in re.finditer(r"X\(\s*(\w+)\s*,\s*(0x[0-9A-Fa-f]+|\d+)[uU]?\s*,\s*AZOS_SEV_(\w+)\s*,"
                          r"((?:\s*\"(?:[^\"\\]|\\.)*\")+)\s*\)", body):
        out.append((mm.group(1), mm.group(2), mm.group(3), c_unescape_join(mm.group(4)),
                    ""))
    return out


def read_hal(text):
    """[(name, code, None, meaning, detail)] of the BP_FLT_* fault-code #defines."""
    out = []
    for mm in re.finditer(r"^\s*#\s*define\s+(BP_FLT_\w+)\s+(0x0[0-9A-Fa-f]{3})[uU]?\s*"
                          r"(?:/\*\*<\s*(.*?)\s*\*/)?\s*$", text, re.M):
        meaning = " ".join((mm.group(3) or "").split())
        detail = ""
        k = meaning.lower().find("detail:")
        if k >= 0:
            detail = meaning[k + len("detail:"):].strip().rstrip(".")
            meaning = meaning[:k].strip()
        out.append((mm.group(1), mm.group(2), None, meaning.rstrip("."), detail))
    return out


def enum_block(text, enum_type):
    return re.search(r"(/\*\*[^\n]*\*/\s*\n)?typedef\s+enum\s*\{([^{}]*)\}\s*%s\s*;" % enum_type,
                     text)


def read_fcs(text):
    """[(name, code, None, comment, detail, group)] of the fcs_fault_t enumerators."""
    m = enum_block(text, "fcs_fault_t")
    if not m:
        return None
    body = m.group(2)
    out = []
    prev = -1
    group = ""
    # walk entries with their trailing comments; group comments are plain /* ... */ lines
    pos = 0
    toks = re.finditer(r"/\*\*<(.*?)\*/|/\*(.*?)\*/|(\w+)\s*(?:=\s*(\d+))?\s*,?", body, re.S)
    last = None
    for t in toks:
        if t.group(1) is not None:
            if last is not None:
                last[3] = (last[3] + " " + " ".join(t.group(1).split())).strip()
            continue
        if t.group(2) is not None:
            c = " ".join(t.group(2).split())
            if c.startswith("rules:"):
                continue
            group = c
            continue
        name = t.group(3)
        if not name or not name.startswith("FLT_"):
            continue
        if name == "FLT_NONE":
            prev = int(t.group(4) or 0)
            continue
        code = int(t.group(4)) if t.group(4) else prev + 1
        prev = code
        last = [name, str(code), None, "", "", group]
        out.append(last)
    res = []
    for name, code, sev, comment, detail, grp in out:
        c = re.sub(r"^\(\d+\)\s*", "", comment)
        k = c.lower().find("detail:")
        if k >= 0:
            detail = c[k + len("detail:"):].strip().rstrip(".")
            c = c[:k].strip().rstrip(";").strip()
        res.append((name, code, sev, c.rstrip("."), detail, grp))
    return res


# ---- Sources for the other fields ------------------------------------------------------------

def maint_names():
    """{FLT name: text} from fault_name() of fcs_maint.c, {BP name: text} from busmon.c."""
    out = {}
    p = "apps/fcs/src/fcs_maint.c"
    if os.path.exists(os.path.join(db.ROOT, p)):
        for m in re.finditer(r'case\s+(FLT_\w+)\s*:\s*n\s*=\s*"([^"]*)"', db.read_text(p)):
            out[m.group(1)] = m.group(2)
    p = "sim/devices/busmon.c"
    if os.path.exists(os.path.join(db.ROOT, p)):
        for m in re.finditer(r'\{\s*(BP_FLT_\w+)\s*,\s*"([^"]*)"\s*\}', db.read_text(p)):
            out[m.group(1)] = m.group(2)
    return out


def glossary_texts():
    """Meanings of FLT_* written in tools/gen_glossary.py (for enumerators without a comment)."""
    p = "tools/gen_glossary.py"
    out = {}
    if os.path.exists(os.path.join(db.ROOT, p)):
        for m in re.finditer(r'"(FLT_\w+)":\s*"((?:[^"\\]|\\.)*)"', db.read_text(p)):
            out.setdefault(m.group(1), m.group(2))
    return out


def cas_table():
    """{CAS name: (text, level)} from fcs_types.h and the k_cas table of fcs_lane.c."""
    names = []
    t = db.read_text("apps/fcs/include/fcs_types.h")
    m = re.search(r"typedef\s+enum\s*\{([^{}]*)\}\s*fcs_cas_t\s*;", t)
    if m:
        names = [n for n in re.findall(r"\b(CAS_\w+)\b", db.strip_c_comments(m.group(1)))
                 if n != "CAS_COUNT"]
    rows = []
    p = "apps/fcs/src/fcs_lane.c"
    if os.path.exists(os.path.join(db.ROOT, p)):
        m = re.search(r"k_cas\[CAS_COUNT\]\s*=\s*\{(.*?)\};", db.read_text(p), re.S)
        if m:
            rows = re.findall(r'\{\s*"([^"]*)"\s*,\s*(CAS_\w+)\s*\}', m.group(1))
    return {n: rows[i] for i, n in enumerate(names) if i < len(rows)}


def detection_tables():
    """{FLT name: (text, detection)} from the parallel tables of fcs_drivetrain.c: the fault
    table (k_eng_fault, k_sys_fault), the detection enumeration it is indexed by (DTE_*, DTS_* of
    fcs_dt_types.h, whose comments describe the detection) and the persistence table."""
    out = {}
    src = "apps/fcs/src/fcs_drivetrain.c"
    hdr = "apps/fcs/include/fcs_dt_types.h"
    if not (os.path.exists(os.path.join(db.ROOT, src)) and os.path.exists(os.path.join(db.ROOT, hdr))):
        return out
    c = db.read_text(src)
    h = db.read_text(hdr)
    for fault_tab, persist_tab, count in (("k_eng_fault", "k_eng_persist", "DTE_COUNT"),
                                          ("k_sys_fault", "k_sys_persist", "DTS_COUNT")):
        m = re.search(r"%s\[%s\]\s*=\s*\{([^}]*)\}" % (fault_tab, count), c)
        e = re.search(r"typedef\s+enum\s*\{([^{}]*%s[^{}]*)\}" % count, h)
        p = re.search(r"%s\[%s\]\s*=\s*\{(.*?)\};" % (persist_tab, count), c, re.S)
        if not (m and e):
            continue
        faults = re.findall(r"\bFLT_\w+\b", m.group(1))
        dets = re.findall(r"^\s*(D\w+)\s*(?:=\s*\d+)?\s*,?\s*/\*\*<\s*(.*?)\s*\*/", e.group(1), re.M)
        pers = re.findall(r"FCS_HALF_FRAMES\((\w+)\)", p.group(1)) if p else []
        for k, f in enumerate(faults):
            if k >= len(dets):
                break
            det, text = dets[k]
            d = "fcs_drivetrain.c %s[%s]" % (fault_tab, det)
            if k < len(pers):
                d += ", persistence %s" % pers[k]
            out[f] = (text.rstrip("."), d)
    return out


def functions(dirs):
    """[(path, function, [HLRs], body)] of the C functions under dirs."""
    out = []
    for d in dirs:
        full = os.path.join(db.ROOT, d)
        if not os.path.isdir(full):
            continue
        for base, subdirs, files in os.walk(full):
            subdirs.sort()
            for f in sorted(files):
                if not f.endswith(".c"):
                    continue
                path = db.rel(os.path.join(base, f))
                lines = db.read_text(path).split("\n")
                i = 0
                while i < len(lines):
                    if lines[i].startswith("{"):
                        k = i - 1
                        head = ""
                        while k >= 0 and lines[k].strip() and not lines[k].strip().endswith("*/") \
                                and not lines[k].startswith("}"):
                            head = lines[k] + " " + head
                            k -= 1
                        block = []
                        if k >= 0 and lines[k].strip().endswith("*/"):
                            j = k
                            while j >= 0 and "/*" not in lines[j]:
                                j -= 1
                            block = lines[j:k + 1]
                        name = re.findall(r"(\w+)\s*\(", head)
                        end = i + 1
                        while end < len(lines) and not lines[end].startswith("}"):
                            end += 1
                        hlrs = []
                        for b in block:
                            if "@trace" in b or hlrs:
                                hlrs += re.findall(r"HLR-[A-Z]+-\d{3}", b)
                        body = db.strip_c_comments("\n".join(lines[i:end + 1]))
                        if name:
                            out.append((path, name[0], sorted(set(hlrs)), body))
                        i = end + 1
                        continue
                    i += 1
    return out


def hal_calls(dirs):
    """{BP name: (set of BP_SEV_*, set of BP_SRC_*)} from the HAL_SITL_FAULT calls."""
    out = {}
    for d in dirs:
        full = os.path.join(db.ROOT, d)
        if not os.path.isdir(full):
            continue
        for f in sorted(os.listdir(full)):
            if f.endswith(".c"):
                text = db.read_text("%s/%s" % (d, f))
                for m in re.finditer(r"\b(BP_FLT_\w+)\s*,\s*(BP_SEV_\w+)\s*,\s*(BP_SRC_\w+)", text):
                    s = out.setdefault(m.group(1), (set(), set()))
                    s[0].add(m.group(2))
                    s[1].add(m.group(3))
    return out


def src_names():
    """{BP_SRC_*: text} from bus_params.h or its database."""
    out = {}
    for f in db.load_dir(db.PARAMS_DIR):
        for s in f.items():
            if s.name.startswith("BP_SRC_"):
                out[s.name] = s.text("desc").replace("Source: ", "")
    return out


ACRONYMS = {"CCDL", "OS", "IBIT", "PBIT", "CBIT", "MCE", "CPU", "RAM", "ROM", "NVM", "IO", "N1",
            "N2", "TOT", "FMS", "GNSS", "IMU", "AHRS", "MGB", "TGB", "LVDT", "CRC", "HAL", "SSM",
            "A429", "A825", "CAN", "SPI", "RS422", "DIS", "ADC", "ADS", "LRU", "TAT"}


def sentence_case(maint):
    """A maintenance name (upper case) as a sentence, acronyms kept: 'OS BUDGET' -> 'OS budget'."""
    words = maint.split()
    out = [w if w in ACRONYMS or any(c.isdigit() for c in w) else w.lower() for w in words]
    if out and out[0] == out[0].lower():
        out[0] = out[0][:1].upper() + out[0][1:]
    return " ".join(out)


# ---- Merge -----------------------------------------------------------------------------------

def entry(cat, name, code, sev, text, detail, maint, funcs, extra):
    """Key pairs of a new or refreshed entry."""
    users = [(p, fn, h) for p, fn, h, body in funcs
             if fn not in NAMING_FUNCTIONS and re.search(r"\b%s\b" % name, body)]
    table = extra["dt"].get(name)
    for prefix, (base, how) in CODE_FAMILIES.items():
        if not users and name.startswith(prefix):
            # code computed from a base code
            users = [(p, fn, h) for p, fn, h, body in funcs if re.search(r"\b%s\b" % base, body)]
            table = (None, how)
    if not users and table and table[0] is not None:
        # used through a fault table: the functions that read the table
        tab = re.search(r"(k_\w+)\[", table[1]).group(1)
        users = [(p, fn, h) for p, fn, h, body in funcs if re.search(r"\b%s\b" % tab, body)]
    hlrs =sorted({h for _, _, hs in users for h in hs}, key=lambda x: (x.split("-")[1], x))
    det = "; ".join("%s %s()" % (os.path.basename(p), fn) for p, fn, _ in users[:6])
    if len(users) > 6:
        det += "; and %d more" % (len(users) - 6)
    if table:
        det = table[1] + ("; " + det if det else "")
    status = "imported"
    pairs = [("code", code)]
    alert = ""
    source = cat["subsystem"]
    log_sev = None
    if cat["id"] == "fcs":
        cas = extra["cas"]
        names = CAS_OF.get(name, "").split()
        texts = [cas[c][0] for c in names if c in cas]
        levels = [CAS_LEVEL_SEV.get(cas[c][1]) for c in names if c in cas]
        alert = ", ".join(texts)
        sev = max(levels, key=SEVERITIES.index) if levels else "CAUTION"
        status = "assumed"
        files = sorted({os.path.basename(p) for p, _, _ in users})
        source = "flight software" + (" (%s)" % ", ".join(files) if files else "")
    elif cat["id"] == "hal_bus":
        calls = extra["hal"].get(name, (set(), set()))
        sevs = sorted(calls[0], key=lambda s: SEVERITIES.index(HAL_SEV.get(s, "INFO")))
        sev = HAL_SEV.get(sevs[-1], "CAUTION") if sevs else "CAUTION"
        log_sev = ", ".join(sevs) if sevs else None
        srcs = [extra["src"].get(s, s) for s in sorted(calls[1])]
        source = "HAL bus drivers" + (" (%s)" % ", ".join(srcs) if srcs else "")
        status = "assumed"
    pairs += [("severity", sev)]
    if log_sev:
        pairs.append(("log_sev", log_sev))
    pairs += [("text", text or "?"), ("detail", detail or None), ("source", source),
              ("detection", det or "?"), ("alert", alert or "none"),
              ("maint", maint or None), ("response", None), ("hlr", " ".join(hlrs) or "?"),
              ("status", status if text else "assumed")]
    return pairs


def import_catalogue(cat, args, extra, report):
    path = cat["source"]
    if not os.path.exists(os.path.join(db.ROOT, path)):
        return False
    text = db.read_text(path)
    if cat["template"] == "enum":
        rows = read_fcs(text)
        if rows is None:
            return False
    else:
        if db.is_generated(text):
            return False
        rows = read_kernel(text) if cat["template"] == "kernel" else read_hal(text)
        rows = [r + ("",) for r in rows]
    maint = extra["maint"]
    gloss = extra["gloss"]
    funcs = functions(cat["dirs"])
    full = os.path.join(db.ROOT, cat["db"])
    new_file = not os.path.exists(full)
    if new_file:
        lines = ["# Fault catalogue database: %s." % cat["id"],
                 "# Format: docs/design/fault-catalogue.md section 1. Generate with "
                 "python tools/gen_faults.py.", ""]
        head = [("header", cat["header"]), ("guard", cat["guard"]),
                ("template", cat["template"]), ("prefix", cat["prefix"]),
                ("xmacro", cat["xmacro"]), ("enum_type", cat.get("enum_type")),
                ("none", cat.get("none")), ("dal", cat["dal"]), ("space", cat["space"]),
                ("import", cat["source"] if cat["source"] != cat["header"] else None)]
        head += cat.get("head", [])
        lines += db.format_section("catalogue", head)
        tdb = db.TextDb("\n".join(lines) + "\n")
    else:
        tdb = db.TextDb(db.read_text(cat["db"]))
    cur = db.parse_db(cat["db"], tdb.text())
    known = {s.name: s for s in cur.items()}
    groups = {s.name for s in cur.sections if s.kind == "group"}
    last = "catalogue"
    seen = set()
    added = changed = removed = 0
    cur_group = None
    for name, code, sev, meaning, detail, grp in rows:
        if grp and grp != cur_group and cat["template"] == "enum":
            cur_group = grp
            title = grp.split(";")[0].split(":")[0].strip().rstrip(".")
            title = re.sub(r"\s*\(.*$", "", title) if len(title) > 70 else title
            if title not in groups:
                tdb.insert_after(last, db.format_section("group: %s" % title,
                                                         [("doc", grp if grp != title else None)]))
                groups.add(title)
            last = "group: %s" % title
        seen.add(name)
        text_ = meaning or gloss.get(name, "") or extra["dt"].get(name, ("",))[0] or \
            sentence_case(maint.get(name, "")) or \
            "(from the name) " + name[len(cat["prefix"]):].replace("_", " ").lower()
        pairs = entry(cat, name, code, sev, text_, detail, maint.get(name), funcs, extra)
        if name not in known:
            tdb.insert_after(last, db.format_section(name, pairs))
            added += 1
            report.append("  + %s %s = %s" % (cat["db"], name, code))
        else:
            sec = known[name]
            pd = dict(pairs)
            diffs = []
            keys = ["code"]
            if cat["template"] == "kernel":
                keys += ["severity", "text"]
            if sec.get("status") != "reviewed":
                keys += ["text", "detail", "maint"]
            for key in keys:
                newv = pd.get(key)
                if key == "text" and not meaning:
                    continue
                oldv = sec.get(key) if key in sec.keys else None
                if " ".join((newv or "").split()) != " ".join((oldv or "").split()) and \
                        key not in diffs:
                    diffs.append(key)
                    if newv is None:
                        tdb.remove_key(name, key)
                    else:
                        tdb.set_key(name, key, newv, order=db.FAULT_KEY_ORDER)
            if diffs:
                changed += 1
                report.append("  ~ %s %s: %s" % (cat["db"], name, ", ".join(diffs)))
        last = name
    if not args.keep:
        for name in known:
            if name not in seen:
                tdb.remove(name)
                removed += 1
                report.append("  - %s %s (no longer in %s)" % (cat["db"], name, path))
    report.append("%s -> %s: %d new, %d changed, %d removed%s" % (
        path, cat["db"], added, changed, removed, " (new file)" if new_file else ""))
    if not args.dry_run:
        db.write_text(cat["db"], tdb.text())
    return True


def strip_fcs_enum(report, dry):
    """Replace the fcs_fault_t enumeration of fcs_types.h by #include "fcs_faults.h"."""
    p = "apps/fcs/include/fcs_types.h"
    text = db.read_text(p)
    m = enum_block(text, "fcs_fault_t")
    if not m:
        return
    start = m.start()
    # the doc comment right above the typedef goes too
    pre = text[:start]
    k = pre.rfind("/**")
    if k >= 0 and pre[k:].count("*/") == 1 and pre[k:].strip().endswith("*/") and \
            "\n\n" not in pre[k:]:
        start = k
    new = text[:start].rstrip("\n") + "\n\n" + text[m.end():].lstrip("\n")
    if '#include "fcs_faults.h"' not in new:
        new = re.sub(r'(#include "fcs_dt_types.h"\n)', r'\1#include "fcs_faults.h"\n', new, 1)
        if '#include "fcs_faults.h"' not in new:
            new = re.sub(r'(#include "[^"]+"\n)(?!#include)', r'\1#include "fcs_faults.h"\n', new, 1)
    report.append("%s: fcs_fault_t enumeration replaced by #include \"fcs_faults.h\"" % p)
    if not dry:
        db.write_text(p, new)


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--keep", action="store_true")
    ap.add_argument("--strip", action="store_true",
                    help="remove the imported enumeration from fcs_types.h")
    args = ap.parse_args(argv)
    extra = {"maint": maint_names(), "gloss": glossary_texts(), "cas": cas_table(),
             "hal": hal_calls(("hal/sitl", "hal/drivers")), "src": src_names(),
             "dt": detection_tables()}
    report = []
    done = 0
    for cat in CATALOGUES:
        if import_catalogue(cat, args, extra, report):
            done += 1
    if args.strip:
        strip_fcs_enum(report, args.dry_run)
    for r in report:
        print(r)
    print("import_faults: %d list(s) imported%s" % (done, " (dry run)" if args.dry_run else ""))
    if done and not args.dry_run:
        print("next: python tools/import_params.py (if bus_params.h changed), "
              "python tools/gen_faults.py, python tools/gen_params.py")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
