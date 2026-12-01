#!/usr/bin/env python3
"""Generate the function names of the fault records for the ground station.

A fault record in RAM points at the name of the function that raised it (AZOS_SITE, __func__).
The 26-byte record written to NVM keeps only the CRC-16 of that name (LLR-AZOS-FLT-004:
CRC-16/CCITT-FALSE, initial value 0xFFFF, polynomial 0x1021, over at most AZOS_FAULT_NAME_MAX
characters), so a record read back from NVM, or from the maintenance port, has the file and
the CRC but not the name. This script reads every source file of the AZOS file table
(kernel/include/azos/azos_files.h: kernel, port, HAL, flight software and test files), finds
the functions each defines and writes, per file, the CRC of each function name and the name:

    groundstation/js/func_names.js   FUNC_NAMES and funcName(file, crc) for the OS tab and the
                                     maintenance fault log

    python tools/gen_func_names.py           write the table
    python tools/gen_func_names.py --check   exit 1 when it is out of date (CI)

The ground station looks a CRC up in the record's file first; two functions of one file with
the same CRC are both given ("a | b") and reported as a warning. Plain Python 3.6 or later,
standard library only.
"""

import argparse
import binascii
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import azos_db as db  # noqa: E402

FILES_H = "kernel/include/azos/azos_files.h"
PARAMS_H = "kernel/include/azos/azos_fault_params.h"
JS_PATH = "groundstation/js/func_names.js"
TOOL = "tools/gen_func_names.py"
CRC_INIT = 0xFFFF
CHECK_TEXT = b"123456789"
CHECK_CRC = 0x29B1
KEYWORDS = {"if", "for", "while", "switch", "return", "sizeof", "do", "else"}


def name_crc(name, limit):
    """CRC-16/CCITT-FALSE of the first `limit` characters of a name (azos_faults.c name_crc)."""
    return binascii.crc_hqx(name[:limit].encode("ascii"), CRC_INIT)


def name_max():
    """AZOS_FAULT_NAME_MAX of the kernel parameters."""
    m = re.search(r"#define\s+AZOS_FAULT_NAME_MAX\s+(\d+)u?", db.read_text(PARAMS_H))
    if not m:
        raise SystemExit("gen_func_names: AZOS_FAULT_NAME_MAX not found in %s" % PARAMS_H)
    return int(m.group(1))


def file_table():
    """[(id, path)] of the AZOS file table, the unknown file ('?') left out."""
    rows = re.findall(r'X\(\s*(AZOS_FILE_\w+)\s*,\s*(0x[0-9A-Fa-f]+)u?\s*,\s*"([^"]*)"\s*\)',
                      db.read_text(FILES_H))
    return [(int(i, 16), p) for _, i, p in rows if p != "?"]


def functions(path):
    """Names of the functions defined in a C file, in file order. A definition is a header
    (the lines above a '{' in column 0, back to a blank line or the end of a declaration) that
    names a function: an identifier and its parameter list, with no '=' (an initialiser)."""
    lines = db.strip_c_comments(db.read_text(path)).split("\n")
    out = []
    for i, ln in enumerate(lines):
        if not ln.startswith("{"):
            continue
        head = []
        k = i - 1
        while k >= 0:
            s = lines[k].strip()
            if not s or s.startswith("#") or s.endswith(";") or s.endswith("}") or s.endswith("{"):
                break
            head.insert(0, s)
            k -= 1
        text = " ".join(head)
        if "=" in text.split("(")[0]:
            continue
        m = re.search(r"\b([A-Za-z_]\w*)\s*\(", text)
        if m and m.group(1) not in KEYWORDS and m.group(1) not in out:
            out.append(m.group(1))
    return out


def build(limit):
    """{path: {crc: [names]}} of the file table, and the warnings."""
    table, warnings = {}, []
    for fid, path in file_table():
        if not os.path.exists(os.path.join(db.ROOT, path)):
            warnings.append("%s (file 0x%04X) not found" % (path, fid))
            continue
        crcs = {}
        for name in functions(path):
            crcs.setdefault(name_crc(name, limit), []).append(name)
        for c, names in sorted(crcs.items()):
            if len(names) > 1:
                warnings.append("%s: CRC 0x%04X shared by %s" % (path, c, ", ".join(names)))
        table[path] = crcs
    return table, warnings


def gen_js(table, limit):
    out = ["// " + db.banner("the source files of %s" % FILES_H, TOOL),
           "//",
           "// Function names of the fault records. An NVM fault record keeps only the CRC-16 of its",
           "// function name (CRC-16/CCITT-FALSE over at most %d characters, LLR-AZOS-FLT-004);" % limit,
           "// funcName(file, crc) gives the name back from the record's file (the path that",
           "// azos_file_name gives) and CRC. Two names of one file with the same CRC are both given.",
           "",
           "/** CRC of no name (a record raised without a function name). */",
           "export const FUNC_CRC_NONE = 0x%04X;" % CRC_INIT,
           "",
           "/** {file path: {CRC: function name}} of every file of the AZOS file table. */",
           "export const FUNC_NAMES = {"]
    for path in sorted(table):
        out.append("  '%s': {" % path)
        for c in sorted(table[path]):
            out.append("    0x%04X: '%s'," % (c, " | ".join(table[path][c])))
        out.append("  },")
    out += ["};",
            "",
            "/** Every CRC of the table with its names, for a record whose file is not known. */",
            "const ANY = new Map();",
            "for (const names of Object.values(FUNC_NAMES)) {",
            "  for (const [crc, name] of Object.entries(names)) {",
            "    const k = Number(crc);",
            "    ANY.set(k, ANY.has(k) && ANY.get(k) !== name ? null : name);",
            "  }",
            "}",
            "",
            "/** Name of the function of a fault record from its file path and function CRC: the",
            " *  name in that file; for an unknown file the one name with that CRC in any file;",
            " *  undefined when not known. */",
            "export function funcName(file, crc) {",
            "  const names = FUNC_NAMES[file];",
            "  if (names) return names[crc];",
            "  return ANY.get(crc) || undefined;",
            "}",
            ""]
    return "\n".join(out)


def main(argv):
    ap = argparse.ArgumentParser(description="Generate the function names of the fault records.")
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)
    if binascii.crc_hqx(CHECK_TEXT, CRC_INIT) != CHECK_CRC:
        print("gen_func_names: error: CRC-16/CCITT-FALSE check value wrong")
        return 1
    limit = name_max()
    table, warnings = build(limit)
    for w in warnings:
        print("gen_func_names: warning: " + w)
    changed = []
    db.sync_file(JS_PATH, gen_js(table, limit), args.check, changed)
    n = sum(len(v) for t in table.values() for v in t.values())
    print("gen_func_names: %d files, %d functions" % (len(table), n))
    if args.check:
        if changed:
            print("gen_func_names: out of date: %s" % JS_PATH)
            print("gen_func_names: FAILED: run python tools/gen_func_names.py and commit the result")
            return 1
        print("gen_func_names: OK (%s in step with the sources)" % JS_PATH)
        return 0
    for c in changed:
        print("wrote %s" % c)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
