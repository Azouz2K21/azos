#!/usr/bin/env python3
"""Tests of the parameter and fault catalogue tools (tools/azos_db.py, gen_params.py,
gen_faults.py, gen_func_names.py, import_params.py, import_faults.py, and the generated-file
exemption of check_rules.py), of the AZOS app starter's helpers (tools/app/azos_app.pyw) and
its constants against the parameter database and the Start-menu install script, and of the
route geometry of the terrain tool (tools/build_terrain.py --route, no download).

Each test builds a small repository in a temporary directory, so the real databases are not
touched. Plain Python 3.6 or later, standard library only:

    python tests/tools/test_data_tools.py
"""

import ast
import contextlib
import importlib.machinery
import importlib.util
import io
import re
import os
import shutil
import subprocess
import sys
import tempfile
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.join(os.path.dirname(os.path.dirname(HERE)), "tools")
sys.path.insert(0, TOOLS)

import azos_db as db  # noqa: E402
import build_terrain  # noqa: E402
import check_rules  # noqa: E402
import gen_faults  # noqa: E402
import gen_func_names  # noqa: E402
import gen_params  # noqa: E402
import import_faults  # noqa: E402
import import_params  # noqa: E402

SRS = """# SRS

### HLR-AZOS-060 Parameters

- **Requirement:** The software shall be built with the parameter database.
- **DAL:** A

### HLR-AZOS-061 Fault catalogue

- **Requirement:** Each fault code shall be in the fault catalogue database.
- **DAL:** A
"""

PARAMS = """# test database
[file]
header    = kernel/include/azos/demo_params.h
guard     = DEMO_PARAMS_H
domain    = airborne
dal       = A
brief     = Demo parameters.
llr       = LLR-PRM-DEMO-001
trace     = HLR-AZOS-060

[group: Timing]

[DEMO_TICKS]
type      = azos_u32
value     = 10
unit      = ticks
min       = 1
max       = 16
desc      = Ticks in one frame
source    = design: frame plan
status    = reviewed

[DEMO_GAIN]
type      = azos_f32
value     = 0.5
unit      = -
min       = 0
max       = 1
desc      = Loop gain
rationale = Half of the
    stability margin
source    = analysis: loop shaping note
status    = imported

[DEMO_FRAME_US]
type      = azos_u32
value     = DEMO_TICKS * 625u
unit      = us
min       = 0
max       = 4294967295
desc      = Frame length
source    = definition
status    = imported
"""

FAULTS = """[catalogue]
header    = kernel/include/azos/demo_faults.h
guard     = DEMO_FAULTS_H
template  = defines
prefix    = DEMO_FLT_
xmacro    = DEMO_FAULTS
dal       = A
space     = demo log
code_min  = 1
code_max  = 255
reserved  = 230-239: held for another branch
llr       = LLR-DEMO-CAT-001
trace     = HLR-AZOS-061

[DEMO_FLT_A]
code      = 1
severity  = CAUTION
text      = First fault
source    = demo
detection = demo.c check()
alert     = none
hlr       = HLR-AZOS-061
status    = assumed

[DEMO_FLT_B]
code      = 2
severity  = WARNING
text      = Second fault
detail    = lane
source    = demo
detection = demo.c check()
alert     = DEMO FAIL
maint     = DEMO B
hlr       = ?
status    = imported
"""

HAND_HEADER = """/**
 * @file legacy_params.h
 * @brief Legacy parameters.
 */
#ifndef LEGACY_PARAMS_H
#define LEGACY_PARAMS_H

/* ---- Rates ------------------------------------------------------------------------------- */

/** Update rate, Hz (datasheet table 3). */
#define LEG_RATE_HZ 50.0
/** Samples kept. At most 32. */
#define LEG_SAMPLES 8
/** Period, s. */
#define LEG_PERIOD_S (1.0 / LEG_RATE_HZ)

#endif /* LEGACY_PARAMS_H */
"""


def run(main, argv):
    """(exit status, printed text) of a tool's main()."""
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        rc = main(argv)
    return rc, out.getvalue()


class TempRepo(unittest.TestCase):
    """A temporary repository root for the tools."""

    def setUp(self):
        self.old_root = db.ROOT
        self.root = tempfile.mkdtemp(prefix="azos_dd_")
        db.ROOT = self.root
        self.write("docs/do178c/SRS-HLR.md", SRS)

    def tearDown(self):
        db.ROOT = self.old_root
        shutil.rmtree(self.root, ignore_errors=True)

    def write(self, path, text):
        db.write_text(path, text)

    def read(self, path):
        return db.read_text(path)


class ParserTests(unittest.TestCase):

    def test_sections_keys_continuations_and_comments(self):
        f = db.parse_db("x.ini", PARAMS)
        self.assertEqual(f.errors, [])
        self.assertEqual(f.head.get("guard"), "DEMO_PARAMS_H")
        names = [s.name for s in f.items()]
        self.assertEqual(names, ["DEMO_TICKS", "DEMO_GAIN", "DEMO_FRAME_US"])
        gain = f.items()[1]
        self.assertEqual(gain.text("rationale"), "Half of the stability margin")
        self.assertEqual(gain.where(f, "rationale"), "x.ini:%d" % gain.key_lines["rationale"])

    def test_indented_hash_is_value_text(self):
        f = db.parse_db("x.ini", "[file]\ndoc = @code\n    #define X 1\n    @endcode\n# comment\n")
        self.assertEqual(f.errors, [])
        self.assertIn("#define X 1", f.head.get("doc"))

    def test_syntax_errors_have_line_numbers(self):
        f = db.parse_db("x.ini", "[file]\nthis is not a key\n[bad name!]\n")
        self.assertEqual(len(f.errors), 2)
        self.assertTrue(f.errors[0].startswith("x.ini:2:"))

    def test_text_edits_keep_comments(self):
        t = db.TextDb("# head\n[A]\ntype = azos_u32\nvalue = 1\n\n# about B\n[B]\nvalue = 2\n")
        t.set_key("A", "unit", "s", order=db.PARAM_KEY_ORDER)
        t.set_key("A", "value", "3")
        t.remove("B")
        self.assertEqual(t.text(), "# head\n[A]\ntype = azos_u32\nvalue     = 3\nunit      = s\n"
                                   "\n# about B\n")


class LiteralAndEvaluatorTests(unittest.TestCase):

    def test_literals_carry_the_type_suffix(self):
        self.assertEqual(db.emit_literal("16", "azos_u32"), "16u")
        self.assertEqual(db.emit_literal("0.5", "azos_f32"), "0.5f")
        self.assertEqual(db.emit_literal("-2", "azos_f64"), "(-2.0)")
        self.assertEqual(db.emit_literal("65535", "long"), "65535L")

    def test_string_values_may_concatenate_literals_and_names(self):
        self.assertTrue(db.is_string_value('"localhost:"'))
        self.assertTrue(db.is_string_value('"http://" HOST_NAME'))
        self.assertFalse(db.is_string_value("HOST_NAME"))
        self.assertFalse(db.is_string_value('"a" + 1'))

    def test_evaluator_follows_c(self):
        ev = db.Evaluator()
        ev.define("A", None, "10u")
        ev.define("SQ", ["x"], "((x) * (x))")
        self.assertEqual(ev.value("SQ(A) + 1u").v, 101)
        self.assertEqual(ev.value("(azos_u8)300").v, 44)
        self.assertEqual(ev.value("0u - 1u").v, 4294967295)
        self.assertEqual(ev.value("7 / 2").v, 3)
        self.assertAlmostEqual(ev.value("0.1f").v, 0.10000000149011612, places=17)


class GenParamsTests(TempRepo):

    def test_generates_header_with_banner_types_ranges_and_llr(self):
        self.write("params/demo.ini", PARAMS)
        rc, out = run(gen_params.main, [])
        self.assertEqual(rc, 0, out)
        h = self.read("kernel/include/azos/demo_params.h")
        self.assertTrue(h.startswith("/* GENERATED from params/demo.ini by tools/gen_params.py"))
        self.assertIn("#define DEMO_TICKS 10u", h)
        self.assertIn("#define DEMO_GAIN 0.5f", h)
        self.assertIn("#define DEMO_FRAME_US DEMO_TICKS * 625u", h)
        self.assertIn("AZOS_STATIC_ASSERT(((DEMO_TICKS) >= 1u) && ((DEMO_TICKS) <= 16u), "
                      "prm_DEMO_TICKS);", h)
        self.assertIn("@llr LLR-PRM-DEMO-001", h)
        self.assertIn("Valid range 1 .. 16 ticks.", h)
        rc, out = run(gen_params.main, ["--check"])
        self.assertEqual(rc, 0, out)

    def test_check_fails_when_a_header_is_edited_by_hand(self):
        self.write("params/demo.ini", PARAMS)
        run(gen_params.main, [])
        path = "kernel/include/azos/demo_params.h"
        self.write(path, self.read(path).replace("10u", "12u"))
        rc, out = run(gen_params.main, ["--check"])
        self.assertEqual(rc, 1)
        self.assertIn("out of date: %s" % path, out)

    def test_value_outside_its_range_is_an_error(self):
        self.write("params/demo.ini", PARAMS.replace("value     = 10\n", "value     = 20\n"))
        rc, out = run(gen_params.main, ["--check"])
        self.assertEqual(rc, 1)
        self.assertIn("DEMO_TICKS", out)
        self.assertIn("outside", out)

    def test_derived_value_is_range_checked(self):
        bad = PARAMS.replace("max       = 4294967295\ndesc      = Frame length",
                             "max       = 5000\ndesc      = Frame length")
        self.write("params/demo.ini", bad)
        rc, out = run(gen_params.main, ["--check"])
        self.assertEqual(rc, 1)
        self.assertIn("DEMO_FRAME_US", out)

    def test_duplicate_names_are_errors(self):
        self.write("params/demo.ini", PARAMS)
        self.write("params/demo2.ini", PARAMS.replace("demo_params.h", "demo2_params.h")
                   .replace("DEMO_PARAMS_H", "DEMO2_PARAMS_H"))
        rc, out = run(gen_params.main, ["--check"])
        self.assertEqual(rc, 1)
        self.assertIn("DEMO_TICKS", out)

    def test_missing_unit_and_plain_c_type_in_airborne_code_are_errors(self):
        self.write("params/demo.ini", PARAMS.replace("unit      = ticks\n", ""))
        rc, out = run(gen_params.main, ["--check"])
        self.assertEqual(rc, 1)
        self.assertIn("[DEMO_TICKS] has no unit", out)
        self.write("params/demo.ini", PARAMS.replace("type      = azos_u32\nvalue     = 10",
                                                     "type      = int\nvalue     = 10"))
        rc, out = run(gen_params.main, ["--check"])
        self.assertEqual(rc, 1)
        self.assertIn("int", out)


class GenFaultsTests(TempRepo):

    def test_generates_codes_xmacro_js_and_doc(self):
        self.write("faults/demo.ini", FAULTS)
        rc, out = run(gen_faults.main, [])
        self.assertEqual(rc, 0, out)
        h = self.read("kernel/include/azos/demo_faults.h")
        self.assertIn("#define DEMO_FLT_A 1u", h)
        self.assertIn('X(DEMO_FLT_B, 2u, AZOS_SEV_WARNING, "Second fault")', h)
        self.assertIn("@llr LLR-DEMO-CAT-001", h)
        js = self.read("groundstation/js/fault_catalogue.js")
        self.assertIn("2: { name: 'DEMO_FLT_B', sev: 'WARNING'", js)
        doc = self.read("docs/design/fault-catalogue.md")
        self.assertIn("`DEMO_FLT_B`", doc)
        rc, out = run(gen_faults.main, ["--check"])
        self.assertEqual(rc, 0, out)

    def test_duplicate_code_reserved_range_and_missing_text_are_errors(self):
        bad = FAULTS.replace("code      = 2\n", "code      = 1\n")
        self.write("faults/demo.ini", bad)
        rc, out = run(gen_faults.main, ["--check"])
        self.assertEqual(rc, 1)
        self.assertIn("already used", out)
        self.write("faults/demo.ini", FAULTS.replace("code      = 2\n", "code      = 231\n"))
        rc, out = run(gen_faults.main, ["--check"])
        self.assertIn("reserved range 230-239", out)
        self.write("faults/demo.ini", FAULTS.replace("text      = First fault\n", ""))
        rc, out = run(gen_faults.main, ["--check"])
        self.assertEqual(rc, 1)
        self.assertIn("has no text", out)

    def test_code_type_is_generated_and_must_hold_every_code(self):
        enum = FAULTS.replace("template  = defines\n", "template  = enum\nenum_type = demo_fault_t\n"
                              "none      = DEMO_FLT_NONE\n")
        self.write("faults/demo.ini", enum.replace("code_max  = 255\n", "code_max  = 65535\n"
                                                   "width     = 16\ncode_type = azos_u16\n"))
        rc, out = run(gen_faults.main, [])
        self.assertEqual(rc, 0, out)
        h = self.read("kernel/include/azos/demo_faults.h")
        self.assertIn('#include "azos/azos_types.h"', h)
        self.assertIn("typedef azos_u16 demo_fault_code_t;", h)
        self.write("faults/demo.ini", enum.replace("code_max  = 255\n", "code_max  = 65535\n"
                                                   "code_type = azos_u8\n"))
        rc, out = run(gen_faults.main, ["--check"])
        self.assertEqual(rc, 1)
        self.assertIn("code_max does not fit code_type azos_u8", out)

    def test_code_used_in_the_sources_must_be_in_the_catalogue(self):
        self.write("faults/demo.ini", FAULTS)
        self.write("kernel/src/demo.c", "void f(void) { report(DEMO_FLT_C); }\n")
        rc, out = run(gen_faults.main, ["--check"])
        self.assertEqual(rc, 1)
        self.assertIn("kernel/src/demo.c:1: DEMO_FLT_C is not in the fault catalogue", out)

    def test_unknown_hlr_is_an_error(self):
        self.write("faults/demo.ini", FAULTS.replace("hlr       = HLR-AZOS-061",
                                                     "hlr       = HLR-AZOS-999"))
        rc, out = run(gen_faults.main, ["--check"])
        self.assertEqual(rc, 1)
        self.assertIn("HLR-AZOS-999", out)


class ImportTests(TempRepo):

    def test_import_generate_round_trip_and_rerun(self):
        self.write("sim/legacy_params.h", HAND_HEADER)
        rc, out = run(import_params.main, ["sim/legacy_params.h"])
        self.assertEqual(rc, 0, out)
        f = db.parse_db("params/sim_legacy.ini")
        self.assertEqual(f.errors, [])
        by = {s.name: s for s in f.items()}
        self.assertEqual(by["LEG_RATE_HZ"].get("unit"), "Hz")
        self.assertEqual(by["LEG_RATE_HZ"].get("type"), "double")
        self.assertTrue(by["LEG_RATE_HZ"].get("source").startswith("datasheet"))
        self.assertEqual(by["LEG_SAMPLES"].get("max"), "32")
        self.assertEqual(by["LEG_SAMPLES"].get("status"), "assumed")
        self.assertEqual(by["LEG_PERIOD_S"].get("value"), "(1.0 / LEG_RATE_HZ)")
        # a second import of the unchanged header changes nothing
        before = self.read("params/sim_legacy.ini")
        rc, out = run(import_params.main, ["sim/legacy_params.h"])
        self.assertEqual(self.read("params/sim_legacy.ini"), before)
        self.assertIn("0 new, 0 changed, 0 removed", out)
        # a changed header is merged; a hand edit of the database is kept
        self.write("params/sim_legacy.ini", before.replace("[LEG_SAMPLES]",
                                                           "# reviewed by hand\n[LEG_SAMPLES]"))
        self.write("sim/legacy_params.h", HAND_HEADER.replace("50.0", "100.0"))
        rc, out = run(import_params.main, ["sim/legacy_params.h"])
        after = self.read("params/sim_legacy.ini")
        self.assertIn("# reviewed by hand", after)
        self.assertIn("value     = 100.0", after)
        # generate: the header keeps its name and macros, and is no longer imported
        rc, out = run(gen_params.main, [])
        self.assertEqual(rc, 0, out)
        h = self.read("sim/legacy_params.h")
        self.assertTrue(db.is_generated(h))
        self.assertIn("#define LEG_RATE_HZ 100.0", h)
        self.assertIn("#define LEG_PERIOD_S (1.0 / LEG_RATE_HZ)", h)
        rc, out = run(import_params.main, ["sim/legacy_params.h"])
        self.assertIn("0 hand-written header(s) imported", out)

    def test_fault_import_reads_an_x_macro(self):
        self.write("kernel/include/azos/azos_faults.h", """/** @file azos_faults.h */
#define AZOS_KERNEL_FAULTS(X)                                  \\
    X(AZOS_FLT_ONE, 0x0001u, AZOS_SEV_CAUTION,                 \\
      "First. Detail: ticks.")                                 \\
    X(AZOS_FLT_TWO, 0x0002u, AZOS_SEV_FATAL, "Second.")

enum { AZOS_KERNEL_FAULTS(AZOS_FAULT_ENUM) AZOS_FLT_END_ };
""")
        rows = import_faults.read_kernel(self.read("kernel/include/azos/azos_faults.h"))
        self.assertEqual([r[:4] for r in rows],
                         [("AZOS_FLT_ONE", "0x0001", "CAUTION", "First. Detail: ticks."),
                          ("AZOS_FLT_TWO", "0x0002", "FATAL", "Second.")])


class GenFuncNamesTests(TempRepo):

    FILES_H = """#define AZOS_FILE_TABLE(X)
    X(AZOS_FILE_UNKNOWN, 0x0000u, "?")
    X(AZOS_FILE_DEMO, 0x0040u, "apps/fcs/src/demo.c")
    X(AZOS_FILE_GONE, 0x0041u, "apps/fcs/src/gone.c")
"""
    ADDED = """
void added(void)
{
}
"""
    DEMO_C = """/* a comment with fake(int x) { */
static const int k_tab[] =
{
    1, 2
};

/** Doc. */
static azos_u16 helper(const azos_char *name,
                       azos_size n)
{
    if (n) {
        return 0u;
    }
    return 1u;
}

void fcs_proc_cbit(fcs_p2_t *p2)
{
    (void)helper("x", 0u);
}
"""

    def setUp(self):
        TempRepo.setUp(self)
        self.write(gen_func_names.FILES_H, self.FILES_H)
        self.write(gen_func_names.PARAMS_H, "#define AZOS_FAULT_NAME_MAX 64u")
        self.write("apps/fcs/src/demo.c", self.DEMO_C)

    def test_crc_is_the_kernel_name_crc(self):
        # CRC-16/CCITT-FALSE check value, and the CRC the simulator shows for fcs_proc_cbit
        self.assertEqual(gen_func_names.name_crc("123456789", 64), 0x29B1)
        self.assertEqual(gen_func_names.name_crc("fcs_proc_cbit", 64), 0xE1E0)
        self.assertEqual(gen_func_names.name_crc("", 64), gen_func_names.CRC_INIT)
        self.assertEqual(gen_func_names.name_crc("a" * 70, 64), gen_func_names.name_crc("a" * 64, 64))

    def test_functions_of_a_file(self):
        self.assertEqual(gen_func_names.functions("apps/fcs/src/demo.c"), ["helper", "fcs_proc_cbit"])

    def test_generates_table_and_check(self):
        rc, out = run(gen_func_names.main, [])
        self.assertEqual(rc, 0, out)
        self.assertIn("gone.c (file 0x0041) not found", out)
        js = self.read(gen_func_names.JS_PATH)
        self.assertTrue(db.is_generated(js))
        self.assertIn("  'apps/fcs/src/demo.c': {", js)
        self.assertIn("    0xE1E0: 'fcs_proc_cbit',", js)
        self.assertNotIn("k_tab", js)
        self.assertNotIn("fake", js)
        rc, out = run(gen_func_names.main, ["--check"])
        self.assertEqual(rc, 0, out)
        # a new function: the table is out of date
        self.write("apps/fcs/src/demo.c", self.DEMO_C + self.ADDED)
        rc, out = run(gen_func_names.main, ["--check"])
        self.assertEqual(rc, 1, out)
        self.assertIn("out of date", out)


class RulesTests(unittest.TestCase):

    def test_generated_banner_is_recognised(self):
        self.assertTrue(check_rules.GENERATED.search(db.banner("params/x.ini", db.GEN_PARAMS)))
        self.assertTrue(check_rules.GENERATED.search(db.banner("faults/", db.GEN_FAULTS)))
        self.assertIsNone(check_rules.TABLE_HOME.search("apps/fcs/include/fcs_nav_params.h"))
        self.assertTrue(check_rules.TABLE_HOME.search("kernel/src/azos_tables.c"))


def load_starter():
    """tools/app/azos_app.pyw as a module (a .pyw file needs its loader named)."""
    path = os.path.join(TOOLS, "app", "azos_app.pyw")
    loader = importlib.machinery.SourceFileLoader("azos_app", path)
    spec = importlib.util.spec_from_loader("azos_app", loader)
    mod = importlib.util.module_from_spec(spec)
    loader.exec_module(mod)
    return mod


def ini_value(name):
    """The value of parameter `name` in params/*.ini, as a Python value."""
    params = os.path.join(os.path.dirname(TOOLS), "params")
    for fn in sorted(os.listdir(params)):
        if not fn.endswith(".ini"):
            continue
        with open(os.path.join(params, fn), encoding="utf-8") as f:
            text = f.read()
        m = re.search(r"^\[" + re.escape(name) + r"\]\s*$(.*?)^\[", text + "\n[", re.M | re.S)
        if m:
            v = re.search(r"^value\s*=\s*(.+?)\s*$", m.group(1), re.M)
            return ast.literal_eval(v.group(1))
    raise KeyError(name)


class AppStarterTests(unittest.TestCase):
    """The Start-menu starter: helpers, and the names it shares with the simulator."""

    @classmethod
    def setUpClass(cls):
        cls.app = load_starter()

    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="azos_app_")
        self.addCleanup(shutil.rmtree, self.dir, True)

    def test_parse_ports(self):
        self.assertEqual(self.app.parse_ports("8080-8099"), (8080, 8099))
        self.assertEqual(self.app.parse_ports("8143"), (8143, 8143))
        for bad in ("8099-8080", "0-10", "8080-70000", "x"):
            with self.assertRaises(ValueError):
                self.app.parse_ports(bad)

    def test_instance_file_next_to_nvm_folder(self):
        nvm = os.path.join(self.dir, "build", "nvm")
        want = os.path.join(self.dir, "build", "sitl_instance.json")
        self.assertEqual(self.app.instance_path(nvm), want)
        self.assertEqual(self.app.instance_path(nvm + os.sep), want)

    def test_read_instance(self):
        path = os.path.join(self.dir, "sitl_instance.json")
        self.assertIsNone(self.app.read_instance(path))  # no file
        cases = [
            ('{"app":"azos_sitl","pid":42,"port":8081,"by_app":true,"url":"http://localhost:8081/"}', 8081),
            ('{"app":"other","pid":42,"port":8081}', None),
            ('{"app":"azos_sitl","pid":"42","port":8081}', None),
            ('{"app":"azos_sitl","pid":42}', None),
            ('[1, 2]', None),
            ('{"app":"azos_sitl",', None),
        ]
        for text, port in cases:
            with open(path, "w", encoding="utf-8") as f:
                f.write(text)
            inst = self.app.read_instance(path)
            self.assertEqual(inst["port"] if inst else None, port, text)

    def test_prune_logs_keeps_newest(self):
        names = ["azos_sitl-20261201-%06d.log" % (100000 + i) for i in range(12)]
        for n in names + ["build.log"]:
            open(os.path.join(self.dir, n), "w").close()
        gone = self.app.prune_logs(self.dir, 10)
        self.assertEqual(gone, names[:2])
        self.assertEqual(sorted(os.listdir(self.dir)), sorted(names[2:] + ["build.log"]))
        self.assertEqual(self.app.log_name(self.app.datetime.datetime(2026, 12, 1, 9, 5, 7)),
                         "azos_sitl-20261201-090507.log")

    def test_starter_lock_per_nvm_folder(self):
        nvm = os.path.join(self.dir, "build", "nvm")
        self.assertEqual(self.app.lock_key(nvm), self.app.lock_key(nvm + os.sep))
        self.assertNotEqual(self.app.lock_key(nvm), self.app.lock_key(os.path.join(self.dir, "other", "nvm")))
        self.assertTrue(self.app.lock_key(nvm).startswith("Azouz2K21.AZOS.starter."))
        # another starter holds the lock for 1.5 s: this one waits for it (two clicks, one simulator)
        child = ("import importlib.machinery, importlib.util, sys, time\n"
                 "ld = importlib.machinery.SourceFileLoader('azos_app', sys.argv[1])\n"
                 "m = importlib.util.module_from_spec(importlib.util.spec_from_loader('azos_app', ld))\n"
                 "ld.exec_module(m)\n"
                 "lock = m.hold_starter_lock(sys.argv[2])\n"
                 "print('held', flush=True)\n"
                 "time.sleep(1.5)\n")
        p = subprocess.Popen([sys.executable, "-c", child, os.path.join(TOOLS, "app", "azos_app.pyw"), nvm],
                             stdout=subprocess.PIPE, universal_newlines=True)
        try:
            self.assertEqual(p.stdout.readline().strip(), "held")
            t0 = time.monotonic()
            lock = self.app.hold_starter_lock(nvm, timeout=20.0)
            self.assertGreater(time.monotonic() - t0, 0.8)
            self.assertTrue(lock)
            if isinstance(lock, int):  # a Windows mutex handle
                import ctypes
                k32 = ctypes.windll.kernel32
                k32.ReleaseMutex(ctypes.c_void_p(lock))
                k32.CloseHandle(ctypes.c_void_p(lock))
            else:
                lock.close()
        finally:
            p.wait(20)
            p.stdout.close()

    def test_build_log_says_which_build(self):
        exe = os.path.join(self.dir, "azos_sitl.exe")
        open(exe, "w").close()
        log = os.path.join(self.dir, "build.log")
        real = self.app.find_make
        try:
            self.app.find_make = lambda path=None: None  # no make on the PATH
            ok, note = self.app.build(self.dir, exe)
            self.assertFalse(ok)
            with open(log, encoding="utf-8") as f:
                text = f.read()
            self.assertIn("make not found on the PATH: using the existing build " + exe + " (built ", text)
            # a make that fails (here Python asked to run a file "sitl" that is not there)
            self.app.find_make = lambda path=None: sys.executable
            ok, note = self.app.build(self.dir, exe)
            self.assertFalse(ok)
            with open(log, encoding="utf-8") as f:
                lines = f.read().splitlines()
            self.assertTrue(lines[0].startswith("starter: make sitl with " + sys.executable))
            self.assertGreater(len(lines), 2)  # its own output between the two lines
            self.assertTrue(lines[-1].startswith("starter: make sitl with " + sys.executable + " failed ("), lines[-1])
            self.assertIn("using the existing build " + exe, lines[-1])
        finally:
            self.app.find_make = real
        # the PATH the starter gets from Explorer is searched; a folder without make gives None
        self.assertIsNone(self.app.find_make(self.dir))

    def test_sim_command(self):
        self.assertEqual(self.app.sim_command("azos_sitl.exe", "nvm", "launcher", ["--port", "8144"]),
                         ["azos_sitl.exe", "--app", "--ui", "launcher", "--nvm", "nvm", "--port", "8144"])

    def test_find_browser(self):
        own = os.path.join(self.dir, "browser.exe")
        open(own, "w").close()
        self.assertEqual(self.app.find_browser({"AZOS_BROWSER": own}), own)
        self.assertIsNone(self.app.find_browser({"AZOS_BROWSER": own + ".missing"}))
        edge = os.path.join(self.dir, "Microsoft", "Edge", "Application")
        os.makedirs(edge)
        open(os.path.join(edge, "msedge.exe"), "w").close()
        self.assertEqual(self.app.find_browser({"ProgramFiles": self.dir}), os.path.join(edge, "msedge.exe"))

    def test_names_shared_with_the_simulator(self):
        self.assertEqual(self.app.APP_AUMID, ini_value("APP_AUMID"))
        self.assertEqual(self.app.INSTANCE_FILE, ini_value("APP_INSTANCE_FILE"))
        self.assertEqual(self.app.APP_URL, ini_value("SRV_APP_URL"))
        self.assertEqual(self.app.PROFILE_DIR.replace("/", "\\"), ini_value("APP_PROFILE_DIR"))
        first = ini_value("SRV_DEFAULT_PORT")
        self.assertEqual(self.app.PORTS_DEFAULT, (first, first + ini_value("SRV_PORT_SEARCH") - 1))
        # the simulator it starts keeps off 8080 (APP_PORT_FIRST up), where it looks for one
        app_first = ini_value("APP_PORT_FIRST")
        self.assertEqual(self.app.APP_PORTS, (app_first, app_first + ini_value("APP_PORT_COUNT") - 1))
        self.assertTrue(self.app.PORTS_DEFAULT[0] <= self.app.APP_PORTS[0] <= self.app.APP_PORTS[1] <= self.app.PORTS_DEFAULT[1])
        self.assertNotEqual(app_first, first)

    def test_install_script_gives_the_shortcut_the_same_aumid(self):
        with open(os.path.join(TOOLS, "app", "install.ps1"), encoding="utf-8") as f:
            text = f.read()
        m = re.search(r"^\$Aumid\s*=\s*'([^']+)'", text, re.M)
        self.assertIsNotNone(m)
        self.assertEqual(m.group(1), ini_value("APP_AUMID"))
        self.assertIn("azos_app.pyw", text)
        self.assertIn("azos.ico", text)
        self.assertTrue(os.path.isfile(os.path.join(TOOLS, "app", "azos.ico")))


class RouteTerrainTests(unittest.TestCase):
    """tools/build_terrain.py --route: the points, the track and the patches along it."""

    def test_route_points(self):
        self.assertEqual(build_terrain.parse_route("KLAX/KSFO"), ["KLAX", "KSFO"])
        self.assertEqual(build_terrain.parse_route("KPDX/45.55,-122.1;-33.9,151.2 KTTD/"),
                         ["KPDX", (45.55, -122.1), (-33.9, 151.2), "KTTD"])

    def test_local_and_geo_are_inverse(self):
        lat0, lon0 = 33.9425, -118.408
        R = build_terrain.gaussian_radius(lat0)
        for n, e in ((0.0, 0.0), (12345.0, -6789.0), (-480000.0, 210000.0)):
            la, lo = build_terrain.to_geo(n, e, lat0, lon0, R)
            n2, e2 = build_terrain.to_local(la, lo, lat0, lon0, R)
            self.assertAlmostEqual(n2, n, delta=0.01)
            self.assertAlmostEqual(e2, e, delta=0.01)

    def test_great_circle_ends_and_steps(self):
        R = build_terrain.gaussian_radius(34.0)
        pts = build_terrain.great_circle((33.9425, -118.408), (37.619, -122.375), 500.0, R)
        self.assertAlmostEqual(pts[0][0], 33.9425, places=9)
        self.assertAlmostEqual(pts[-1][1], -122.375, places=9)
        loc = [build_terrain.to_local(la, lo, 33.9425, -118.408, R) for la, lo in pts]
        steps = [((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2) ** 0.5 for a, b in zip(loc[:-1], loc[1:])]
        self.assertLessEqual(max(steps), 500.0 + 1.0)
        self.assertGreater(sum(steps), 540000.0)  # KLAX to KSFO, about 543 km

    def test_cells_cover_the_corridor_only(self):
        # 100 km due east, 5 km either side, 20 km cells centred on the origin: one row of cells
        track = [(0.0, 1000.0 * k) for k in range(101)]
        self.assertEqual(build_terrain.route_cells(track, 5000.0, 20000.0), [(0, j) for j in range(6)])
        # the origin's grid (20 km either side) leaves out the cell it holds
        self.assertEqual(build_terrain.route_cells(track, 5000.0, 20000.0, (-20000.0, -20000.0, 20000.0, 20000.0)),
                         [(0, j) for j in range(1, 6)])
        # a track along a cell edge takes both sides
        edge = [(10000.0, 1000.0 * k) for k in range(5)]
        self.assertEqual(build_terrain.route_cells(edge, 2000.0, 20000.0), [(0, 0), (1, 0)])

    def test_progress_lines_for_the_simulator(self):
        # --progress --log: the lines the simulator's BUILD TERRAIN job reads (sim/terrain_job.c)
        d = tempfile.mkdtemp()
        log = os.path.join(d, "build_terrain.log")
        old = (build_terrain.PROGRESS, build_terrain.LOG)
        try:
            build_terrain.PROGRESS, build_terrain.LOG = True, log
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                build_terrain.progress(3, 63, "patch 4 of 63, 31 tiles downloaded")
                build_terrain.report("DONE 63 patches made, 0 already there, 543 km, 512 tiles downloaded")
            want = ("PROGRESS 3 63 patch 4 of 63, 31 tiles downloaded\n"
                    "DONE 63 patches made, 0 already there, 543 km, 512 tiles downloaded\n")
            self.assertEqual(out.getvalue(), want)
            with open(log, encoding="utf-8") as f:
                self.assertEqual(f.read(), want)
            # without --progress a step says nothing (the tool talks to a person)
            build_terrain.PROGRESS, build_terrain.LOG = False, None
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                build_terrain.progress(4, 63, "patch 5 of 63")
            self.assertEqual(out.getvalue(), "")
        finally:
            build_terrain.PROGRESS, build_terrain.LOG = old
            shutil.rmtree(d)

    def test_a_route_that_cannot_be_built_says_failed(self):
        # an airport that does not exist: the last line is FAILED with the reason, exit status 1
        # (the airport is looked up before anything is fetched: no network in this test)
        d = tempfile.mkdtemp()
        log = os.path.join(d, "x.log")
        try:
            r = subprocess.run([sys.executable, os.path.join(TOOLS, "build_terrain.py"), "--route=ZZZZ/QQQQ", "--out", d,
                                "--progress", "--log", log], stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                               universal_newlines=True)
            self.assertEqual(r.returncode, 1)
            with open(log, encoding="utf-8") as f:
                lines = f.read().splitlines()
            self.assertTrue(lines and lines[-1].startswith("FAILED "), lines)
        finally:
            shutil.rmtree(d)


if __name__ == "__main__":
    unittest.main(verbosity=1)
