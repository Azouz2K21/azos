#!/usr/bin/env python3
"""Tests of the parameter and fault catalogue tools (tools/azos_db.py, gen_params.py,
gen_faults.py, gen_func_names.py, import_params.py, import_faults.py, and the generated-file
exemption of check_rules.py), of the alert advice tool (gen_advice.py), of the AZOS app starter's
helpers (tools/app/azos_app.pyw) and
its constants against the parameter database and the Start-menu install script, and of the
route geometry of the terrain tool (tools/build_terrain.py --route, no download) and of the
markers of the document counts (tools/refresh_counts.py).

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
import gen_advice  # noqa: E402
import gen_faults  # noqa: E402
import gen_func_names  # noqa: E402
import gen_params  # noqa: E402
import gen_robustness  # noqa: E402
import import_faults  # noqa: E402
import import_params  # noqa: E402
import refresh_counts  # noqa: E402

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


ADVICE_CAS = """static const fcs_cas_def_t k_cas[CAS_COUNT] = {
    { "ENG 1 FAIL", CAS_WARNING },        { "HYD 1 PRESS", CAS_CAUTION },
    { "AUTO T/O", CAS_ADVISORY }
};
"""

ADVICE_SIM = """static void signals(sigctx_t *s)
{
    S("sim.hyd1", "bar", h->hyd[0]);
    snprintf(nm, sizeof(nm), "sim.eng%d_n1", k + 1);
    S(RN("p_static"), "Pa", R->air_out.p_static);
}
"""

ADVICE_FAULTS = """[catalogue]
header    = apps/fcs/include/fcs_faults.h
guard     = FCS_FAULTS_H
template  = defines
prefix    = FLT_
xmacro    = FCS_FAULTS

[FLT_HYD_LOW]
code      = 55
severity  = CAUTION
text      = Hyd press low
source    = flight software
maint     = HYD PRESS LOW
status    = assumed

[FLT_MCE_COIL_OPEN]
code      = 103
severity  = CAUTION
text      = Coil open
source    = flight software
maint     = MCE COIL OPEN
status    = assumed

[FLT_MCE_HALT]
code      = 109
severity  = CAUTION
text      = MCE halted
source    = flight software
maint     = MCE HALT
status    = assumed
"""

ADVICE_PARAMS = """[file]
header    = apps/fcs/include/fcs_health_params.h
guard     = FCS_HEALTH_PARAMS_H
domain    = airborne
dal       = A
brief     = Health parameters.
llr       = LLR-DEMO-PRM-002
trace     = HLR-AZOS-060

[HLT_HYD_LOW_BAR]
type      = azos_f32
value     = 100.0
unit      = bar
min       = 50.0
max       = 150.0
desc      = Hydraulic pressure below which a system is low
source    = design
status    = assumed
"""

ADVICE = """# test advice
[file]
table     = sim/advice_table.c
doc       = docs/design/alert-advice.md
cas       = apps/fcs/src/fcs_lane.c
signals   = sim/sitl_main.c
brief     = Advice of the crew alerts.

[SRC_BOOK]
short     = The handbook
title     = A handbook of emergencies
ref       = a library
used      = The procedures

[group: Warnings]

[ENG_1_FAIL]
message   = ENG 1 FAIL
why       = Engine 1 gives no power.
do        = Keep flying on engine 2.
    Land as soon as practicable.
source    = SRC_BOOK: chapter 11
cause     = eng 1 flameout: Engine 1 flamed out
    fuel 1 *
values    = N1 1 | sim.eng1_n1 | %

[HYD_1_PRESS]
message   = HYD 1 PRESS
why       = Hydraulic system 1 is low.
do        = Fly smoothly.
source    = SRC_BOOK: chapter 11, hydraulics
fault     = FLT_HYD_LOW:0 FLT_MCE_*:16-18
values    = HYD 1 | sim.hyd1 | bar | min HLT_HYD_LOW_BAR

[AUTO_T_O]
message   = AUTO T/O
why       = The take-off is automatic.
do        = Watch it.
source    = SRC_BOOK: chapter 2
"""


class GenAdviceTests(TempRepo):

    def setUp(self):
        TempRepo.setUp(self)
        self.write("apps/fcs/src/fcs_lane.c", ADVICE_CAS)
        self.write("sim/sitl_main.c", ADVICE_SIM)
        self.write("faults/fcs.ini", ADVICE_FAULTS)
        self.write("params/fcs_health.ini", ADVICE_PARAMS)

    def gen(self, text, argv=()):
        self.write("advice/cas.ini", text)
        return run(gen_advice.main, list(argv))

    def test_generates_the_table_in_cas_order_and_the_document(self):
        # the entries in another order than the CAS table: the table follows the CAS table
        head, body = ADVICE.split("[group: Warnings]")
        parts = body.split("\n[")
        text = head + "[group: Warnings]" + parts[0] + "\n[" + "\n[".join(reversed(parts[1:]))
        rc, out = self.gen(text)
        self.assertEqual(rc, 0, out)
        c = self.read("sim/advice_table.c")
        self.assertIn("GENERATED from advice/ by tools/gen_advice.py - do not edit", c)
        self.assertIn('#include "fcs_health_params.h"', c)
        self.assertLess(c.index('{ "ENG 1 FAIL", /* 0, warning */'), c.index('{ "HYD 1 PRESS", /* 1, caution */'))
        self.assertLess(c.index('{ "HYD 1 PRESS", /* 1, caution */'), c.index('{ "AUTO T/O", /* 2, advisory */'))
        self.assertIn('{ "eng 1 flameout", "Engine 1 flamed out" },', c)
        self.assertIn('{ "fuel 1 *", "" },', c)
        self.assertIn('{ "Keep flying on engine 2.", "Land as soon as practicable." }, 2u,', c)
        self.assertIn('"The handbook: chapter 11, hydraulics",', c)
        # a fault with one detail, and a name pattern expanded over a range of details
        self.assertIn("{ (uint16_t)FLT_HYD_LOW, 0, 0 },", c)
        self.assertIn("{ (uint16_t)FLT_MCE_COIL_OPEN, 16, 18 },", c)
        self.assertIn("{ (uint16_t)FLT_MCE_HALT, 16, 18 },", c)
        # a limit is the parameter, never a number
        self.assertIn('{ "HYD 1", "sim.hyd1", "bar", ADVICE_LIMIT_MIN, (double)(HLT_HYD_LOW_BAR) },', c)
        self.assertIn('{ "N1 1", "sim.eng1_n1", "%", ADVICE_LIMIT_NONE, 0.0 },', c)
        self.assertIn("#define ADVICE_ENTRIES 3u", self.read("sim/advice_table.h"))
        doc = self.read("docs/design/alert-advice.md")
        self.assertIn("| `SRC_BOOK` | The handbook |", doc)
        self.assertIn("| `HYD 1 PRESS` | caution | Hydraulic system 1 is low. | 1. Fly smoothly. |", doc)
        rc, out = run(gen_advice.main, ["--check"])
        self.assertEqual(rc, 0, out)
        self.assertTrue(check_rules.GENERATED.search(c[:600]))

    def test_check_fails_when_the_table_is_out_of_date(self):
        rc, out = self.gen(ADVICE)
        self.assertEqual(rc, 0, out)
        rc, out = self.gen(ADVICE.replace("Fly smoothly.", "Fly gently."), ["--check"])
        self.assertEqual(rc, 1)
        self.assertIn("out of date: sim/advice_table.c", out)

    def test_a_message_without_an_entry_says_what_to_add_and_where(self):
        self.write("apps/fcs/src/fcs_lane.c", ADVICE_CAS.replace('{ "AUTO T/O", CAS_ADVISORY }',
                   '{ "AUTO T/O", CAS_ADVISORY },\n    { "TAIL ROTOR", CAS_WARNING }'))
        rc, out = self.gen(ADVICE, ["--check"])
        self.assertEqual(rc, 1)
        self.assertIn('the crew alert "TAIL ROTOR" (CAS_WARNING) has no advice entry', out)
        self.assertIn("Add to advice/cas.ini", out)
        self.assertIn("        [TAIL_ROTOR]\n        message   = TAIL ROTOR\n        why       = ", out)
        self.assertIn("python tools/gen_advice.py", out)

    def test_an_entry_without_a_message_is_an_error(self):
        rc, out = self.gen(ADVICE.replace("message   = HYD 1 PRESS", "message   = HYD 1 PRES"), ["--check"])
        self.assertEqual(rc, 1)
        self.assertIn('is for the message "HYD 1 PRES", which is not in the CAS table', out)
        self.assertIn('the crew alert "HYD 1 PRESS" (CAS_CAUTION) has no advice entry', out)
        self.assertIn("is named [HYD_1_PRES], not [HYD_1_PRESS]", out)
        # the same message twice
        twice = ADVICE + ("\n[AUTO_T_O_AGAIN]\nmessage   = AUTO T/O\nwhy       = Twice.\ndo        = Nothing.\n"
                          "source    = SRC_BOOK: 1\n")
        rc, out = self.gen(twice, ["--check"])
        self.assertEqual(rc, 1)
        self.assertIn('the message "AUTO T/O" already has the entry at advice/cas.ini:', out)

    def test_wording_rules(self):
        rc, out = self.gen(ADVICE.replace("why       = Hydraulic system 1 is low.",
                                          "why       = " + "Low " * 40), ["--check"])
        self.assertEqual(rc, 1)
        self.assertIn("at most 110", out)
        self.assertIn("one sentence ending with a full stop", out)
        four = ADVICE.replace("do        = Fly smoothly.", "do        = One.\n    Two.\n    Three.\n    Four.")
        rc, out = self.gen(four, ["--check"])
        self.assertIn("has 4 steps, at most 3", out)
        rc, out = self.gen(ADVICE.replace("do        = Fly smoothly.", "do        = fly smoothly"), ["--check"])
        self.assertIn("starts with a capital and ends with a full stop", out)
        rc, out = self.gen(ADVICE.replace("do        = Fly smoothly.\n", ""), ["--check"])
        self.assertIn("[HYD_1_PRESS] has no do", out)

    def test_names_must_exist(self):
        for old, new, msg in (
                ("source    = SRC_BOOK: chapter 2", "source    = SRC_FILM: scene 2", "source SRC_FILM of [AUTO_T_O] is not a"),
                ("source    = SRC_BOOK: chapter 2", "source    = see the book", "each line is 'SRC_ID: where in it'"),
                ("FLT_HYD_LOW:0", "FLT_HYD_HIGH:0", "fault FLT_HYD_HIGH of [HYD_1_PRESS] is not in faults/fcs.ini"),
                ("FLT_HYD_LOW:0", "FLT_HYD_LOW:9-3", "details of 'FLT_HYD_LOW:9-3' are first-last"),
                ("sim.hyd1 | bar", "sim.hyd9 | bar", "sim.hyd9 is not a signal of the simulator's schema"),
                ("min HLT_HYD_LOW_BAR", "min HLT_NOT_THERE", "HLT_NOT_THERE is not a parameter of params/*.ini"),
                ("min HLT_HYD_LOW_BAR", "100", "a limit is 'min PARAMETER' or 'max PARAMETER'"),
                ("cause     = eng 1 flameout: Engine 1 flamed out", "cause     = engine one: Engine 1 flamed out",
                 '"engine" is not the first word of an injected failure'),
                ("    fuel 1 *", "    fuel 1 *: It stopped.", "no full stop"),
                ("why       = The take-off is automatic.", "why       = The take-off is automatic.\nurgency   = high",
                 "unknown key 'urgency' in [AUTO_T_O]")):
            self.assertIn(old, ADVICE)
            rc, out = self.gen(ADVICE.replace(old, new), ["--check"])
            self.assertEqual(rc, 1, new)
            self.assertIn(msg, out)
        # a signal whose name is built with a format, and one of a per-lane group
        ok = ADVICE.replace("N1 1 | sim.eng1_n1 | %", "N1 2 | sim.eng2_n1 | %\n    PS | rawB.p_static | Pa")
        rc, out = self.gen(ok)
        self.assertEqual(rc, 0, out)
        # a source nobody uses
        rc, out = self.gen(ADVICE + "\n[SRC_SPARE]\nshort = Spare\ntitle = Spare\nref = x\nused = nothing\n", ["--check"])
        self.assertEqual(rc, 1)
        self.assertIn("source [SRC_SPARE] is used by no entry", out)

    def test_follows_names_another_message(self):
        """An alert that is the consequence of another names it; the table gets its number."""
        for line in ("message   = HYD 1 PRESS\n", "message   = AUTO T/O\n"):
            self.assertIn(line, ADVICE)
        ok = ADVICE.replace("message   = HYD 1 PRESS\n", "message   = HYD 1 PRESS\nfollows   = ENG 1 FAIL\n")
        rc, out = self.gen(ok)
        self.assertEqual(rc, 0, out)
        c = self.read("sim/advice_table.c")
        self.assertIn("static const uint8_t k_follows_1[] = { /* HYD 1 PRESS */\n    0u, /* ENG 1 FAIL */\n};", c)
        self.assertIn("k_follows_1, 1u },", c)
        self.assertIn("NULL, 0u },", c)  # the others follow nothing
        self.assertIn("| `HYD 1 PRESS` (follows `ENG 1 FAIL`) | caution |", self.read("docs/design/alert-advice.md"))
        for new, msg in (("follows   = ENG 9 FAIL", '"ENG 9 FAIL" is not another message of the CAS table'),
                         ("follows   = HYD 1 PRESS", '"HYD 1 PRESS" is not another message of the CAS table')):
            rc, out = self.gen(ok.replace("follows   = ENG 1 FAIL", new), ["--check"])
            self.assertEqual(rc, 1, new)
            self.assertIn(msg, out)
        # no chains: a card that waits for one that waits
        chain = ok.replace("message   = AUTO T/O\n", "message   = AUTO T/O\nfollows   = HYD 1 PRESS\n")
        rc, out = self.gen(chain, ["--check"])
        self.assertEqual(rc, 1)
        self.assertIn('"HYD 1 PRESS" follows an alert itself', out)

    def test_section_name_of_a_message(self):
        self.assertEqual(gen_advice.slug("ENG 1 FAIL"), "ENG_1_FAIL")
        self.assertEqual(gen_advice.slug("AUTO T/O"), "AUTO_T_O")

    def test_the_real_database(self):
        """The repository's own database passes its check (generated files in step)."""
        db.ROOT = self.old_root
        rc, out = run(gen_advice.main, ["--check"])
        self.assertEqual(rc, 0, out)
        self.assertIn("OK (every crew alert has its advice", out)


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


class GenRobustnessTests(TempRepo):
    """The robustness table: generated from robustness/*.ini and checked against the code."""

    DEMO_C = """#include "demo_params.h"
void check(void)
{
    /* DEMO_GAIN is named only in this comment */
    if (n > DEMO_TICKS) { report(DEMO_FLT_A); }
    report(DEMO_FLT_B);
}
"""
    TEST_C = """static void t_demo(void)
{
    expect(DEMO_FLT_A);
}

static void t_other(void)
{
}
"""
    ITEMS = """[group: Demo]

[DEMO_MONITOR]
kind      = monitor
faults    = DEMO_FLT_*
inputs    = HAL_BTN_X
source    = The demo check (demo.c check())
debounce  = more than {DEMO_TICKS} in a row
hysteresis = none
latch     = none
stale     = none
chatter   = none
powerup   = clear
failure   = fail passive
tests     = t_other
status    = ok
"""

    def setUp(self):
        TempRepo.setUp(self)
        self.write("params/demo.ini", PARAMS)
        self.write("faults/demo.ini", FAULTS)
        self.write("apps/demo/demo.c", self.DEMO_C)
        self.write("tests/unit/test_demo.c", self.TEST_C)
        self.write(gen_robustness.HAL_H, "enum { HAL_BTN_X = 1 };\n")
        self.write(gen_robustness.DOC, "# Robustness\n\n<!-- BEGIN GENERATED: robustness-table (x) -->\n"
                   "<!-- END GENERATED: robustness-table -->\n")

    def gen(self, text, argv=()):
        self.write("robustness/demo.ini", text)
        return run(gen_robustness.main, list(argv))

    def test_generates_the_table_and_checks_it(self):
        rc, out = self.gen(self.ITEMS)
        self.assertEqual(rc, 0, out)
        doc = self.read(gen_robustness.DOC)
        # the value of the parameter is written into the row; the requirement and the test using the
        # fault codes are added to those named; an unusable requirement ('?') is not
        self.assertIn("more than DEMO_TICKS = 10 ticks in a row", doc)
        self.assertIn("| HLR-AZOS-061 | t_other t_demo |", doc)
        self.assertIn("demo 1, 2", doc)
        self.assertIn("1 item: 0 discrete inputs, 0 analog validity checks, 1 monitor, 0 functions; "
                      "2 fault codes of 1 catalogue covered.", doc)
        self.assertIn("| `DEMO_TICKS` | 10 | ticks |", doc)
        rc, out = self.gen(self.ITEMS, ["--check"])
        self.assertEqual(rc, 0, out)
        # the parameter changes: the table is out of date
        self.write("params/demo.ini", PARAMS.replace("value     = 10", "value     = 12"))
        rc, out = self.gen(self.ITEMS, ["--check"])
        self.assertEqual(rc, 1, out)
        self.assertIn("out of date", out)

    def test_a_row_cannot_quote_what_the_code_does_not_use(self):
        # a parameter the code of the item never uses (only in a comment), and one that does not exist
        rc, out = self.gen(self.ITEMS.replace("hysteresis = none", "hysteresis = {DEMO_GAIN} and {DEMO_NONE}"))
        self.assertEqual(rc, 1, out)
        self.assertIn("{DEMO_GAIN} is used neither where the item's faults are raised", out)
        self.assertIn("{DEMO_NONE} is not a parameter of params/*.ini", out)

    def test_every_fault_and_button_is_covered(self):
        rc, out = self.gen(self.ITEMS.replace("DEMO_FLT_*", "DEMO_FLT_A").replace("inputs    = HAL_BTN_X\n", ""))
        self.assertEqual(rc, 1, out)
        self.assertIn("fault DEMO_FLT_B (faults/demo.ini) is in no item of robustness/", out)
        self.assertIn("push button HAL_BTN_X (hal/include/hal.h) is in no item's 'inputs'", out)
        rc, out = self.gen(self.ITEMS.replace("DEMO_FLT_*", "DEMO_FLT_* NOPE_*"))
        self.assertIn("'NOPE_*' matches no fault code", out)

    def test_names_must_exist_and_statuses_need_a_note(self):
        bad = (self.ITEMS.replace("tests     = t_other", "tests     = t_gone\nhlr       = HLR-AZOS-999")
               .replace("inputs    = HAL_BTN_X", "inputs    = HAL_BTN_X no_such_input")
               .replace("status    = ok", "status    = fixed\nfoo       = 1"))
        rc, out = self.gen(bad)
        self.assertEqual(rc, 1, out)
        self.assertIn("test t_gone is not a test function in tests/", out)
        self.assertIn("requirement HLR-AZOS-999 does not exist", out)
        self.assertIn("input no_such_input is not an identifier of the flight sources", out)
        self.assertIn("a fixed item says what was done or why in 'note'", out)
        self.assertIn("unknown key 'foo'", out)

    def test_frames_macros_are_shown_as_times(self):
        params = {}
        for name, value, unit in (("A", "FCS_FRAMES(100u)", "frames"), ("B", "FCS_HALF_FRAMES(T)", "frames"),
                                  ("T", "200", "ms")):
            params[name] = db.Section("item", name, 1)
            params[name].keys["value"] = value
            params[name].keys["unit"] = unit
        self.assertEqual(gen_robustness.shown("A", params), "100 ms (160 Hz frames)")
        self.assertEqual(gen_robustness.shown("B", params), "200 ms (80 Hz frames)")
        self.assertEqual(gen_robustness.shown("T", params), "200 ms")

    def test_the_repository_table_is_in_step(self):
        db.ROOT = self.old_root
        rc, out = run(gen_robustness.main, ["--check"])
        self.assertEqual(rc, 0, out)


class RulesTests(unittest.TestCase):

    def test_generated_banner_is_recognised(self):
        self.assertTrue(check_rules.GENERATED.search(db.banner("params/x.ini", db.GEN_PARAMS)))
        self.assertTrue(check_rules.GENERATED.search(db.banner("faults/", db.GEN_FAULTS)))
        self.assertIsNone(check_rules.TABLE_HOME.search("apps/fcs/include/fcs_nav_params.h"))
        self.assertTrue(check_rules.TABLE_HOME.search("kernel/src/azos_tables.c"))


class BareRuleTests(unittest.TestCase):
    """BARE: no floating point, dynamic memory or recursion in the backup unit and the monitor
    (review finding R1-013: the unit tests asserted sizeof, which a float passes)."""

    def hits(self, src):
        code = check_rules.strip(src)
        return [t for _, t in check_rules.find_bare(code)] + [t for _, t in check_rules.find_bare_includes(src)]

    def test_floating_point_and_dynamic_memory_are_found(self):
        self.assertEqual(self.hits("azos_f32 trim;\n"), ["azos_f32"])
        self.assertEqual(self.hits("x = (float)y; double d;\n"), ["float", "double"])
        self.assertEqual(self.hits("p = malloc(n); free(p);\n"), ["malloc", "free"])
        self.assertEqual(self.hits("azos_s32 k = 3 * 0.5;\n"), ["floating-point constant 0.5"])
        self.assertEqual(self.hits("azos_s32 k = 1e3;\n"), ["floating-point constant 1e3"])
        self.assertEqual(self.hits("#include <math.h>\n#include <stdlib.h>\n"), ["#include of math.h", "#include of stdlib.h"])

    def test_comments_strings_and_integers_are_not(self):
        self.assertEqual(self.hits("/* no float, no malloc, 0.5 */ azos_s32 floating = 3; // double\n"), [])
        self.assertEqual(self.hits('const azos_char *t = "float 1.5";\nazos_u32 x = 0x1E3u; azos_u32 freed;\n'), [])
        self.assertEqual(self.hits('#include <stddef.h>\n#include "bcu.h"\n/* #include <math.h> */\n'), [])

    def test_recursion_is_found_across_the_files_of_a_unit(self):
        a = check_rules.strip("static azos_s32 f(azos_s32 n)\n{\n    return (n > 0) ? f(n - 1) : 0;\n}\n")
        self.assertEqual([t for _, _, t in check_rules.find_recursion({"u/a.c": a})], ["recursion: f can call itself"])
        b = check_rules.strip("void g(void);\nvoid h(void)\n{\n    if (x) { g(); }\n}\n")
        c = check_rules.strip("void h(void);\nvoid g(void)\n{\n    h();\n}\nvoid k(void)\n{\n    g();\n}\n")
        found = sorted(check_rules.find_recursion({"u/b.c": b, "u/c.c": c}))
        self.assertEqual([(f, t) for f, _, t in found],
                         [("u/b.c", "recursion: h can call itself"), ("u/c.c", "recursion: g can call itself")])
        d = check_rules.strip("void p(void)\n{\n    q(); /* p() */\n}\nvoid q(void)\n{\n    r(1);\n}\n")
        self.assertEqual(list(check_rules.find_recursion({"u/d.c": d})), [])

    def test_the_two_units_are_in_scope_and_have_no_finding_and_no_baseline(self):
        self.assertEqual(check_rules.SCOPE["BARE"], ("apps/backup/", "apps/monitor/"))
        found = check_rules.scan()
        self.assertEqual(found["BARE"], {})
        self.assertNotIn("BARE", check_rules.counts(found))
        # every function of the two units was seen by the recursion check
        with open(os.path.join(check_rules.ROOT, "apps", "backup", "bcu.c"), encoding="utf-8") as fh:
            names = check_rules.functions(check_rules.strip(fh.read()))
        for name in ("bcu_step", "bcu_law", "bcu_kat", "link_in", "engage", "law", "outputs", "bcu_init"):
            self.assertIn(name, names)

    def test_a_waiver_does_not_hide_a_finding(self):
        # the rule has no waiver: scan() keeps a finding on a line that carries one
        self.assertIn("BARE", check_rules.ZERO)


class RefreshCountsTests(unittest.TestCase):
    """tools/refresh_counts.py: the markers, their formats, the date and unknown names."""

    def refresh(self, body, counts):
        d = tempfile.mkdtemp()
        try:
            path = os.path.join(d, "x.md")
            with open(path, "w", encoding="utf-8", newline="\n") as f:
                f.write(body)
            return refresh_counts.refresh(path, counts, "2030-01-02")
        finally:
            shutil.rmtree(d, ignore_errors=True)

    def test_counts_formats_and_date(self):
        body = ("On <!--n:date-->2026-12-02<!--/n-->: <!--n:hlr-->1<!--/n--> HLRs, "
                "<!--n:loc_lanes sp-->9<!--/n--> lines, <!--n:file_cases:tests/unit/t.c-->0 (0)<!--/n-->.")
        c = {"hlr": 366, "loc_lanes": 31928, "file_cases:tests/unit/t.c": "9 (7)"}
        old, new, missing = self.refresh(body, c)
        self.assertEqual(missing, [])
        self.assertIn("<!--n:hlr-->366<!--/n-->", new)
        self.assertIn("<!--n:loc_lanes sp-->31 928<!--/n-->", new)
        self.assertIn("<!--n:file_cases:tests/unit/t.c-->9 (7)<!--/n-->", new)
        self.assertIn("<!--n:date-->2030-01-02<!--/n-->", new)
        # in step: nothing changes, the date neither
        old2, new2, _ = self.refresh(new.replace("2030-01-02", "2026-12-02"), c)
        self.assertEqual(old2, new2)

    def test_unknown_name_is_reported(self):
        _, new, missing = self.refresh("<!--n:no_such_count-->3<!--/n-->", {})
        self.assertEqual(missing, ["no_such_count"])
        self.assertIn("-->3<!--/n-->", new)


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
