#!/usr/bin/env python3
"""Requirements traceability tool for AZOS.

Reads the three kinds of trace data kept in the repository and checks that they
agree:

  * high-level requirements (HLR): headings of docs/do178c/SRS-HLR.md, of the form
    "### HLR-<AREA>-<NNN> <title>";
  * low-level requirements (LLR): "@llr" and "@trace" tags in the Doxygen block above
    every function in kernel/, ports/, hal/ and apps/;
  * test cases: "@verifies" comments directly above each test function in tests/.

Usage (from the repository root):

  python3 tools/trace.py --check     check the trace data; exit 1 on any error
  python3 tools/trace.py --sdd       write docs/do178c/SDD-LLR.md
  python3 tools/trace.py --matrix    write docs/do178c/trace-matrix.md

Options may be combined. Python 3 standard library only.
"""

import argparse
import os
import re
import sys
from collections import OrderedDict

SRC_DIRS = ("kernel", "ports", "hal", "apps")
TEST_DIRS = ("tests",)
SRS_PATH = os.path.join("docs", "do178c", "SRS-HLR.md")
SDD_PATH = os.path.join("docs", "do178c", "SDD-LLR.md")
MATRIX_PATH = os.path.join("docs", "do178c", "trace-matrix.md")

HLR_RE = re.compile(r"\bHLR-[A-Z]+-\d{3}\b")
LLR_RE = re.compile(r"\bLLR-[A-Z0-9]+(?:-[A-Z0-9]+)*-\d{3}\b")
ANY_ID_RE = re.compile(r"\b(?:HLR|LLR)-[A-Z0-9-]*[A-Z0-9]\b")
LLR_TAG_RE = re.compile(r"@llr\s+(\S+)\s*(.*)$")
TRACE_TAG_RE = re.compile(r"@trace\b(.*)$")
INLINE_TAG_RE = re.compile(r"(?<=\S)\s+(?=@(?:llr|trace)\b)")
VERIFIES_RE = re.compile(r"^\s*(?:/\*+|\*|//)\s*@verifies\b(.*)$")
SRS_HEADING_RE = re.compile(r"^###\s+(HLR-[A-Z]+-\d{3})\s+(.+?)\s*$")
SRS_FIELD_RE = re.compile(r"^\s*[-*]\s+\*\*(Requirement|Rationale|DAL|Allocation):\*\*\s*(.*)$")
C_KEYWORDS = {"if", "for", "while", "switch", "return", "sizeof", "do", "else"}


# ---------------------------------------------------------------------------------------------
# Data


class Llr(object):
    """One low-level requirement and where it is implemented."""

    def __init__(self, ident, text, path, line, function):
        self.ident = ident
        self.text = text
        self.path = path
        self.line = line
        self.function = function
        self.function_line = line  # line of the function definition, when found
        self.parents = []        # HLR IDs from the @trace line of the same block
        self.has_trace = False
        self.tests = []          # Test objects that verify this LLR


class Test(object):
    """One test case (a C function preceded by an @verifies comment)."""

    def __init__(self, path, line, function, ids):
        self.path = path
        self.line = line
        self.function = function
        self.ids = ids


class Hlr(object):
    """One high-level requirement from the SRS."""

    def __init__(self, ident, title, line):
        self.ident = ident
        self.title = title
        self.line = line
        self.fields = {}
        self.llrs = []           # Llr objects that trace to this HLR
        self.tests = []          # Test objects that name this HLR directly


class Findings(object):
    """Errors (fail the check) and warnings (reported only)."""

    def __init__(self):
        self.errors = []
        self.warnings = []

    def error(self, where, msg):
        self.errors.append("%s: %s" % (where, msg))

    def warn(self, where, msg):
        self.warnings.append("%s: %s" % (where, msg))


# ---------------------------------------------------------------------------------------------
# Helpers


def rel(path):
    return os.path.relpath(path).replace(os.sep, "/")


def read_lines(path):
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        return f.read().splitlines()


def source_files(dirs, exts):
    out = []
    for d in dirs:
        for root, subdirs, files in os.walk(d):
            subdirs.sort()
            for name in sorted(files):
                if os.path.splitext(name)[1] in exts:
                    out.append(os.path.join(root, name))
    return out


def id_key(ident):
    """Sort key: text parts compared as text, number parts as numbers (a number before a text
    when IDs of different shapes meet, e.g. LLR-PRM-KERNEL-001 and LLR-PRM-KERNEL-FAULTS-001)."""
    return [(0, int(p), "") if p.isdigit() else (1, 0, p) for p in ident.split("-")]


def slug(heading):
    """GitHub-style anchor for a Markdown heading."""
    s = heading.strip().lower()
    s = re.sub(r"[^\w\- ]", "", s)
    return s.replace(" ", "-")


def strip_comment_prefix(line):
    """Text of one line inside a /** ... */ block, without the leading ' * '."""
    s = line.strip()
    if s.startswith("/**"):
        s = s[3:]
    elif s.startswith("*") and not s.startswith("*/"):
        s = s[1:]
    if s.endswith("*/"):
        s = s[:-2]
    return s.rstrip()


def declared_name(code_lines):
    """Name of the function (or object) declared by the code that follows a block."""
    text = ""
    for ln in code_lines:
        s = ln.strip()
        if not s or s.startswith("//"):
            continue
        if s.startswith("/*") and not text:
            return None
        text += " " + s
        if re.search(r"[{;=]", s) or (s.startswith("#") and not s.endswith("\\")):
            break
    text = text.strip()
    m = re.match(r"#\s*define\s+(\w+)", text)
    if m:
        return m.group(1)
    head = re.split(r"[{;=]", text, 1)[0]
    if "(" in head:
        before = head.split("(", 1)[0]
        names = [n for n in re.findall(r"\w+", before) if n not in C_KEYWORDS]
        return names[-1] if names else None
    head = re.sub(r"\[[^\]]*\]", "", head)
    names = re.findall(r"\w+", head)
    return names[-1] if names else None


# ---------------------------------------------------------------------------------------------
# Parsers


def parse_sources(findings):
    """Collect the @llr and @trace tags of every Doxygen block in the source tree."""
    llrs = OrderedDict()
    files = source_files(SRC_DIRS, (".c", ".h"))
    for path in files:
        lines = read_lines(path)
        i = 0
        while i < len(lines):
            if not lines[i].lstrip().startswith("/**"):
                i += 1
                continue
            start = i
            while i < len(lines) and "*/" not in lines[i]:
                i += 1
            end = i
            block = []     # (line number, text) pairs
            for n in range(start, end + 1):
                # A one-line block such as "/** @llr ... @trace ... */" holds several tags.
                for piece in INLINE_TAG_RE.split(strip_comment_prefix(lines[n])):
                    block.append((n + 1, piece))
            if any(("@llr" in b) or ("@trace" in b) for _, b in block):
                parse_block(path, end + 1, block, lines[end + 1:end + 15], llrs, findings)
            i = end + 1
    return llrs, files


def parse_block(path, code_start, block, code_after, llrs, findings):
    """Record the LLRs of one Doxygen block; code_start is the 0-based index of the next line."""
    where_file = rel(path)
    function = declared_name(code_after)
    function_line = code_start + 1
    if function is not None:
        for k, ln in enumerate(code_after):
            if re.search(r"\b%s\b" % re.escape(function), ln):
                function_line = code_start + k + 1
                break
    entries = []           # (ident, [text parts], line)
    trace_ids = []
    trace_seen = False
    current = None         # ("llr", entry) or ("trace", None) while a tag may wrap
    for lineno, text in block:
        body = text.strip()
        m_llr = LLR_TAG_RE.search(body) if body.startswith("@llr") else None
        m_trace = TRACE_TAG_RE.search(body) if body.startswith("@trace") else None
        if m_llr:
            ident = m_llr.group(1)
            if not LLR_RE.fullmatch(ident):
                findings.error("%s:%d" % (where_file, lineno), "malformed LLR ID '%s'" % ident)
            entry = [ident, [m_llr.group(2).strip()], lineno]
            entries.append(entry)
            current = ("llr", entry)
        elif m_trace:
            if trace_seen:
                findings.error("%s:%d" % (where_file, lineno), "more than one @trace in a block")
            trace_seen = True
            trace_ids.extend(trace_tokens(m_trace.group(1), where_file, lineno, findings))
            current = ("trace", None)
        elif body == "" or body.startswith("@") or body.startswith("\\"):
            current = None
        elif current is not None and text.startswith("  "):
            if current[0] == "llr":
                current[1][1].append(body)
            else:
                trace_ids.extend(trace_tokens(body, where_file, lineno, findings))
        else:
            current = None
    if trace_seen and not entries:
        findings.error("%s:%d" % (where_file, block[0][0]), "@trace without any @llr in the block")
    for ident, parts, lineno in entries:
        text = " ".join(p for p in parts if p)
        where = "%s:%d" % (where_file, lineno)
        if not text:
            findings.error(where, "%s has no requirement text" % ident)
        elif not re.search(r"\bshall\b", text):
            findings.warn(where, "%s has no 'shall'" % ident)
        if function is None:
            findings.warn(where, "%s is not followed by a function" % ident)
        if ident in llrs:
            prev = llrs[ident]
            if prev.text != text:
                findings.error(where, "duplicate %s with different text (first at %s:%d)"
                               % (ident, prev.path, prev.line))
            else:
                findings.warn(where, "%s repeated (first at %s:%d)" % (ident, prev.path, prev.line))
            for h in trace_ids:
                if h not in prev.parents:
                    prev.parents.append(h)
            prev.has_trace = prev.has_trace or trace_seen
            continue
        llr = Llr(ident, text, where_file, lineno, function)
        llr.function_line = function_line
        llr.parents = list(OrderedDict.fromkeys(trace_ids))
        llr.has_trace = trace_seen
        if not trace_seen:
            findings.error(where, "%s has no @trace" % ident)
        llrs[ident] = llr


def trace_tokens(text, where_file, lineno, findings):
    ids = []
    for tok in re.split(r"[\s,;]+", text.strip()):
        if not tok:
            continue
        if HLR_RE.fullmatch(tok):
            ids.append(tok)
        else:
            findings.error("%s:%d" % (where_file, lineno), "@trace names '%s', not an HLR ID" % tok)
    return ids


def parse_srs(findings):
    hlrs = OrderedDict()
    if not os.path.exists(SRS_PATH):
        findings.error(rel(SRS_PATH), "file not found")
        return hlrs
    current = None
    field = None
    for n, line in enumerate(read_lines(SRS_PATH), 1):
        m = SRS_HEADING_RE.match(line)
        if m:
            ident, title = m.group(1), m.group(2)
            if ident in hlrs:
                findings.error("%s:%d" % (rel(SRS_PATH), n), "duplicate heading for %s" % ident)
            current = Hlr(ident, title, n)
            hlrs[ident] = current
            field = None
            continue
        if line.startswith("#"):
            current = None
            continue
        if current is None:
            continue
        f = SRS_FIELD_RE.match(line)
        if f:
            field = f.group(1)
            current.fields[field] = f.group(2).strip()
        elif field is not None and line.startswith("  ") and line.strip():
            current.fields[field] += " " + line.strip()      # wrapped field text
        else:
            field = None
    for h in hlrs.values():
        where = "%s:%d" % (rel(SRS_PATH), h.line)
        if "shall" not in h.fields.get("Requirement", ""):
            findings.error(where, "%s has no 'Requirement' line with 'shall'" % h.ident)
        if not re.fullmatch(r"[A-E]", h.fields.get("DAL", "")):
            findings.error(where, "%s has no DAL (A to E)" % h.ident)
    return hlrs


def parse_tests(findings):
    tests = []
    for path in source_files(TEST_DIRS, (".c", ".h")):
        lines = read_lines(path)
        i = 0
        while i < len(lines):
            m = VERIFIES_RE.match(lines[i])
            if not m:
                if re.search(r"(?<!`)@verifies\b", lines[i]):  # `@verifies` in backticks is prose
                    # not at the start of a comment line ("/*", "*" or "//"): the tag would be lost
                    findings.warn("%s:%d" % (rel(path), i + 1),
                                  "@verifies not at the start of a comment line: not read")
                i += 1
                continue
            start = i
            text = m.group(1)
            first = lines[i].lstrip()
            # Still inside a block comment after this line ("/* @verifies" or " * @verifies")?
            in_block = (first.startswith("/*") or first.startswith("*")) and "*/" not in first
            i += 1
            # Continuation: the rest of the comment, and any comment lines straight after it.
            while i < len(lines):
                s = lines[i].strip()
                if in_block:
                    text += " " + s
                    if "*/" in s:
                        in_block = False
                    i += 1
                elif s.startswith("/*") or s.startswith("//"):
                    text += " " + s
                    in_block = "*/" not in s and s.startswith("/*")
                    i += 1
                elif s == "":
                    i += 1
                else:
                    break
            ids = list(OrderedDict.fromkeys(ANY_ID_RE.findall(text)))
            function = declared_name(lines[i:i + 5])
            where = "%s:%d" % (rel(path), start + 1)
            if not ids:
                findings.warn(where, "@verifies without any requirement ID")
            if function is None:
                findings.warn(where, "@verifies not followed by a test function")
            tests.append(Test(rel(path), start + 1, function, ids))
    return tests


# ---------------------------------------------------------------------------------------------
# Linking and checks


def link(llrs, hlrs, tests, findings):
    for llr in llrs.values():
        for h in llr.parents:
            if h in hlrs:
                hlrs[h].llrs.append(llr)
            else:
                findings.error("%s:%d" % (llr.path, llr.line),
                               "%s traces to %s, which is not in the SRS" % (llr.ident, h))
    for h in hlrs.values():
        if not h.llrs:
            findings.error("%s:%d" % (rel(SRS_PATH), h.line),
                           "%s has no LLR tracing to it" % h.ident)
    for t in tests:
        for ident in t.ids:
            if ident in llrs:
                llrs[ident].tests.append(t)
            elif ident in hlrs:
                hlrs[ident].tests.append(t)
            else:
                findings.error("%s:%d" % (t.path, t.line), "@verifies names unknown ID %s" % ident)


def pct(n, d):
    return 100.0 * n / d if d else 0.0


def check(llrs, hlrs, tests, src_files, findings):
    n_llr = len(llrs)
    n_hlr = len(hlrs)
    llr_traced = sum(1 for l in llrs.values() if l.parents)
    hlr_with_llr = sum(1 for h in hlrs.values() if h.llrs)
    llr_tested = [l for l in llrs.values() if l.tests]
    untested = [l for l in llrs.values() if not l.tests]
    hlr_tested = sum(1 for h in hlrs.values()
                     if h.tests or any(l.tests for l in h.llrs))
    test_files = sorted(set(t.path for t in tests))

    def ratio(n, d):
        return "%d/%d (%.1f%%)" % (n, d, pct(n, d))

    print("AZOS requirements trace check")
    print("  source files scanned        %d" % len(src_files))
    print("  HLRs in SRS                 %d" % n_hlr)
    print("  LLRs in source              %d" % n_llr)
    print("  test cases with @verifies   %d (in %d files)" % (len(tests), len(test_files)))
    print("  LLR -> HLR coverage         " + ratio(llr_traced, n_llr))
    print("  HLR -> LLR coverage         " + ratio(hlr_with_llr, n_hlr))
    print("  LLR test coverage           " + ratio(len(llr_tested), n_llr))
    print("  HLR test coverage           " + ratio(hlr_tested, n_hlr)
          + " (directly or through an LLR)")

    if untested:
        print("\nLLRs without a verifying test (%d):" % len(untested))
        by_file = OrderedDict()
        for l in untested:
            by_file.setdefault(l.path, []).append(l.ident)
        for path, ids in by_file.items():
            print("  %s" % path)
            for k in range(0, len(ids), 4):
                print("    " + "  ".join(ids[k:k + 4]))
    if findings.warnings:
        print("\nWarnings (%d):" % len(findings.warnings))
        for w in findings.warnings:
            print("  " + w)
    if findings.errors:
        print("\nErrors (%d):" % len(findings.errors))
        for e in findings.errors:
            print("  " + e)
        print("\nTrace check FAILED")
        return 1
    print("\nTrace check passed")
    return 0


# ---------------------------------------------------------------------------------------------
# Generated documents

GENERATED_NOTE = ("<!-- Generated by tools/trace.py from the source tree, the SRS and the tests. "
                  "Do not edit: change the sources and run the tool again. -->")


def write_text(path, lines):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines).rstrip() + "\n")
    print("wrote %s" % rel(path))


def hlr_link(ident, hlrs, prefix="SRS-HLR.md"):
    h = hlrs.get(ident)
    if h is None:
        return ident
    return "[%s](%s#%s)" % (ident, prefix, slug("%s %s" % (h.ident, h.title)))


def test_link(t, from_dir):
    path = os.path.relpath(t.path, from_dir).replace(os.sep, "/")
    return "[`%s`](%s#L%d)" % (t.function or "?", path, t.line)


def write_sdd(llrs, hlrs):
    out_dir = os.path.dirname(SDD_PATH)
    by_file = OrderedDict()
    for l in llrs.values():
        by_file.setdefault(l.path, []).append(l)
    lines = [
        GENERATED_NOTE,
        "",
        "# AZOS Software Design Description: low-level requirements",
        "",
        "This document lists every low-level requirement (LLR) of the airborne software, grouped",
        "by source file in the order they appear. Each LLR is written in the Doxygen block of the",
        "function that implements it (`@llr`), and that block names its parent high-level",
        "requirements (`@trace`). The design standard is [SDS-standards.md](SDS-standards.md);",
        "the high-level requirements are in [SRS-HLR.md](SRS-HLR.md).",
        "",
        "| Files | LLRs | LLRs with a test |",
        "|---:|---:|---:|",
        "| %d | %d | %d |" % (len(by_file), len(llrs), sum(1 for l in llrs.values() if l.tests)),
        "",
        "## Contents",
        "",
    ]
    for path, items in by_file.items():
        lines.append("- [%s](#%s) (%d)" % (path, slug(path), len(items)))
    for path, items in by_file.items():
        src = os.path.relpath(path, out_dir).replace(os.sep, "/")
        lines += ["", "## %s" % path, "", "Source: [%s](%s)" % (path, src)]
        for l in items:
            lines += ["", "### %s" % l.ident, "", l.text, ""]
            lines.append("- Function: [`%s`](%s#L%d)" % (l.function or "?", src, l.function_line))
            lines.append("- Parent HLRs: " + (", ".join(hlr_link(h, hlrs) for h in l.parents)
                                              if l.parents else "**none**"))
            lines.append("- Verified by: " + (", ".join(test_link(t, out_dir) for t in l.tests)
                                              if l.tests else "*no test yet*"))
    write_text(SDD_PATH, lines)


def write_matrix(llrs, hlrs, tests):
    out_dir = os.path.dirname(MATRIX_PATH)
    lines = [
        GENERATED_NOTE,
        "",
        "# AZOS trace matrix",
        "",
        "High-level requirement to low-level requirements to test cases. HLRs are defined in",
        "[SRS-HLR.md](SRS-HLR.md) and LLRs in [SDD-LLR.md](SDD-LLR.md). A test listed against",
        "an HLR names that HLR in its own `@verifies` tag; a test listed against an LLR names",
        "the LLR.",
        "",
        "## Summary",
        "",
        "| HLR | Title | DAL | LLRs | LLRs tested | Direct HLR tests |",
        "|---|---|:-:|---:|---:|---:|",
    ]
    for h in hlrs.values():
        tested = sum(1 for l in h.llrs if l.tests)
        lines.append("| %s | %s | %s | %d | %d | %d |" % (
            hlr_link(h.ident, hlrs), h.title, h.fields.get("DAL", "?"),
            len(h.llrs), tested, len(h.tests)))
    lines += ["", "## Detail", ""]
    for h in hlrs.values():
        lines += ["### %s %s" % (h.ident, h.title), ""]
        if h.tests:
            lines += ["Tests naming this HLR: " +
                      ", ".join(test_link(t, out_dir) for t in h.tests), ""]
        lines += ["| LLR | Function | Verified by |", "|---|---|---|"]
        for l in sorted(h.llrs, key=lambda x: id_key(x.ident)):
            src = os.path.relpath(l.path, out_dir).replace(os.sep, "/")
            lines.append("| [%s](SDD-LLR.md#%s) | [`%s`](%s#L%d) (%s) | %s |" % (
                l.ident, slug(l.ident), l.function or "?", src, l.function_line,
                os.path.basename(l.path),
                ", ".join(test_link(t, out_dir) for t in l.tests) if l.tests else "*none*"))
        lines.append("")
    untested_tests = [t for t in tests if not t.ids]
    if untested_tests:
        lines += ["## Test cases without requirement IDs", ""]
        for t in untested_tests:
            lines.append("- " + test_link(t, out_dir))
    write_text(MATRIX_PATH, lines)


# ---------------------------------------------------------------------------------------------


def main(argv=None):
    ap = argparse.ArgumentParser(description="AZOS requirements traceability tool.")
    ap.add_argument("--check", action="store_true", help="check the trace data; exit 1 on errors")
    ap.add_argument("--sdd", action="store_true", help="write %s" % SDD_PATH.replace(os.sep, "/"))
    ap.add_argument("--matrix", action="store_true",
                    help="write %s" % MATRIX_PATH.replace(os.sep, "/"))
    args = ap.parse_args(argv)
    if not (args.check or args.sdd or args.matrix):
        ap.print_help()
        return 2

    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    os.chdir(root)

    findings = Findings()
    llrs, src_files = parse_sources(findings)
    hlrs = parse_srs(findings)
    tests = parse_tests(findings)
    link(llrs, hlrs, tests, findings)

    status = 0
    if args.sdd:
        write_sdd(llrs, hlrs)
    if args.matrix:
        write_matrix(llrs, hlrs, tests)
    if args.check:
        status = check(llrs, hlrs, tests, src_files, findings)
    return status


if __name__ == "__main__":
    sys.exit(main())
