#!/usr/bin/env python3
"""Shared code of the AZOS data item tools.

The parameter database (params/*.ini) and the fault catalogue database (faults/*.ini) use one
text format, described in docs/design/parameters.md section 2. This module holds what the four
tools have in common:

    tools/gen_params.py      params/*.ini  -> C headers, docs/design/parameters.md, unit-test table
    tools/gen_faults.py      faults/*.ini  -> fault headers, ground-station module, fault-catalogue.md
    tools/import_params.py   hand-written *_params.h, azos_limits.h -> params/*.ini
    tools/import_faults.py   X-macro, enum and #define fault lists -> faults/*.ini

It provides the file parser (with line numbers for every key), text edits that keep comments
(for the importers), C literals and project types, a C constant-expression evaluator (for range
checks) and helpers for generated files.

Plain Python 3.6 or later, standard library only (the CI runner has Python 3.9 without tomllib
or PyYAML).
"""

import os
import re
import struct
from collections import OrderedDict

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PARAMS_DIR = "params"
FAULTS_DIR = "faults"
GEN_PARAMS = "tools/gen_params.py"
GEN_FAULTS = "tools/gen_faults.py"

# Banner of every generated file; tools/check_rules.py and the importers recognise it.
BANNER_MARK = "GENERATED from "
BANNER_TAIL = "do not edit"


def banner(source, tool):
    return "GENERATED from %s by %s - do not edit" % (source, tool)


def is_generated(text):
    """True when a file's first lines carry the generated-file banner."""
    head = text[:600]
    return BANNER_MARK in head and BANNER_TAIL in head


def rel(path):
    return os.path.relpath(path, ROOT).replace(os.sep, "/")


def read_text(path):
    with open(os.path.join(ROOT, path), "r", encoding="utf-8", newline="") as fh:
        return fh.read().replace("\r\n", "\n")


def write_text(path, text):
    full = os.path.join(ROOT, path)
    d = os.path.dirname(full)
    if d and not os.path.isdir(d):
        os.makedirs(d)
    with open(full, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(text)


# =============================================================================================
# Database file format
# =============================================================================================

SECTION_RE = re.compile(r"^\[\s*([^\]]*?)\s*\]\s*$")
KEY_RE = re.compile(r"^([a-z][a-z0-9_]*)\s*=(.*)$")
IDENT_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")
KEY_WIDTH = 9          # keys are aligned to this width when the importers write them

# Keys whose value keeps its line breaks (Doxygen text with lists and tables).
VERBATIM_KEYS = ("doc",)


class Section(object):
    """One [section] of a database file: its kind, name, keys and where each came from."""

    def __init__(self, kind, name, line):
        self.kind = kind          # 'file', 'catalogue', 'group', 'check' or 'item'
        self.name = name
        self.line = line
        self.keys = OrderedDict()
        self.key_lines = {}

    def get(self, key, default=""):
        return self.keys.get(key, default)

    def text(self, key, default=""):
        """A prose value with its line breaks folded into single spaces."""
        v = self.keys.get(key)
        if v is None:
            return default
        return " ".join(v.split())

    def where(self, db, key=None):
        line = self.key_lines.get(key, self.line) if key else self.line
        return "%s:%d" % (db.path, line)


class DbFile(object):
    """A parsed database file."""

    def __init__(self, path):
        self.path = path              # repository-relative
        self.sections = []
        self.errors = []              # "path:line: message"

    def error(self, line, msg):
        self.errors.append("%s:%d: %s" % (self.path, line, msg))

    @property
    def head(self):
        for s in self.sections:
            if s.kind in ("file", "catalogue"):
                return s
        return None

    def items(self):
        return [s for s in self.sections if s.kind == "item"]


def section_kind(name):
    """(kind, name) of a section header text, or (None, message)."""
    if name in ("file", "catalogue"):
        return name, name
    m = re.match(r"^(group|check)\s*:\s*(.+)$", name)
    if m:
        return m.group(1), m.group(2).strip()
    if IDENT_RE.match(name):
        return "item", name
    return None, "section [%s] is not [file], [catalogue], [group: title], [check: name] or a " \
                 "C identifier" % name


def dedent(lines):
    """Remove the indentation common to the non-empty lines."""
    ind = [len(l) - len(l.lstrip()) for l in lines if l.strip()]
    cut = min(ind) if ind else 0
    return [l[cut:] if l.strip() else "" for l in lines]


def parse_db(path, text=None):
    """Parse one database file; syntax errors are collected in DbFile.errors."""
    db = DbFile(path)
    if text is None:
        text = read_text(path)
    cur = None
    state = {"key": None, "first": "", "cont": [], "blank": 0, "line": 0}

    def finish():
        key = state["key"]
        if key is None:
            return
        parts = [state["first"]] if state["first"] else []
        cont = dedent(state["cont"])
        if parts or cont:
            value = "\n".join(parts + cont).strip("\n")
        else:
            value = ""
        cur.keys[key] = value
        state["key"] = None
        state["cont"] = []

    for no, raw in enumerate(text.split("\n"), 1):
        line = raw.rstrip()
        if not line.strip():
            if state["key"] is not None:
                state["blank"] += 1
            continue
        if line.startswith("#"):
            continue                     # a comment starts in column 1
        if line[0] in " \t":
            if state["key"] is None:
                if line.lstrip().startswith("#"):
                    continue
                db.error(no, "indented line outside a value")
            else:
                state["cont"].extend([""] * state["blank"])
                state["cont"].append(line.replace("\t", "    "))
            state["blank"] = 0
            continue
        finish()
        state["blank"] = 0
        m = SECTION_RE.match(line)
        if m:
            kind, name = section_kind(m.group(1))
            if kind is None:
                db.error(no, name)
                cur = Section("bad", m.group(1), no)
            else:
                cur = Section(kind, name, no)
                db.sections.append(cur)
            continue
        m = KEY_RE.match(line)
        if m:
            if cur is None:
                db.error(no, "key before the first [section]")
                cur = Section("bad", "", no)
            key = m.group(1)
            if key in cur.keys or key == state["key"]:
                db.error(no, "key '%s' repeated in [%s]" % (key, cur.name))
            state["key"] = key
            state["first"] = m.group(2).strip()
            state["line"] = no
            cur.key_lines[key] = no
            continue
        db.error(no, "not a [section], 'key = value', comment or indented continuation: %s"
                 % line.strip()[:60])
    finish()
    return db


def load_dir(dirname):
    """Parse every *.ini of a database directory, in name order."""
    full = os.path.join(ROOT, dirname)
    out = []
    if os.path.isdir(full):
        for f in sorted(os.listdir(full)):
            if f.endswith(".ini"):
                out.append(parse_db("%s/%s" % (dirname, f)))
    return out


# ---- Writing database text (importers) ------------------------------------------------------

def wrap_words(text, width, first_prefix, next_prefix):
    words = text.split()
    lines, cur = [], first_prefix
    empty = True
    for w in words:
        if not empty and len(cur) + 1 + len(w) > width:
            lines.append(cur)
            cur = next_prefix + w
        else:
            cur = cur + ("" if empty else " ") + w
        empty = False
    lines.append(cur)
    return lines


def format_key(key, value, width=100):
    """Lines of 'key = value'; long or multi-line values continue on lines indented 4 spaces."""
    head = "%-*s = " % (KEY_WIDTH, key)
    value = value if value is not None else ""
    if key in VERBATIM_KEYS or "\n" in value:
        rows = value.split("\n")
        out = [(head + rows[0]).rstrip()] if rows[0] else [head.rstrip()]
        for r in rows[1:]:
            out.append(("    " + r).rstrip() if r.strip() else "")
        return out
    if len(head) + len(value) <= width:
        return [(head + value).rstrip()]
    return wrap_words(value, width, head, "    ")


def format_section(header, pairs):
    """Text lines of one section: '[header]' and its key lines."""
    out = ["[%s]" % header]
    for k, v in pairs:
        if v is None:
            continue
        out.extend(format_key(k, v))
    return out


# The usual key order of an entry (the importers insert a new key at its place in this order).
PARAM_KEY_ORDER = ("type", "args", "value", "unit", "min", "max", "desc", "rationale", "doc",
                   "source", "override", "dal", "status")
FAULT_KEY_ORDER = ("code", "severity", "log_sev", "text", "detail", "source", "detection",
                   "alert", "maint", "response", "hlr", "status")


class TextDb(object):
    """A database file as lines, for edits that keep everything else (comments, order) as is."""

    def __init__(self, text):
        self.lines = text.split("\n")
        if self.lines and self.lines[-1] == "":
            self.lines.pop()

    def text(self):
        return "\n".join(self.lines) + "\n"

    def spans(self):
        """[(header text, start, end)]: a section runs from its header to the line before the
        comment and blank lines that precede the next header."""
        heads = [i for i, l in enumerate(self.lines) if SECTION_RE.match(l)]
        out = []
        for k, start in enumerate(heads):
            nxt = heads[k + 1] if k + 1 < len(heads) else len(self.lines)
            end = nxt
            while end - 1 > start and (not self.lines[end - 1].strip()
                                       or self.lines[end - 1].startswith("#")):
                end -= 1
            out.append((SECTION_RE.match(self.lines[start]).group(1).strip(), start, end))
        return out

    def find(self, header):
        for h, s, e in self.spans():
            if h == header:
                return s, e
        return None

    def key_span(self, start, end, key):
        for i in range(start + 1, end):
            m = KEY_RE.match(self.lines[i])
            if m and m.group(1) == key:
                j = i + 1
                while j < end and (not self.lines[j].strip() or self.lines[j][0] in " \t"
                                   or self.lines[j].lstrip().startswith("#")):
                    j += 1
                while j - 1 > i and not self.lines[j - 1].strip():
                    j -= 1
                return i, j
        return None

    def set_key(self, header, key, value, after=None, order=None):
        """Set or add one key of a section. A new key goes after the key named in 'after'
        (when present), else after the nearest key before it in 'order' (the usual key order),
        else at the end of the section."""
        s, e = self.find(header)
        new = format_key(key, value)
        ks = self.key_span(s, e, key)
        if ks:
            self.lines[ks[0]:ks[1]] = new
            return
        pos = e
        cands = [after] if after else []
        if order and key in order:
            cands += list(reversed(order[:list(order).index(key)]))
        for c in cands:
            a = self.key_span(s, e, c)
            if a:
                pos = a[1]
                break
        self.lines[pos:pos] = new

    def remove_key(self, header, key):
        s, e = self.find(header)
        ks = self.key_span(s, e, key)
        if ks:
            del self.lines[ks[0]:ks[1]]

    def insert_after(self, header, new_lines):
        """Insert a section (with a blank line before it) after the named section, or at the end
        of the file when header is None or not found."""
        span = self.find(header) if header else None
        pos = span[1] if span else len(self.lines)
        block = [""] + new_lines
        self.lines[pos:pos] = block

    def remove(self, header):
        span = self.find(header)
        if span:
            s, e = span
            # also the blank line before it
            if s > 0 and not self.lines[s - 1].strip():
                s -= 1
            del self.lines[s:e]


# =============================================================================================
# Types and literals
# =============================================================================================

# name: (signed, bits, literal suffix)
INT_TYPES = OrderedDict([
    ("azos_u8", (False, 8, "u")), ("azos_u16", (False, 16, "u")), ("azos_u32", (False, 32, "u")),
    ("azos_u64", (False, 64, "uLL")), ("azos_s8", (True, 8, "")), ("azos_s16", (True, 16, "")),
    ("azos_s32", (True, 32, "")), ("azos_s64", (True, 64, "LL")),
    ("int", (True, 32, "")), ("unsigned", (False, 32, "u")), ("long", (True, 32, "L")),
    ("unsigned long", (False, 32, "uL")), ("long long", (True, 64, "LL")),
    ("unsigned long long", (False, 64, "uLL")),
])
# name: (literal suffix, bits)
FLOAT_TYPES = OrderedDict([("azos_f32", ("f", 32)), ("azos_f64", ("", 64)), ("float", ("f", 32)),
                           ("double", ("", 64))])
OTHER_TYPES = ("string", "macro")
AIRBORNE_TYPES = [t for t in INT_TYPES if t.startswith("azos_")] + \
                 [t for t in FLOAT_TYPES if t.startswith("azos_")] + list(OTHER_TYPES)
ALL_TYPES = list(INT_TYPES) + list(FLOAT_TYPES) + list(OTHER_TYPES)
DOMAINS = ("airborne", "simulator", "tool")
SOURCE_KINDS = ("datasheet", "standard", "icd", "analysis", "design", "definition", "assumed")
STATUSES = ("assumed", "imported", "reviewed")


def base_type(t):
    """'azos_u32[]' -> ('azos_u32', True)."""
    t = " ".join(t.split())
    if t.endswith("[]"):
        return t[:-2].strip(), True
    return t, False


def type_limits(t):
    """(min, max) of an integer type, None for others."""
    if t not in INT_TYPES:
        return None
    signed, bits, _ = INT_TYPES[t]
    if signed:
        return -(1 << (bits - 1)), (1 << (bits - 1)) - 1
    return 0, (1 << bits) - 1


NUM_RE = re.compile(r"^(?P<neg>-)?(?P<num>0[xX][0-9a-fA-F]+|(?:\d+\.\d*|\.\d+)(?:[eE][-+]?\d+)?|"
                    r"\d+[eE][-+]?\d+|\d+)(?P<suf>[uUlLfF]*)$")
STR_RE = re.compile(r'^"(?:[^"\\\n]|\\.)*"$')
# Adjacent string literals and names of other string parameters (C concatenation).
STRCAT_RE = re.compile(r'^(?:\s*(?:"(?:[^"\\\n]|\\.)*"|[A-Za-z_]\w*))+\s*$')


def is_string_value(text):
    """True for a C string literal or a concatenation of literals and string macro names."""
    t = text.strip()
    return bool(STR_RE.match(t) or ('"' in t and STRCAT_RE.match(t)))


def split_number(text):
    """('-', '0.5', 'f') for '(-0.5f)', '-0.5f' or '0.5f'; None when not a plain number."""
    t = text.strip()
    while t.startswith("(") and t.endswith(")") and balanced(t[1:-1]):
        t = t[1:-1].strip()
    t = re.sub(r"^-\s+", "-", t)
    m = NUM_RE.match(t)
    if not m:
        return None
    return m.group("neg") or "", m.group("num"), m.group("suf")


def balanced(s):
    d = 0
    for c in s:
        if c == "(":
            d += 1
        elif c == ")":
            d -= 1
            if d < 0:
                return False
    return d == 0


def is_float_text(num):
    return not num.lower().startswith("0x") and ("." in num or "e" in num.lower())


def number_value(num, neg=""):
    """Python value of a literal without suffix: int or float."""
    if num.lower().startswith("0x"):
        v = int(num, 16)
    elif is_float_text(num):
        v = float(num)
    elif len(num) > 1 and num.startswith("0"):
        v = int(num, 8)
    else:
        v = int(num)
    return -v if neg else v


def literal_type(suffix, is_float, airborne):
    """Project or C type of a literal with this suffix."""
    s = suffix.lower()
    if is_float:
        if s == "f":
            return "azos_f32" if airborne else "float"
        return "azos_f64" if airborne else "double"
    table = {"": ("azos_s32", "int"), "u": ("azos_u32", "unsigned"), "l": (None, "long"),
             "ul": (None, "unsigned long"), "lu": (None, "unsigned long"),
             "ll": ("azos_s64", "long long"), "ull": ("azos_u64", "unsigned long long"),
             "llu": ("azos_u64", "unsigned long long")}
    a, c = table.get(s, (None, None))
    return a if airborne else c


def emit_literal(value, t):
    """C text of a plain-number value of type t (the suffix comes from the type)."""
    sp = split_number(value)
    if sp is None:
        return None
    neg, num, suf = sp
    if t in INT_TYPES:
        out = num + INT_TYPES[t][2]
    elif t in FLOAT_TYPES:
        if not is_float_text(num):
            num = num + ".0"
        out = num + FLOAT_TYPES[t][0]
    else:
        return None
    return "(-%s)" % out if neg else out


def c_string_value(text):
    """Python string of a C string literal (simple escapes)."""
    body = text.strip()[1:-1]
    return bytes(body, "utf-8").decode("unicode_escape")


# =============================================================================================
# C constant-expression evaluator
# =============================================================================================

class EvalError(Exception):
    pass


TOKEN_RE = re.compile(
    r"\s*(?:(?P<num>0[xX][0-9A-Fa-f]+[uUlL]*|(?:\d+\.\d*|\.\d+)(?:[eE][-+]?\d+)?[fFlL]?|"
    r"\d+[eE][-+]?\d+[fFlL]?|\d+[uUlL]*)(?![A-Za-z0-9_.])"
    r"|(?P<str>\"(?:[^\"\\]|\\.)*\")"
    r"|(?P<id>[A-Za-z_]\w*)"
    r"|(?P<op><<|>>|<=|>=|==|!=|&&|\|\||[-+*/%()<>?:~!&|^,{}]))")

CAST_TYPES = {
    "azos_u8": ("u", 8), "azos_u16": ("u", 16), "azos_u32": ("u", 32), "azos_u64": ("u", 64),
    "azos_s8": ("i", 8), "azos_s16": ("i", 16), "azos_s32": ("i", 32), "azos_s64": ("i", 64),
    "uint8_t": ("u", 8), "uint16_t": ("u", 16), "uint32_t": ("u", 32), "uint64_t": ("u", 64),
    "int8_t": ("i", 8), "int16_t": ("i", 16), "int32_t": ("i", 32), "int64_t": ("i", 64),
    "int": ("i", 32), "unsigned": ("u", 32), "long": ("i", 32), "size_t": ("u", 64),
    "azos_size": ("u", 64), "char": ("i", 8), "azos_char": ("i", 8), "short": ("i", 16),
    "float": ("f", 32), "double": ("f", 64), "azos_f32": ("f", 32), "azos_f64": ("f", 64),
    "azos_bool": ("u", 8), "bool": ("u", 8),
}


def f32(x):
    try:
        return struct.unpack("<f", struct.pack("<f", x))[0]
    except (OverflowError, struct.error):
        return x


class Val(object):
    """A value with its C kind: 'i' (signed), 'u' (unsigned), 'f' (float), 'd' (double)."""

    __slots__ = ("v", "k", "bits")

    def __init__(self, v, k, bits=32):
        self.v, self.k, self.bits = v, k, bits

    def num(self):
        return self.v


def wrap_int(v, k, bits):
    if k == "u":
        return v & ((1 << bits) - 1)
    m = 1 << bits
    v &= m - 1
    return v - m if v >= (m >> 1) else v


def lit_val(tok):
    m = re.match(r"^(0[xX][0-9A-Fa-f]+|(?:\d+\.\d*|\.\d+)(?:[eE][-+]?\d+)?|\d+[eE][-+]?\d+|\d+)"
                 r"([uUlLfF]*)$", tok)
    num, suf = m.group(1), m.group(2).lower()
    if is_float_text(num):
        if "f" in suf:
            return Val(f32(float(num)), "f")
        return Val(float(num), "d")
    v = number_value(num)
    bits = 64 if "ll" in suf else 32
    if "u" in suf or (num.lower().startswith("0x") and v > 0x7FFFFFFF and bits == 32):
        return Val(v, "u", 64 if v > 0xFFFFFFFF else bits)
    if v > 0x7FFFFFFF:
        bits = 64
    return Val(v, "i", bits)


def arith(a, b):
    """Usual arithmetic conversions: result kind and bits."""
    if a.k == "d" or b.k == "d":
        return "d", 64
    if a.k == "f" or b.k == "f":
        return "f", 32
    bits = max(a.bits, b.bits)
    if a.k == "u" or b.k == "u":
        return "u", bits
    return "i", bits


class Evaluator(object):
    """Evaluate C constant expressions with a table of object-like and function-like macros."""

    def __init__(self):
        self.macros = {}       # name -> (params or None, body)

    def define(self, name, params, body):
        self.macros[name] = (params, body)

    def value(self, expr):
        return self._eval(expr, 0)

    def _eval(self, expr, depth):
        if depth > 40:
            raise EvalError("macro nesting too deep")
        toks = self.tokens(expr)
        toks = self.expand(toks, depth)
        p = _Parser(toks)
        v = p.parse()
        return v

    @staticmethod
    def tokens(expr):
        toks, pos = [], 0
        expr = expr.strip()
        while pos < len(expr):
            m = TOKEN_RE.match(expr, pos)
            if not m or m.end() == pos:
                if expr[pos:].strip() == "":
                    break
                raise EvalError("cannot read '%s'" % expr[pos:pos + 20])
            for kind in ("num", "str", "id", "op"):
                if m.group(kind) is not None:
                    toks.append((kind, m.group(kind)))
                    break
            pos = m.end()
        return toks

    def expand(self, toks, depth):
        out = []
        i = 0
        while i < len(toks):
            kind, t = toks[i]
            if kind == "id" and t in self.macros and t not in CAST_TYPES:
                params, body = self.macros[t]
                if params is None:
                    out.append(("val", self._eval(body, depth + 1)))
                    i += 1
                    continue
                if i + 1 < len(toks) and toks[i + 1] == ("op", "("):
                    args, j = self.call_args(toks, i + 2)
                    if len(args) != len(params):
                        raise EvalError("%s takes %d arguments" % (t, len(params)))
                    text = body
                    for p, a in zip(params, args):
                        text = re.sub(r"\b%s\b" % re.escape(p), "(" + a + ")", text)
                    out.append(("val", self._eval(text, depth + 1)))
                    i = j
                    continue
            out.append((kind, t))
            i += 1
        return out

    @staticmethod
    def call_args(toks, i):
        args, cur, depth = [], [], 0
        while i < len(toks):
            kind, t = toks[i]
            if t == "(" and kind == "op":
                depth += 1
            elif t == ")" and kind == "op":
                if depth == 0:
                    args.append(" ".join(x[1] for x in cur))
                    return args, i + 1
                depth -= 1
            elif t == "," and kind == "op" and depth == 0:
                args.append(" ".join(x[1] for x in cur))
                cur = []
                i += 1
                continue
            cur.append((kind, t if kind != "val" else repr(t)))
            i += 1
        raise EvalError("unbalanced macro call")


PREC = [("||",), ("&&",), ("|",), ("^",), ("&",), ("==", "!="), ("<", ">", "<=", ">="),
        ("<<", ">>"), ("+", "-"), ("*", "/", "%")]


class _Parser(object):
    def __init__(self, toks):
        self.toks = toks
        self.i = 0

    def peek(self):
        return self.toks[self.i] if self.i < len(self.toks) else (None, None)

    def take(self, t=None):
        tok = self.peek()
        if t is not None and tok[1] != t:
            raise EvalError("expected '%s'" % t)
        self.i += 1
        return tok

    def parse(self):
        v = self.cond()
        if self.i != len(self.toks):
            raise EvalError("unexpected '%s'" % str(self.peek()[1]))
        return v

    def cond(self):
        c = self.binary(0)
        if self.peek() == ("op", "?"):
            self.take()
            a = self.cond()
            self.take(":")
            b = self.cond()
            return a if c.v else b
        return c

    def binary(self, level):
        if level == len(PREC):
            return self.unary()
        a = self.binary(level + 1)
        while self.peek()[0] == "op" and self.peek()[1] in PREC[level]:
            op = self.take()[1]
            b = self.binary(level + 1)
            a = self.apply(op, a, b)
        return a

    @staticmethod
    def apply(op, a, b):
        if op in ("&&", "||"):
            r = (bool(a.v) and bool(b.v)) if op == "&&" else (bool(a.v) or bool(b.v))
            return Val(int(r), "i")
        if op in ("==", "!=", "<", ">", "<=", ">="):
            k, bits = arith(a, b)
            x, y = a.v, b.v
            if k == "u":
                x, y = wrap_int(int(x), "u", bits), wrap_int(int(y), "u", bits)
            r = {"==": x == y, "!=": x != y, "<": x < y, ">": x > y, "<=": x <= y,
                 ">=": x >= y}[op]
            return Val(int(r), "i")
        k, bits = arith(a, b)
        if op in ("<<", ">>"):
            if a.k in "fd" or b.k in "fd":
                raise EvalError("shift of a floating value")
            k, bits = a.k, a.bits
            r = a.v << b.v if op == "<<" else a.v >> b.v
            return Val(wrap_int(r, k, bits), k, bits)
        if op in ("&", "|", "^", "%") and k in "fd":
            raise EvalError("'%s' on a floating value" % op)
        x, y = a.v, b.v
        if k in "fd":
            x, y = float(x), float(y)
            if op == "+":
                r = x + y
            elif op == "-":
                r = x - y
            elif op == "*":
                r = x * y
            else:
                if y == 0.0:
                    raise EvalError("division by zero")
                r = x / y
            return Val(f32(r) if k == "f" else r, k)
        x, y = wrap_int(int(x), k, bits), wrap_int(int(y), k, bits)
        if op == "+":
            r = x + y
        elif op == "-":
            r = x - y
        elif op == "*":
            r = x * y
        elif op == "/":
            if y == 0:
                raise EvalError("division by zero")
            r = abs(x) // abs(y) * (1 if (x >= 0) == (y >= 0) else -1)
        elif op == "%":
            if y == 0:
                raise EvalError("division by zero")
            r = x - y * (abs(x) // abs(y) * (1 if (x >= 0) == (y >= 0) else -1))
        elif op == "&":
            r = x & y
        elif op == "|":
            r = x | y
        else:
            r = x ^ y
        return Val(wrap_int(r, k, bits), k, bits)

    def unary(self):
        kind, t = self.peek()
        if kind == "op" and t in ("-", "+", "~", "!"):
            self.take()
            v = self.unary()
            if t == "-":
                if v.k in "fd":
                    return Val(-v.v, v.k)
                return Val(wrap_int(-v.v, v.k, v.bits), v.k, v.bits)
            if t == "+":
                return v
            if t == "!":
                return Val(int(not v.v), "i")
            if v.k in "fd":
                raise EvalError("'~' on a floating value")
            return Val(wrap_int(~v.v, v.k, v.bits), v.k, v.bits)
        if kind == "op" and t == "(":
            nxt = self.toks[self.i + 1] if self.i + 1 < len(self.toks) else (None, None)
            nxt2 = self.toks[self.i + 2] if self.i + 2 < len(self.toks) else (None, None)
            if nxt[0] == "id" and nxt[1] in CAST_TYPES and nxt2 == ("op", ")"):
                self.i += 3
                v = self.unary()
                k, bits = CAST_TYPES[nxt[1]]
                if k == "f":
                    x = float(v.v)
                    return Val(f32(x) if bits == 32 else x, "f" if bits == 32 else "d")
                x = int(v.v) if v.k not in "fd" else int(v.v)   # truncation toward zero
                return Val(wrap_int(x, k, bits), k, bits)
            self.take()
            v = self.cond()
            self.take(")")
            return v
        if kind == "num":
            self.take()
            return lit_val(t)
        if kind == "val":
            self.take()
            return t
        if kind == "id":
            raise EvalError("unknown name %s" % t)
        raise EvalError("unexpected '%s'" % t)


DEFINE_RE = re.compile(r"^\s*#\s*define\s+([A-Za-z_]\w*)(\(([^)]*)\))?(.*)$")


def strip_c_comments(text):
    """Comments and nothing else replaced by spaces (newlines kept)."""
    out, i, n = [], 0, len(text)
    while i < n:
        c = text[i]
        if c == "/" and i + 1 < n and text[i + 1] == "/":
            j = text.find("\n", i)
            j = n if j < 0 else j
            out.append(" " * (j - i))
            i = j
        elif c == "/" and i + 1 < n and text[i + 1] == "*":
            j = text.find("*/", i + 2)
            j = n if j < 0 else j + 2
            out.append(re.sub(r"[^\n]", " ", text[i:j]))
            i = j
        elif c == '"' or c == "'":
            j = i + 1
            while j < n and text[j] != c and text[j] != "\n":
                j += 2 if text[j] == "\\" else 1
            out.append(text[i:j + 1])
            i = j + 1
        else:
            out.append(c)
            i += 1
    return "".join(out)


def scan_macros(text):
    """[(name, params or None, body)] of the #defines of a C file (comments removed)."""
    code = strip_c_comments(text)
    lines = code.split("\n")
    out = []
    i = 0
    while i < len(lines):
        line = lines[i]
        while line.rstrip().endswith("\\") and i + 1 < len(lines):
            line = line.rstrip()[:-1] + " " + lines[i + 1]
            i += 1
        m = DEFINE_RE.match(line)
        if m:
            params = None
            if m.group(2) is not None:
                params = [p.strip() for p in m.group(3).split(",") if p.strip()]
            out.append((m.group(1), params, " ".join(m.group(4).split())))
        i += 1
    return out


ENUM_RE = re.compile(r"\benum\b[^{;]*\{([^}]*)\}")


def scan_enums(text):
    """[(name, value expression)] of enumerators (implicit values counted)."""
    code = strip_c_comments(text)
    out = []
    for m in ENUM_RE.finditer(code):
        prev = None
        for part in m.group(1).split(","):
            part = part.strip()
            if not part:
                continue
            mm = re.match(r"^([A-Za-z_]\w*)\s*(?:=\s*(.+))?$", part, re.S)
            if not mm:
                break
            name, val = mm.group(1), mm.group(2)
            if val is None:
                val = "0" if prev is None else "(%s) + 1" % prev
            out.append((name, " ".join(val.split())))
            prev = name
    return out


CONTEXT_DIRS = ("kernel/include", "kernel/src", "hal/include", "hal/drivers", "hal/sitl",
                "ports/host", "apps/fcs/include", "sim", "sim/devices")


def context_evaluator(skip_generated=False, skip=()):
    """An evaluator that knows the macros and enumerators of the C headers (without the files
    in skip, and without every generated one when skip_generated is set)."""
    ev = Evaluator()
    for d in CONTEXT_DIRS:
        full = os.path.join(ROOT, d)
        if not os.path.isdir(full):
            continue
        for f in sorted(os.listdir(full)):
            if not f.endswith(".h") or "%s/%s" % (d, f) in skip:
                continue
            text = read_text("%s/%s" % (d, f))
            if skip_generated and is_generated(text):
                continue
            for name, val in scan_enums(text):
                ev.define(name, None, val)
            for name, params, body in scan_macros(text):
                if body:
                    ev.define(name, params, body)
    return ev


def format_number(v):
    """Short text of an evaluated value for documents."""
    if isinstance(v, float):
        if v == int(v) and abs(v) < 1e15:
            return "%.1f" % v
        return "%.7g" % v
    return str(v)


# =============================================================================================
# Generated files
# =============================================================================================

def c_comment_lines(text, width=100, indent=" * "):
    """Prose wrapped into comment lines; blank-line paragraphs kept."""
    out = []
    for para in re.split(r"\n\s*\n", text.strip()):
        out.extend(wrap_words(" ".join(para.split()), width, indent, indent))
        out.append(indent.rstrip())
    if out:
        out.pop()
    return out


def doc_lines(text, indent=" * "):
    """Verbatim multi-line text as comment lines (lists and tables kept)."""
    return [(indent + l).rstrip() for l in text.split("\n")]


def define_lines(name, value, width=100):
    """'#define NAME value', continued with backslashes when it is longer than width."""
    one = "#define %s %s" % (name, value)
    if len(one) <= width or not value.startswith("{"):
        return [one]
    inner = value.strip()[1:-1].strip()
    items = split_top(inner, ",")
    head = "#define %s { " % name
    pad = " " * len(head)
    lines, cur = [], head
    for k, it in enumerate(items):
        piece = it.strip() + ("," if k + 1 < len(items) else " }")
        if cur not in (head, pad) and len(cur) + len(piece) + 3 > width:
            lines.append(cur.rstrip() + " \\")
            cur = pad
        cur += piece + " "
    lines.append(cur.rstrip())
    return lines


def split_top(s, sep):
    """Split at sep outside parentheses and braces."""
    out, depth, cur = [], 0, ""
    for c in s:
        if c in "({[":
            depth += 1
        elif c in ")}]":
            depth -= 1
        if c == sep and depth == 0:
            out.append(cur)
            cur = ""
        else:
            cur += c
    if cur.strip():
        out.append(cur)
    return out


def group_comment(title, width=100):
    head = "/* ---- %s " % title
    return head + "-" * max(4, width - len(head) - 3) + " */"


MD_BEGIN = "<!-- BEGIN GENERATED: %s (%s; edits here are overwritten) -->"
MD_END = "<!-- END GENERATED: %s -->"


def replace_generated(text, ident, tool, body_lines):
    """Replace the text between the markers of one generated block (append when missing)."""
    begin = MD_BEGIN % (ident, tool)
    end = MD_END % ident
    block = begin + "\n\n" + "\n".join(body_lines).rstrip() + "\n\n" + end
    pat = re.compile(r"<!-- BEGIN GENERATED: %s \([^)]*\)[^\n]*-->.*?<!-- END GENERATED: %s -->"
                     % (re.escape(ident), re.escape(ident)), re.S)
    if pat.search(text):
        return pat.sub(lambda m: block, text, count=1)
    return text.rstrip("\n") + "\n\n" + block + "\n"


def md_cell(s):
    s = " ".join(str(s).split())
    return s.replace("\\", "\\\\").replace("|", "\\|").replace("<", "&lt;").replace("*", "\\*")


def md_code(s):
    s = " ".join(str(s).split())
    if not s:
        return ""
    s = s.replace("|", "\\|")
    return "`` %s ``" % s if "`" in s else "`%s`" % s


def md_table(header, rows):
    out = ["| " + " | ".join(header) + " |", "|" + "|".join(["---"] * len(header)) + "|"]
    for r in rows:
        out.append("| " + " | ".join(r) + " |")
    return out


def sync_file(path, text, check, changed):
    """Write a generated file, or in check mode record that it differs."""
    full = os.path.join(ROOT, path)
    old = None
    if os.path.exists(full):
        old = read_text(path)
    if old == text:
        return
    changed.append(path)
    if not check:
        write_text(path, text)


SOURCE_DIRS = ("kernel", "ports", "hal", "apps", "sim", "tests")


def source_texts(dirs=SOURCE_DIRS, exts=(".c", ".h")):
    """{path: text} of the C sources (comments removed) under the given directories."""
    out = OrderedDict()
    for d in dirs:
        for base, subdirs, files in os.walk(os.path.join(ROOT, d)):
            subdirs.sort()
            for f in sorted(files):
                if f.endswith(exts):
                    p = rel(os.path.join(base, f))
                    out[p] = strip_c_comments(read_text(p))
    return out
