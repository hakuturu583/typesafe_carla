"""One-shot migration: the Codon library (codon/typesafe_carla) to Python.

    python -m tools.codon_to_python <out dir>

Rewrites each module text-wise, so its comments and docstrings stay: Codon's
machine types become Python's, `Ptr[T](n)` a ctypes array, `cobj` an address,
`Static[Exception]` an exception class, `compile_error` a TypeError, a class's
annotated fields its `__slots__`. Whatever it does not handle is left as is
under a `# TRANSPILE:` marker naming the construct; the migration resolves
every marker by hand (the markers are counted at the end).

This tool is not part of the build: it ran once, for the migration commit,
and was then removed. The Python it wrote is maintained by hand.
"""

from __future__ import annotations

import re
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SRC = ROOT / "codon" / "typesafe_carla"

_CTYPE = {
    "int": "c_size_t", "i32": "c_int32", "u32": "c_uint32", "u64": "c_uint64", "i64": "c_int64",
    "u16": "c_uint16", "u8": "c_uint8", "byte": "c_uint8", "float": "c_double", "float32": "c_float",
    "cobj": "c_void_p", "bool": "c_bool",
}
_INTS = r"(?:i8|i16|i32|i64|u8|u16|u32|u64|byte)"
_MARK = "# TRANSPILE:"


def ctype(t: str) -> str:
    return _CTYPE.get(t, t)


def rewrite_line(line: str, marks: Counter) -> str:
    code, sep, comment = _split_comment(line)
    s = code
    # Ptr[T](n) / Ptr[T]() -> ctypes arrays / NULL
    s = re.sub(r"Ptr\[(\w+)\]\(\)", "None", s)
    s = re.sub(r"Ptr\[(\w+)\]\(([^()]*(?:\([^()]*\)[^()]*)*)\)", lambda m: f"({ctype(m[1])} * ({m[2]}))()", s)
    s = re.sub(r"__ptr__\((\w+)\)", r"byref(\1)", s)
    # str arguments: `s.ptr, len(s)` -> the UTF-8 bytes and their length
    s = re.sub(r"\b([\w.\[\]]+)\.ptr, len\(\1\)", r"*_cstr(\1)", s)
    s = re.sub(r"\b([\w.\[\]]+)\.ptr, \1\.len\b", r"*_cstr(\1)", s)
    # typed ints and float32
    s = re.sub(rf"\b{_INTS}\(", "int(", s)
    s = re.sub(r"\bfloat\(float32\(", "_f32((", s)
    s = re.sub(r"\bfloat32\(", "_f32(", s)
    s = re.sub(rf"(?<=[\[:,] ){_INTS}\b|(?<=-> ){_INTS}\b|(?<=\[){_INTS}\b", "int", s)
    s = re.sub(r"(?<=[\[:,] )float32\b|(?<=-> )float32\b|(?<=\[)float32\b", "float", s)
    s = re.sub(r"\bcobj\(\)", "None", s)
    s = re.sub(r"(?<=[\[:,] )cobj\b|(?<=-> )cobj\b|(?<=\[)cobj\b", "_cobj", s)
    s = re.sub(r"\bLiteral\[str\]", "str", s)
    # containers
    s = re.sub(r"\bList\[[^\]]+\]\([^)]*\)", "[]", s)
    s = re.sub(r"\bDict\[[^\]]+\]\(\)", "{}", s)
    s = re.sub(r"\bSet\[[^\]]+\]\(\)", "set()", s)
    s = re.sub(r"\bList\[", "list[", s)
    s = re.sub(r"\bDict\[", "dict[", s)
    s = re.sub(r"\bSet\[", "set[", s)
    s = re.sub(r"\bTuple\[", "tuple[", s)
    s = re.sub(r"\bGenerator\[", "Iterator[", s)
    # None checks
    s = re.sub(r"isinstance\(([\w.]+), Optional\[NoneType\]\)", r"(\1 is None)", s)
    s = re.sub(r"isinstance\(([\w.]+), NoneType\)", r"(\1 is None)", s)
    s = re.sub(r"\bNoneType\b", "None", s)
    s = s.replace("compile_error(", "raise TypeError(")
    s = s.replace("(Static[Exception])", "(Exception)")
    s = re.sub(r"super\(\).__init__\(\"\w+\", ", "super().__init__(", s)
    for construct, pattern in [
        ("static.vars", r"static\.vars\("), ("Static[]", r"\bStatic\["), ("unwrap", r"\bunwrap\("),
        ("hasattr", r"\bhasattr\("), ("generic", r"\w+: type\b"), ("Function[]", r"\bFunction\["),
        ("__raw__", r"__raw__"), ("register_finalizer", r"register_finalizer"),
        ("str.from_ptr", r"str\.from_ptr|\bstr\(\w+(?:\.\w+)*, "), ("memcpy", r"memcpy"),
        ("Ptr[] annotation", r"\bPtr\["), (".ptr", r"(?<!_h)\.ptr\b"), ("isinstance", r"\bisinstance\("),
        ("@extend", r"^\s*@extend"), ("@tuple", r"^\s*@tuple"), ("float32", r"\bfloat32\b"),
    ]:
        if re.search(pattern, s):
            marks[construct] += 1
            comment = (comment + " " if comment else "# ") + f"TRANSPILE: {construct}"
            sep = "  " if not sep else sep
    return s + (sep + comment.lstrip() if comment else "")


def _split_comment(line: str) -> tuple[str, str, str]:
    """(code, separator, comment) of a line, the comment outside strings."""
    q: str | None = None
    i = 0
    while i < len(line):
        c = line[i]
        if q:
            if c == "\\":
                i += 2
                continue
            if line.startswith(q, i):
                i += len(q)
                q = None
                continue
        elif line.startswith(('"""', "'''"), i):
            q = line[i:i + 3]
            i += 3
            continue
        elif c in "\"'":
            q = c
        elif c == "#":
            code = line[:i]
            stripped = code.rstrip()
            return stripped, code[len(stripped):], line[i:]
        i += 1
    return line, "", ""


def convert(text: str, module: str, marks: Counter) -> str:
    lines = text.splitlines()
    out: list[str] = []
    in_doc = False
    class_stack: list[tuple[int, str, set[str], list[int], list[str]]] = []
    for raw in lines:
        stripped = raw.strip()
        if stripped.count('"""') == 1:
            in_doc = not in_doc
            out.append(raw)
            continue
        if in_doc:
            out.append(raw)
            continue
        if stripped.startswith("from C import") or stripped.startswith("import internal") \
                or stripped.startswith("from internal"):
            continue
        indent = len(raw) - len(raw.lstrip())
        while class_stack and stripped and indent <= class_stack[-1][0] and not stripped.startswith("#"):
            _close_class(out, class_stack.pop())
        m = re.match(r"(\s*)class (\w+)(\[[^\]]*\])?(\(.*\))?:", raw)
        if m:
            if m[3]:
                marks["class generics"] += 1
            line = rewrite_line(raw.replace(m[3] or "\0", ""), marks)
            out.append(line + (f"  {_MARK} class generics {m[3]}" if m[3] else ""))
            class_stack.append((indent, m[2], set(), [len(out)], []))
            continue
        if class_stack:
            cls = class_stack[-1]
            body_indent = cls[0] + 4
            dm = re.match(r"\s*def (\w+)\(", raw)
            if dm and indent == body_indent:
                if dm[1] in cls[2] and not out[-1].strip().endswith(".setter"):
                    marks["overload"] += 1
                    out.append(" " * indent + f"{_MARK} overload of {dm[1]}")
                cls[2].add(dm[1])
            fm = re.match(r"\s*(\w+): ([^=]+)$", _split_comment(raw)[0])
            if fm and indent == body_indent and not dm:
                cls[4].append(fm[1])
                cls[3][0] = len(out) + 1
        out.append(rewrite_line(raw, marks))
    while class_stack:
        _close_class(out, class_stack.pop())
    head = ('from __future__ import annotations\n\n'
            'from ctypes import byref, c_bool, c_double, c_float, c_int32, c_int64, c_size_t, '
            'c_uint8, c_uint16, c_uint32, c_uint64, c_void_p  # noqa: F401\n'
            'from typing import Optional  # noqa: F401\n\n'
            'from ._rt import _cobj, _cstr, _f32  # noqa: F401\n')
    body = "\n".join(out) + "\n"
    # after the module's leading comments / docstring
    idx = 0
    body_lines = body.splitlines(True)
    while idx < len(body_lines) and (body_lines[idx].startswith("#") or not body_lines[idx].strip()):
        idx += 1
    return "".join(body_lines[:idx]) + ("\n" if idx else "") + head + "\n" + "".join(body_lines[idx:])


def _close_class(out: list[str], cls: tuple[int, str, set[str], list[int], list[str]]) -> None:
    indent, _name, _defs, pos, fields = cls
    if fields:
        out.insert(pos[0], " " * (indent + 4) + f"__slots__ = {tuple(fields)!r}")


def main(argv: list[str]) -> int:
    out_dir = Path(argv[0])
    out_dir.mkdir(parents=True, exist_ok=True)
    total: Counter = Counter()
    for src in sorted(SRC.glob("*.codon")):
        marks: Counter = Counter()
        text = convert(src.read_text(), src.stem, marks)
        (out_dir / f"{src.stem}.py").write_text(text)
        total += marks
        if marks:
            print(f"{src.stem}: {dict(marks)}")
    print(f"markers: {sum(total.values())} {dict(total)}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
