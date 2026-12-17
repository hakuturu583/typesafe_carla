"""Generates the ctypes declarations of the C ABI from its header.

    python -m tools.ffi_ctypes            # writes python/typesafe_carla/carla/_ffi_c.py
    python -m tools.ffi_ctypes --check    # fails if that file is not current

`native/include/typesafe_carla/ffi.h` is the source: every `TSC_API`
function, every struct and enum typedef, the function pointer typedefs and
the integer `#define`s. libclang (a dev dependency, as for tools/bindgen)
reads the header, so the declarations follow C's types exactly: `size_t` is
`c_size_t` (32-bit in Pyodide's wasm32), an `int64_t` is `c_int64`, an
anonymous union is a ctypes union.

The generated module is internal (`typesafe_carla.carla._ffi` builds on it):
the functions are untyped ctypes functions. Struct fields carry annotations,
so the library's code that reads them is checked.
"""

from __future__ import annotations

import argparse
import difflib
import sys
from pathlib import Path

from clang import cindex

ROOT = Path(__file__).resolve().parent.parent
HEADER = ROOT / "native" / "include" / "typesafe_carla" / "ffi.h"
OUT = ROOT / "python" / "typesafe_carla" / "carla" / "_ffi_c.py"

_FIXED = {
    "size_t": ("c_size_t", "int"),
    "ssize_t": ("c_ssize_t", "int"),
    "int8_t": ("c_int8", "int"),
    "int16_t": ("c_int16", "int"),
    "int32_t": ("c_int32", "int"),
    "int64_t": ("c_int64", "int"),
    "uint8_t": ("c_uint8", "int"),
    "uint16_t": ("c_uint16", "int"),
    "uint32_t": ("c_uint32", "int"),
    "uint64_t": ("c_uint64", "int"),
    "uintptr_t": ("c_size_t", "int"),
}
_KINDS = {
    cindex.TypeKind.BOOL: ("c_bool", "bool"),
    cindex.TypeKind.CHAR_S: ("c_char", "bytes"),
    # Plain `char` is unsigned on aarch64 (and signed on x86_64): the same
    # C type either way.
    cindex.TypeKind.CHAR_U: ("c_char", "bytes"),
    cindex.TypeKind.SCHAR: ("c_byte", "int"),
    cindex.TypeKind.UCHAR: ("c_ubyte", "int"),
    cindex.TypeKind.SHORT: ("c_short", "int"),
    cindex.TypeKind.USHORT: ("c_ushort", "int"),
    cindex.TypeKind.INT: ("c_int", "int"),
    cindex.TypeKind.UINT: ("c_uint", "int"),
    cindex.TypeKind.LONG: ("c_long", "int"),
    cindex.TypeKind.ULONG: ("c_ulong", "int"),
    cindex.TypeKind.LONGLONG: ("c_longlong", "int"),
    cindex.TypeKind.ULONGLONG: ("c_ulonglong", "int"),
    cindex.TypeKind.FLOAT: ("c_float", "float"),
    cindex.TypeKind.DOUBLE: ("c_double", "float"),
}


class Gen:
    def __init__(self, tu: cindex.TranslationUnit) -> None:
        self.tu = tu
        self.structs: dict[str, str] = {}  # typedef name -> emitted class
        self.order: list[str] = []
        self.aliases: list[str] = []
        self.funcptrs: dict[str, str] = {}
        self.anon = 0

    def _own(self, c: cindex.Cursor) -> bool:
        return c.location.file is not None and Path(c.location.file.name).resolve() == HEADER

    # --- types ------------------------------------------------------------

    def ct(self, t: cindex.Type, param: bool = False) -> tuple[str, str]:
        """(ctypes expression, Python annotation) of C type t."""
        spelling = t.spelling.replace("const ", "").replace("volatile ", "").strip()
        if spelling in _FIXED:
            return _FIXED[spelling]
        if t.kind == cindex.TypeKind.ELABORATED:
            return self.ct(t.get_named_type(), param)
        if t.kind == cindex.TypeKind.TYPEDEF:
            name = t.get_declaration().spelling
            if name in self.structs:
                return name, name
            if name in self.funcptrs:
                return name, "Any"
            under = t.get_declaration().underlying_typedef_type
            return self.ct(under, param)
        if t.kind in _KINDS:
            return _KINDS[t.kind]
        if t.kind == cindex.TypeKind.ENUM:
            return self.ct(t.get_declaration().enum_type, param)
        if t.kind == cindex.TypeKind.POINTER:
            p = t.get_pointee()
            pc = p.get_canonical()
            if pc.kind in (cindex.TypeKind.CHAR_S, cindex.TypeKind.CHAR_U, cindex.TypeKind.SCHAR):
                return ("c_char_p", "bytes | None") if param else ("c_void_p", "int | None")
            if pc.kind == cindex.TypeKind.VOID:
                return "c_void_p", "int | None"
            if pc.kind == cindex.TypeKind.FUNCTIONPROTO:
                return "c_void_p", "int | None"
            if pc.kind == cindex.TypeKind.RECORD and pc.get_declaration().is_definition() is False:
                return "c_void_p", "int | None"  # an opaque handle
            if pc.kind == cindex.TypeKind.RECORD:
                inner, ann = self.ct(p, param)
                if inner == "c_void_p":
                    return "c_void_p", "int | None"
                return f"POINTER({inner})", f"_Pointer[{ann}]"
            inner, ann = self.ct(p, param)
            if inner == "c_void_p":
                return "POINTER(c_void_p)", "_Pointer[c_void_p]"
            if inner.startswith("POINTER("):
                return f"POINTER({inner})", "Any"
            return f"POINTER({inner})", f"_Pointer[{inner}]"
        if t.kind == cindex.TypeKind.CONSTANTARRAY:
            inner, _ = self.ct(t.element_type, param)
            return f"({inner} * {t.element_count})", f"Array[{inner}]"
        if t.kind == cindex.TypeKind.RECORD:
            decl = t.get_declaration()
            if not decl.is_definition():
                return "c_void_p", "int | None"
            for name, cls in self.structs.items():
                if cls == decl.hash:  # pragma: no cover - typedef'd structs only
                    return name, name
            raise SystemExit(f"untypedef'd record {t.spelling}")
        raise SystemExit(f"unsupported C type {t.spelling} ({t.kind})")

    # --- declarations -----------------------------------------------------

    def record(self, name: str, decl: cindex.Cursor, union: bool = False) -> list[str]:
        """Lines declaring a Structure (or Union) `name` from record `decl`."""
        base = "Union" if union else "Structure"
        fields: list[tuple[str, str, str]] = []
        anonymous: list[str] = []
        nested: list[str] = []
        for f in decl.get_children():
            anonymous_record = (f.kind in (cindex.CursorKind.UNION_DECL, cindex.CursorKind.STRUCT_DECL)
                                and f.is_anonymous())
            if f.kind != cindex.CursorKind.FIELD_DECL and not anonymous_record:
                continue
            ft = f.type.get_canonical()
            if anonymous_record:
                self.anon += 1
                inner = f"_{name}_u{self.anon}"
                rd = f
                nested += self.record(inner, rd, union=rd.kind == cindex.CursorKind.UNION_DECL)
                fname = f"_u{self.anon}"
                fields.append((fname, inner, inner))
                anonymous.append(fname)
                for g in rd.get_children():
                    if g.kind == cindex.CursorKind.FIELD_DECL:
                        fields.append(("#ann", g.spelling, self.ct(g.type)[1]))
                continue
            c, ann = self.ct(f.type)
            fields.append((f.spelling, c, ann))
        lines = nested + [f"class {name}({base}):"]
        for fname, c, ann in fields:
            if fname == "#ann":
                lines.append(f"    {c}: {ann}")
            elif fname not in anonymous:
                lines.append(f"    {fname}: {ann}")
        if anonymous:
            lines.append(f"    _anonymous_ = {tuple(anonymous)!r}")
        lines.append("    _fields_ = [")
        for fname, c, _ in fields:
            if fname != "#ann":
                lines.append(f"        ({fname!r}, {c}),")
        lines.append("    ]")
        self.structs[name] = name
        return lines + ["", ""]

    def run(self) -> str:
        consts: list[str] = []
        types: list[str] = []
        funcs: list[str] = []
        cursors = [c for c in self.tu.cursor.get_children() if self._own(c)]
        for c in cursors:
            if c.kind == cindex.CursorKind.MACRO_DEFINITION and c.spelling.startswith("TSC_"):
                toks = [t.spelling for t in c.get_tokens()][1:]
                if len(toks) == 1 and toks[0].isdigit():
                    consts.append(f"{c.spelling} = {toks[0]}")
            elif c.kind == cindex.CursorKind.ENUM_DECL:
                for e in c.get_children():
                    consts.append(f"{e.spelling} = {e.enum_value}")
        for c in cursors:
            if c.kind != cindex.CursorKind.TYPEDEF_DECL:
                continue
            name = c.spelling
            under = c.underlying_typedef_type
            canon = under.get_canonical()
            if canon.kind == cindex.TypeKind.RECORD:
                decl = canon.get_declaration()
                if not decl.is_definition():
                    continue  # opaque handle: a c_void_p
                if under.kind == cindex.TypeKind.ELABORATED and under.get_named_type().kind == cindex.TypeKind.TYPEDEF:
                    types.append(f"{name} = {under.get_named_type().get_declaration().spelling}\n")
                    self.structs[name] = name
                    continue
                types += self.record(name, decl)
            elif canon.kind == cindex.TypeKind.POINTER and canon.get_pointee().kind == cindex.TypeKind.FUNCTIONPROTO:
                proto = under.get_pointee()
                while proto.kind not in (cindex.TypeKind.FUNCTIONPROTO,) and proto.get_canonical() != proto:
                    proto = proto.get_canonical() if proto.kind != cindex.TypeKind.UNEXPOSED else proto.get_canonical()
                    break
                if proto.kind != cindex.TypeKind.FUNCTIONPROTO:
                    proto = canon.get_pointee()
                res = "None" if proto.get_result().kind == cindex.TypeKind.VOID else self.ct(proto.get_result())[0]
                args = ", ".join(self.ct(a)[0] for a in proto.argument_types())
                types.append(f"{name} = CFUNCTYPE({res}{', ' if args else ''}{args})")
                self.funcptrs[name] = name
        for c in cursors:
            if c.kind != cindex.CursorKind.FUNCTION_DECL:
                continue
            res = "None" if c.result_type.kind == cindex.TypeKind.VOID else self.ct(c.result_type)[0]
            args = [self.ct(a.type, param=True)[0] for a in c.get_arguments()]
            funcs.append(f"{c.spelling} = _fn({c.spelling!r}, {res}, [{', '.join(args)}])")
        head = f'''"""ctypes declarations of the C ABI (native/include/typesafe_carla/ffi.h).

GENERATED by tools/ffi_ctypes.py from the header: do not edit. Regenerate with
`python -m tools.ffi_ctypes` (CI checks it is current).
"""

# ruff: noqa: E501
from __future__ import annotations

from ctypes import (CFUNCTYPE, POINTER, Array, Structure, Union, _Pointer, c_bool, c_byte, c_char,
                    c_char_p, c_double, c_float, c_int, c_int8, c_int16, c_int32, c_int64, c_long,
                    c_longlong, c_short, c_size_t, c_ssize_t, c_ubyte, c_uint, c_uint8, c_uint16,
                    c_uint32, c_uint64, c_ulong, c_ulonglong, c_ushort, c_void_p)
from typing import Any

from ._loader import function as _fn

_unused = (Array, _Pointer, Any, c_bool, c_byte, c_char, c_char_p, c_double, c_float, c_int, c_int8,
           c_int16, c_int32, c_int64, c_long, c_longlong, c_short, c_size_t, c_ssize_t, c_ubyte,
           c_uint, c_uint8, c_uint16, c_uint32, c_uint64, c_ulong, c_ulonglong, c_ushort, c_void_p,
           POINTER, CFUNCTYPE, Structure, Union)

# --- constants -----------------------------------------------------------------

'''
        body = "\n".join(consts) + "\n\n# --- types ---------------------------------------------------------------------\n\n\n"
        body += "\n".join(types) + "\n" + "\n".join(self.aliases) + "\n\n"
        body += "# --- functions -----------------------------------------------------------------\n\n"
        body += "\n".join(funcs) + "\n"
        return head + body


def generate() -> str:
    from tools.bindgen.clang import _resource_dir  # clang's stddef.h and stdint.h

    index = cindex.Index.create()
    tu = index.parse(str(HEADER), args=["-x", "c", "-std=c11", f"-I{HEADER.parent.parent}",
                                        "-resource-dir", _resource_dir()],
                     options=cindex.TranslationUnit.PARSE_DETAILED_PROCESSING_RECORD)
    errors = [d for d in tu.diagnostics if d.severity >= cindex.Diagnostic.Error]
    if errors:
        raise SystemExit("\n".join(str(d) for d in errors))
    return Gen(tu).run()


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--check", action="store_true", help="fail if the generated file is not current")
    a = ap.parse_args(argv)
    text = generate()
    if a.check:
        current = OUT.read_text() if OUT.is_file() else ""
        if current != text:
            sys.stdout.writelines(difflib.unified_diff(current.splitlines(True), text.splitlines(True),
                                                       str(OUT), "generated"))
            print(f"{OUT.relative_to(ROOT)} is stale: run `python -m tools.ffi_ctypes`", file=sys.stderr)
            return 1
        return 0
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
