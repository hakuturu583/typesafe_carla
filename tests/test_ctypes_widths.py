"""The typed package passes ctypes buffers whose element type is the C one.

On x86_64 and aarch64 Linux several ctypes names are one type: `c_size_t`,
`c_ulong` and `c_uint64` are all `c_ulong`, so passing a `c_uint64` array
where a function takes `size_t *` works natively. In Pyodide (wasm32)
`size_t` and `long` are 32 bits: there `c_size_t` is `c_uint` and `c_uint64`
is `c_ulonglong`, and ctypes rejects the call (or, through a `c_void_p`
parameter, the C side writes half of the buffer). This test reads the
declarations `_ffi_c.py` generates from ffi.h and every `tsc_*` call in the
package, and requires each buffer a call passes for a pointer parameter to
have the declared element type, under wasm32's widths.
"""

from __future__ import annotations

import ast
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1] / "python/typesafe_carla/carla"

# ctypes names that are the same type on every platform the package runs on.
_SAME = {
    "c_int": "c_int32",
    "c_uint": "c_uint32",
    "c_longlong": "c_int64",
    "c_ulonglong": "c_uint64",
    "c_byte": "c_int8",
    "c_ubyte": "c_uint8",
    "c_short": "c_int16",
    "c_ushort": "c_uint16",
}
# Types whose width differs between LP64 Linux and wasm32: they must match by name.
_WIDTH_DEPENDENT = {"c_size_t", "c_ssize_t", "c_long", "c_ulong", "c_void_p"}
_INTEGERS = {"c_int8", "c_uint8", "c_int16", "c_uint16", "c_int32", "c_uint32", "c_int64", "c_uint64"}


def _norm(name: str) -> str:
    return _SAME.get(name, name)


def _declarations() -> dict[str, list[str]]:
    """tsc_* name -> its argtypes, as source text."""
    tree = ast.parse((PKG / "_ffi_c.py").read_text())
    out: dict[str, list[str]] = {}
    for node in ast.walk(tree):
        if (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Name)
            and node.func.id == "_fn"
            and len(node.args) == 3
            and isinstance(node.args[0], ast.Constant)
            and isinstance(node.args[2], ast.List)
        ):
            out[str(node.args[0].value)] = [ast.unparse(a) for a in node.args[2].elts]
    return out


def _buffer_type(value: ast.expr) -> str | None:
    """The element type of `(c_T * n)()`, `c_T()` or `array(c_T, ...)`."""
    if isinstance(value, ast.Call):
        f = value.func
        if isinstance(f, ast.BinOp) and isinstance(f.op, ast.Mult) and isinstance(f.left, ast.Name):
            return f.left.id
        if isinstance(f, ast.Name) and f.id.startswith("c_") and not value.args:
            return f.id
        if isinstance(f, ast.Name) and f.id == "array" and value.args and isinstance(value.args[0], ast.Name):
            return value.args[0].id
    return None


def _buffers_passed(fn: ast.FunctionDef | ast.AsyncFunctionDef, callee: str) -> list[tuple[int, int, str]]:
    """(line, argument index, element type) of each local buffer `fn` passes,
    directly or by byref, to a call of the name `callee`."""
    local: dict[str, str] = {}
    for node in ast.walk(fn):
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            t = _buffer_type(node.value)
            if t is not None:
                local[node.targets[0].id] = t
    out = []
    for node in ast.walk(fn):
        if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == callee):
            continue
        for i, arg in enumerate(node.args):
            if isinstance(arg, ast.Call) and isinstance(arg.func, ast.Name) and arg.func.id == "byref":
                arg = arg.args[0]
            if isinstance(arg, ast.Name) and arg.id in local:
                out.append((node.lineno, i, local[arg.id]))
    return out


def _call_sites() -> list[tuple[str, int, str, int, str]]:
    """(file, line, function, argument index, buffer element type) of every
    local ctypes buffer passed to a tsc_* function: directly, or through a
    helper that takes the function as a parameter (`_read_buffer(tsc_..., ...)`)."""
    sites = []
    for path in sorted(PKG.glob("*.py")):
        if path.name == "_ffi_c.py":
            continue
        tree = ast.parse(path.read_text())
        functions = [f for f in ast.walk(tree) if isinstance(f, (ast.FunctionDef, ast.AsyncFunctionDef))]
        # Helpers: function name -> {parameter index -> buffers passed to that parameter}.
        helpers: dict[str, dict[int, list[tuple[int, int, str]]]] = {}
        for fn in functions:
            for k, param in enumerate(fn.args.args):
                passed = _buffers_passed(fn, param.arg)
                if passed:
                    helpers.setdefault(fn.name, {})[k] = passed
        for fn in functions:
            names = {
                n.func.id for n in ast.walk(fn) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)
            }
            for callee in sorted(n for n in names if n.startswith("tsc_")):
                for line, i, element in _buffers_passed(fn, callee):
                    sites.append((path.name, line, callee, i, element))
            for node in ast.walk(fn):
                if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Name)):
                    continue
                for k, passed in helpers.get(node.func.id, {}).items():
                    if k < len(node.args):
                        target = node.args[k]
                        if isinstance(target, ast.Name) and target.id.startswith("tsc_"):
                            for _, i, element in passed:
                                sites.append((path.name, node.lineno, target.id, i, element))
    return sites


def test_call_sites_are_found() -> None:
    # The scan must see the package's out-parameter idiom, or it checks nothing.
    assert len(_call_sites()) > 50


@pytest.mark.parametrize("site", _call_sites(), ids=lambda s: f"{s[0]}:{s[1]}:{s[2]}")
def test_buffer_matches_the_c_type(site: tuple[str, int, str, int, str]) -> None:
    path, line, name, index, element = site
    decls = _declarations()
    if name not in decls:
        pytest.skip(f"{name} is not declared by _fn (hand-written)")
    argtypes = decls[name]
    assert index < len(argtypes), f"{path}:{line}: {name} takes {len(argtypes)} arguments"
    declared = argtypes[index]
    if not declared.startswith("POINTER("):
        # A handle (c_void_p) or a value parameter: ctypes converts it.
        return
    target = declared[len("POINTER(") : -1]
    if (
        _norm(target) not in _INTEGERS | _WIDTH_DEPENDENT
        or _norm(element) not in _INTEGERS | _WIDTH_DEPENDENT
    ):
        return
    assert _norm(element) == _norm(target), (
        f"{path}:{line}: {name} argument {index} is {declared}, but the buffer holds {element}: "
        "the same type on LP64, a different width on wasm32"
    )
