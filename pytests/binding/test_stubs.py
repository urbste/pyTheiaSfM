"""Checks the stubs which the build generates for the extension.

A signature which stubgen cannot infer belongs in src/pytheia/stubs.pat, or in
an nb::sig next to the binding.
"""

import ast
import re
from pathlib import Path

import pytest
import pytheia as pt

_STUBS = Path(pt.pytheia.__file__).parent / "pytheia"

pytestmark = pytest.mark.skipif(
    not _STUBS.is_dir(), reason="built without stubs (GENERATE_STUBS=0)"
)


def _stub_files():
    return sorted(_STUBS.rglob("*.pyi"))


def _annotations(tree):
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            args = node.args
            for arg in args.posonlyargs + args.args + args.kwonlyargs:
                yield node.name, arg.annotation
            yield node.name, node.returns
        elif isinstance(node, ast.AnnAssign):
            yield ast.unparse(node.target), node.annotation


def test_every_submodule_has_a_stub():
    modules = {p.relative_to(_STUBS).as_posix() for p in _stub_files()}
    assert modules >= {
        "__init__.pyi",
        "io.pyi",
        "matching.pyi",
        "math/__init__.pyi",
        "math/Sophus.pyi",
        "mvs.pyi",
        "sfm.pyi",
        "solvers.pyi",
    }


@pytest.mark.parametrize("path", _stub_files(), ids=lambda p: p.stem)
def test_no_untyped_signatures(path):
    tree = ast.parse(path.read_text())
    bad = []
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef) and (
            node.args.vararg or node.args.kwarg
        ):
            bad.append(f"{node.name}: *args/**kwargs")
    for name, annotation in _annotations(tree):
        if annotation is None:
            continue
        text = ast.unparse(annotation)
        # "::" is the C++ name of a type which is not bound.
        if re.search(r"\bAny\b|\bIncomplete\b|::", text):
            bad.append(f"{name}: {text}")
    assert not bad
