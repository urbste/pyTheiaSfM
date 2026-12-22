"""Runs the Python code blocks of README.md so that they cannot rot.

The blocks run in order in one namespace, as the README says. A block after a
``<!-- needs-data -->`` comment needs a download and is only compiled.
"""
import re
from pathlib import Path

import pytest

README = Path(__file__).resolve().parents[1] / "README.md"
NEEDS_DATA = "<!-- needs-data -->"
BLOCK = re.compile(
    r"^(?P<marker><!-- needs-data -->\n)?```python\n(?P<code>.*?)^```$",
    re.MULTILINE | re.DOTALL)


def _blocks():
    text = README.read_text(encoding="utf-8")
    for match in BLOCK.finditer(text):
        line = text.count("\n", 0, match.start("code")) + 1
        # Pad so that tracebacks point at the line in README.md.
        yield "\n" * (line - 1) + match["code"], match["marker"] is not None


def test_every_python_block_is_found():
    text = README.read_text(encoding="utf-8")
    fences = re.findall(r"^\s*```\s*(?:python|py)\b", text, re.MULTILINE | re.I)
    assert len(fences) == len(list(_blocks())) > 0
    assert text.count(NEEDS_DATA) == sum(data for _, data in _blocks())


def test_readme_examples_run(tmp_path, monkeypatch):
    pt = pytest.importorskip("pytheia")
    monkeypatch.chdir(tmp_path)
    namespace = {}
    try:
        for code, needs_data in _blocks():
            compiled = compile(code, str(README), "exec")
            if not needs_data:
                exec(compiled, namespace)
    finally:
        pt.solvers.ClearDefaultRandomSeed()
    assert len(namespace["summary"].estimated_views) == 8
    assert namespace["position_error_mm"](namespace["recon"]) < 10
    assert namespace["result"].success
    for name in ("transforms.json", "points.ply", "scene.recon",
                 "colmap/points3D.bin"):
        assert (tmp_path / name).stat().st_size > 0
