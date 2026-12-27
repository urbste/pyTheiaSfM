#!/usr/bin/env python3
"""Checks or updates the committed stubs in src/pytheia/pytheia.

Stubs are generated with nanobind's stubgen from the importable extension, which
is the installed one, or the one in src/ with PYTHONPATH=src.

    python dev/stubs.py --check    # exit status 1 if they differ
    python dev/stubs.py --write    # regenerate them

The committed stubs are those of CPython 3.12; on other versions --check is
skipped.
"""

import argparse
import filecmp
import importlib.util
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

PATTERNS = Path(__file__).resolve().parents[1] / "src" / "pytheia" / "stubs.pat"


def generate(extension: Path, work: Path) -> Path:
    # A stand-in package holding only the extension, as in the CMake build.
    package = work / "stage" / "pytheia"
    package.mkdir(parents=True)
    (package / "__init__.py").touch()
    shutil.copy2(extension, package / extension.name)
    out = work / "out"
    subprocess.check_call(
        [sys.executable, "-m", "nanobind.stubgen", "-q", "-m", "pytheia.pytheia",
         "-r", "-O", str(out), "-p", str(PATTERNS)],
        env={**os.environ, "PYTHONPATH": str(package.parent)},
    )
    return out / "pytheia"


def stubs_below(folder: Path) -> set:
    return {p.relative_to(folder).as_posix() for p in folder.rglob("*.pyi")}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check", action="store_true")
    mode.add_argument("--write", action="store_true")
    args = parser.parse_args()

    if sys.version_info[:2] != (3, 12):
        if args.check:
            print("stubs: check skipped, the committed stubs are those of 3.12")
            return 0
        parser.error("write the stubs with Python 3.12")

    spec = importlib.util.find_spec("pytheia.pytheia")
    extension = Path(spec.origin)
    # --write updates the source tree, --check the stubs next to the extension
    # which is being tested, or else those of the source tree.
    committed = PATTERNS.parent / "pytheia"
    beside = extension.parent / "pytheia"
    if args.check and beside.is_dir():
        committed = beside

    with tempfile.TemporaryDirectory() as work:
        generated = generate(extension, Path(work))
        names = stubs_below(generated)
        assert names, "stubgen wrote no stubs"
        if args.write:
            shutil.rmtree(committed, ignore_errors=True)
            for name in sorted(names):
                (committed / name).parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(generated / name, committed / name)
            print(f"stubs: wrote {len(names)} files to {committed}")
            return 0
        differing = sorted(names ^ stubs_below(committed)) + sorted(
            n for n in names & stubs_below(committed)
            if not filecmp.cmp(generated / n, committed / n, shallow=False)
        )
        if differing:
            print("stubs: out of date: " + ", ".join(differing), file=sys.stderr)
            print("run: python dev/stubs.py --write", file=sys.stderr)
            return 1
        print(f"stubs: {len(names)} files match {committed}")
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
