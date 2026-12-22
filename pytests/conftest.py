"""Shared pytest configuration for pyTheia tests."""

import sys
from pathlib import Path

# pytests/binding and pytests/mvs use the generators in pytests/sfm.
_SFM_TEST_DIR = str(Path(__file__).resolve().parent / "sfm")
if _SFM_TEST_DIR not in sys.path:
    sys.path.append(_SFM_TEST_DIR)
