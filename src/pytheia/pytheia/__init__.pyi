"""
Low-level native module for pyTheia (Theia SfM). Import the public API via ``import pytheia`` or ``import pytheia as pt``; that package re-exports submodules ``io``, ``math``, ``matching``, ``mvs``, ``sfm``, and ``solvers`` from this extension. Type hints ship as ``.pyi`` stubs next to the binary (PEP 561).
"""

from pytheia.pytheia import (
    io as io,
    matching as matching,
    math as math,
    mvs as mvs,
    sfm as sfm,
    solvers as solvers
)
