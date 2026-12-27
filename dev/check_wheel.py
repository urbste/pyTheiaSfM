#!/usr/bin/env python3
"""Checks an installed pyTheia wheel; run it from outside the source tree.

The package must come from site-packages, and on a free-threaded interpreter
importing it must not turn the GIL back on.
"""

import sys
import sysconfig
from pathlib import Path

import pytheia

package = Path(pytheia.__file__).resolve()
installed = {Path(sysconfig.get_path(k)).resolve() for k in ("platlib", "purelib")}
assert installed & set(package.parents), f"pytheia was imported from {package}"

if sysconfig.get_config_var("Py_GIL_DISABLED"):
    assert not sys._is_gil_enabled(), "importing pytheia enabled the GIL"
    print("free-threaded: GIL is off")

print(f"pytheia {pytheia.__version__}: {pytheia.pytheia.__file__}")
