"""Versions, hardware and build flags recorded with every result file."""
import hashlib
import importlib.metadata
import os
import platform
import subprocess
from pathlib import Path


def _read(path, default=None):
    try:
        return Path(path).read_text().strip()
    except OSError:
        return default


def _output(*command):
    try:
        return subprocess.run(command, capture_output=True, text=True, timeout=60,
                              check=True).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return None


def _sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        while block := f.read(1 << 20):
            h.update(block)
    return h.hexdigest()


def _git(path):
    git = ["git", "--no-optional-locks", "-C", str(path)]
    commit = _output(*git, "rev-parse", "HEAD")
    if commit is None:
        return None
    return {"commit": commit,
            "modified": bool(_output(*git, "status", "--porcelain", "-uno"))}


def pytheia_info(path):
    path = Path(path)
    info = {"path": str(path), "git": _git(path)}
    modules = sorted((path / "pytheia").glob("pytheia*.so"))
    info["modules"] = {m.name: _sha256(m) for m in modules}
    info["version"] = _read(path.parent / "VERSION")
    if info["version"] is None:  # installed wheel
        for dist in path.glob("pytheia*.dist-info"):
            info["version"] = dist.name.split("-")[1].removesuffix(".dist")
    cache = _read(path.parent / "cmake_build" / "CMakeCache.txt", "")
    keys = ("CMAKE_BUILD_TYPE", "CMAKE_CXX_COMPILER:", "CMAKE_CXX_FLAGS:",
            "CMAKE_CXX_FLAGS_RELEASE:", "BUILD_WITH_MARCH_NATIVE", "THEIA_WITH_CUDA")
    info["cmake"] = [ln for ln in cache.splitlines() if ln.startswith(keys)]
    return info


def collect(args, cpus):
    model = next((ln.split(":", 1)[1].strip()
                  for ln in (_read("/proc/cpuinfo", "")).splitlines()
                  if ln.startswith("model name")), platform.processor())
    packages = {}
    for name in ("numpy", "scipy", "pycolmap", "pyarrow", "pillow"):
        try:
            packages[name] = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            packages[name] = None
    binary = Path(args.openmvg_bin) if args.openmvg_bin else None
    return {
        "cpu": model,
        "logical_cpus": os.cpu_count(),
        "pinned_cpus": cpus,
        "memory_gb": os.sysconf("SC_PAGE_SIZE") * os.sysconf("SC_PHYS_PAGES") / 1e9,
        "governor": _read("/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor"),
        "kernel": platform.release(),
        "os": _read("/etc/os-release", "").split("\n")[0],
        "python": platform.python_version(),
        "packages": packages,
        "pytheia": pytheia_info(args.pytheia_path),
        "openmvg_cli": None if not (binary and binary.exists()) else {
            "path": str(binary), "sha256": _sha256(binary),
            "version": _output(str(binary), "--version"),
            "source": _git(args.openmvg_src),
            "build": "cargo build --release --locked -p openmvg-cli "
                     "(the repository's release profile)"},
    }
