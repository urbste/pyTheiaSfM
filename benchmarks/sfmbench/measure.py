"""Run one command in a fresh process group: wall time and peak RSS of the tree."""
import os
import signal
import subprocess
import time
from pathlib import Path

import psutil


def physical_cpus():
    """One logical CPU per physical core."""
    seen, cpus = set(), []
    for cpu in sorted(os.sched_getaffinity(0)):
        path = Path(f"/sys/devices/system/cpu/cpu{cpu}/topology/thread_siblings_list")
        siblings = path.read_text().strip() if path.exists() else str(cpu)
        if siblings not in seen:
            seen.add(siblings)
            cpus.append(cpu)
    return cpus


def tree_rss(pid):
    total = 0
    try:
        root = psutil.Process(pid)
        processes = [root, *root.children(recursive=True)]
    except psutil.Error:
        return 0
    for p in processes:
        try:
            total += p.memory_info().rss
        except psutil.Error:
            pass
    return total


def run(command, log_path, timeout_s, env=None, cpus=None, interval=0.02):
    """Returns status ("ok", "failed", "timeout"), returncode, wall_s, peak_rss_mb,
    major_faults (pages read from disk; very many mean that the run swapped).

    The peak is the larger of the sampled sum over the process tree (shared
    pages count once per process) and the kernel's maximum RSS of the direct
    child, which also catches spikes between two samples.
    """
    with open(log_path, "wb") as log:
        start = time.perf_counter()
        proc = subprocess.Popen(
            command, stdout=log, stderr=subprocess.STDOUT, env=env,
            start_new_session=True,
            preexec_fn=(lambda: os.sched_setaffinity(0, cpus)) if cpus else None)
        peak, timed_out = 0, False
        while True:
            pid, status, usage = os.wait4(proc.pid, os.WNOHANG)
            if pid:
                break
            peak = max(peak, tree_rss(proc.pid))
            if not timed_out and time.perf_counter() - start > timeout_s:
                os.killpg(proc.pid, signal.SIGKILL)
                timed_out = True
            time.sleep(interval)
        wall = time.perf_counter() - start
    proc.returncode = os.waitstatus_to_exitcode(status)
    try:  # anything the job left behind
        os.killpg(proc.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    peak = max(peak, usage.ru_maxrss * 1024)
    state = "timeout" if timed_out else "ok" if proc.returncode == 0 else "failed"
    return {"status": state, "returncode": proc.returncode, "wall_s": wall,
            "peak_rss_mb": peak / 2**20, "major_faults": usage.ru_majflt}
