#!/usr/bin/env python3
"""Run the benchmark. See README.md.

    python run.py --work DIR [--scenes pipes] [--tracks a b] [--smoke]

Everything is run one process at a time, in random order. Results are written
to results/<time>[-smoke].json after every run.
"""
import argparse
import json
import os
import random
import shutil
import sys
import time
import tomllib
from datetime import datetime, timezone
from pathlib import Path

import psutil

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from evaluate import evaluate  # noqa: E402
from sfmbench import measure, sysinfo  # noqa: E402

ALL_TOOLS = ["pytheia-global", "pytheia-incremental", "colmap-global",
             "colmap-incremental", "openmvg-global", "openmvg-incremental"]


class Bench:
    def __init__(self, args, config):
        self.args, self.config = args, config
        run = config["run"]
        cpus = measure.physical_cpus()
        self.threads = args.threads or run["threads"] or len(cpus)
        self.cpus = cpus[:self.threads] if run["pin_cpus"] else None
        n = str(self.threads)
        self.env = dict(os.environ, CUDA_VISIBLE_DEVICES="", OMP_NUM_THREADS=n,
                        OPENBLAS_NUM_THREADS=n, MKL_NUM_THREADS=n, RAYON_NUM_THREADS=n)
        self.env.pop("PYTHONPATH", None)
        self.long_edge = args.long_edge or config["data"]["long_edge"]
        self.intrinsics = args.intrinsics or config["data"]["intrinsics"]
        self.work = args.work.resolve()

    # ------------------------------------------------------------ processes --
    def worker(self, job, directory, timeout_s=None):
        directory.mkdir(parents=True, exist_ok=True)
        job = dict(job, result=str(directory / f"{job['kind']}.phases.json"),
                   threads=self.threads)
        job_path = directory / f"{job['kind']}.job.json"
        job_path.write_text(json.dumps(job, indent=1))
        command = [sys.executable, "-I", "-B", str(HERE / "sfmbench" / "worker.py"),
                   str(job_path)]
        return self.process(command, directory / f"{job['kind']}.log", job["result"],
                            timeout_s)

    def process(self, command, log, phases_path=None, timeout_s=None):
        record = measure.run(command, log, timeout_s or self.config["run"]["timeout_s"],
                             env=self.env, cpus=self.cpus)
        record["command"] = command
        record["phases"] = {}
        if phases_path and Path(phases_path).exists():
            record["phases"] = json.loads(Path(phases_path).read_text())
        if record["status"] != "ok":
            record["log_tail"] = Path(log).read_text(errors="replace")[-2000:]
        return record

    # ----------------------------------------------------------------- data --
    def data_dir(self, scene):
        out = self.work / "cache" / f"{scene}_{self.long_edge}"
        if not out.exists():
            print(f"preparing {scene}", flush=True)
            record = self.worker(
                {"kind": "prepare", "scene_dir": str(self.args.data / scene),
                 "out": str(out), "long_edge": self.long_edge,
                 "jpeg_quality": self.config["data"]["jpeg_quality"]},
                out.parent / "logs" / out.name)
            if record["status"] != "ok":
                sys.exit(f"preparing {scene} failed:\n{record['log_tail']}")
        return out

    def frontend(self, scene, rep, directory):
        features = self.config["frontend"]["max_num_features"]
        return self.worker(
            {"kind": "frontend", "data": str(self.data_dir(scene)), "out": str(directory),
             "max_num_features": features,
             "max_extraction_threads": self.config["frontend"]["max_extraction_threads"],
             "seed": self.config["run"]["order_seed"] + rep}, directory)

    def shared_matches(self, scene, rep):
        """Track A front end: one match set per scene and repetition, cached.

        All tools get the same set in the same repetition. The sets differ in the
        verification's random seed, so the spread includes the input's."""
        features = self.config["frontend"]["max_num_features"]
        directory = (self.work / "cache"
                     / f"{scene}_{self.long_edge}_sift{features}_{rep}")
        meta = directory / "frontend.json"
        if not meta.exists():
            print(f"features and matches for {scene}", flush=True)
            record = self.frontend(scene, rep, directory)
            if record["status"] != "ok":
                sys.exit(f"front end failed on {scene}:\n{record['log_tail']}")
            record["threads"] = self.threads
            meta.write_text(json.dumps(record, indent=1))
        return directory, json.loads(meta.read_text())

    # ----------------------------------------------------------------- runs --
    def mapping(self, tool, scene, matches_dir, out):
        """pyTheia or COLMAP from a match set. Returns (record, model dir)."""
        family, engine = tool.split("-")
        job = {"engine": engine, "intrinsics": self.intrinsics, "model": str(out / "model")}
        if family == "pytheia":
            job.update(kind="pytheia", pytheia_path=str(self.args.pytheia_path),
                       matches=str(matches_dir / "matches.npz"), **self.config["pytheia"])
        else:
            job.update(kind="colmap", database=str(matches_dir / "database.db"),
                       images=str(self.data_dir(scene) / "images"))
        return self.worker(job, out), out / "model"

    def openmvg(self, engine, out, images, extra):
        command = [str(self.args.openmvg_bin), str(images), "--engine", engine,
                   "--output", str(out / "openmvg"), "--colmap", "--no-progress", *extra]
        out.mkdir(parents=True, exist_ok=True)
        record = self.process(command, out / "openmvg.log")
        report = out / "openmvg" / "sfm_report.json"
        if report.exists():
            report = json.loads(report.read_text())
            record["phases"] = {"frontend_s": report["frontend_seconds"],
                                "reconstruction_s": report["reconstruction_seconds"]}
        return record, out / "openmvg" / "colmap" / "sparse" / "0"

    def run_track_a(self, tool, scene, rep, out):
        matches_dir, _ = self.shared_matches(scene, rep)
        family, engine = tool.split("-")
        if family != "openmvg":
            return self.mapping(tool, scene, matches_dir, out)
        converted = self.worker(
            {"kind": "convert_openmvg", "matches": str(matches_dir / "matches.npz"),
             "out": str(out / "matches.omvg"), "intrinsics": self.intrinsics,
             "omvg_reference": str(self.args.openmvg_src / "docs/format/reference")}, out)
        if converted["status"] != "ok":
            return converted, out / "model"
        record, model = self.openmvg(engine, out, self.data_dir(scene) / "images",
                                     ["--matches", str(out / "matches.omvg")])
        phases = record["phases"]
        if phases:
            # Its front-end time here is reading plus re-verifying the matches.
            phases["two_view_s"] = phases.pop("frontend_s")
            phases["mapping_s"] = phases["two_view_s"] + phases.pop("reconstruction_s")
        phases.update(convert_s=converted["phases"].get("convert_s", 0.0))
        return record, model

    def run_track_b(self, tool, scene, rep, out, run_dir, frontends):
        family, engine = tool.split("-")
        data = self.data_dir(scene)
        if family == "openmvg":
            extra = ["--intrinsics", str(data / "K.txt")]
            record, model = self.openmvg(engine, out, data / "images", extra)
            if record["phases"]:
                record["phases"]["features_matching_s"] = record["phases"].pop("frontend_s")
                record["phases"]["mapping_s"] = record["phases"].pop("reconstruction_s")
            return record, model
        # One pycolmap front-end run per scene and repetition, shared by the tools
        # that use it; its time and memory count for each of them.
        key = (scene, rep)
        directory = run_dir / "frontends" / f"{scene}_{rep}"
        if key not in frontends:
            frontends[key] = self.frontend(scene, rep, directory)
        front = frontends[key]
        if front["status"] != "ok":
            return dict(front), out / "model"
        record, model = self.mapping(tool, scene, directory, out)
        record["phases"].update(
            features_matching_s=front["phases"]["features_s"] + front["phases"]["matching_s"],
            features_s=front["phases"]["features_s"],
            matching_s=front["phases"]["matching_s"])
        record["wall_s"] += front["wall_s"]
        record["peak_rss_mb"] = max(record["peak_rss_mb"], front["peak_rss_mb"])
        record["frontend_command"] = front["command"]
        return record, model


def wait_for_idle(max_busy_percent, cooldown_s):
    """CPU use of everything else, sampled between two runs. The load average
    cannot serve here: it still contains our own previous runs for minutes."""
    deadline = time.time() + cooldown_s
    while (busy := psutil.cpu_percent(interval=1.0)) > max_busy_percent \
            and time.time() < deadline:
        time.sleep(5)
    return busy


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    work = os.environ.get("SFMBENCH_WORK")
    ap.add_argument("--work", type=Path, default=work and Path(work), required=not work,
                    help="caches and outputs (or $SFMBENCH_WORK)")
    ap.add_argument("--data", type=Path, help="ETH3D root, default WORK/data/eth3d")
    ap.add_argument("--config", type=Path, default=HERE / "config.toml")
    ap.add_argument("--pytheia-path", type=Path, default=HERE.parent / "src",
                    help="directory containing the pytheia package (source tree or wheel)")
    ap.add_argument("--openmvg-src", type=Path, help="openmvg-rs checkout, "
                    "default WORK/src/openmvg-rs")
    ap.add_argument("--openmvg-bin", type=Path, help="openmvg-sfm, "
                    "default WORK/rust/target/release/openmvg-sfm")
    ap.add_argument("--scenes", nargs="+")
    ap.add_argument("--tracks", nargs="+", choices=["a", "b"], default=["a"],
                    help="a: same features and matches for all (default); "
                    "b: each tool with its own front end")
    ap.add_argument("--tools", nargs="+", choices=ALL_TOOLS)
    ap.add_argument("--repetitions", type=int)
    ap.add_argument("--threads", type=int)
    ap.add_argument("--long-edge", type=int)
    ap.add_argument("--intrinsics", choices=["fixed", "refine"])
    ap.add_argument("--smoke", action="store_true",
                    help="harness test; results are labelled PRELIMINARY")
    ap.add_argument("--allow-busy", action="store_true",
                    help="run on a loaded machine; results are marked invalid")
    a = ap.parse_args()
    a.data = (a.data or a.work / "data" / "eth3d").resolve()
    a.openmvg_src = (a.openmvg_src or a.work / "src" / "openmvg-rs").resolve()
    a.openmvg_bin = (a.openmvg_bin or a.work / "rust/target/release/openmvg-sfm").resolve()
    a.pytheia_path = a.pytheia_path.resolve()
    return a


def main():
    args = parse_args()
    config = tomllib.loads(args.config.read_text())
    bench = Bench(args, config)
    run = config["run"]
    repetitions = args.repetitions or run["repetitions"]
    scenes = args.scenes or config["data"]["scenes"]
    missing = [s for s in scenes if not (args.data / s).is_dir()]
    if missing:
        sys.exit(f"missing scenes {missing} in {args.data}; see fetch.py")
    selected = {t: [x for x in config["tools"][f"track_{t}"]
                    if not args.tools or x in args.tools] for t in args.tracks}
    if any("openmvg" in x for v in selected.values() for x in v) \
            and not args.openmvg_bin.exists():
        sys.exit(f"{args.openmvg_bin} not found: build it (README.md) or pass --tools")
    load = os.getloadavg()[0]
    if load > run["max_load"] and not args.allow_busy:
        sys.exit(f"refusing to run: load average {load:.1f} > {run['max_load']} "
                 "(--allow-busy runs anyway and marks the results invalid)")

    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    run_dir = bench.work / "runs" / stamp
    out_path = HERE / "results" / f"{stamp}{'-smoke' if args.smoke else ''}.json"
    result = {
        "smoke": args.smoke, "created": stamp, "argv": sys.argv,
        "settings": {"threads": bench.threads, "long_edge": bench.long_edge,
                     "intrinsics": bench.intrinsics, "repetitions": repetitions,
                     "scenes": scenes, "tools": selected, "config": config},
        "system": sysinfo.collect(args, bench.cpus),
        "load_at_start": load, "frontend_cache": {}, "runs": [],
    }
    # Shared inputs first, so that they are not timed as part of any run.
    for scene in scenes:
        bench.data_dir(scene)
        if "a" in args.tracks:
            result["frontend_cache"][scene] = [
                bench.shared_matches(scene, rep)[1] for rep in range(repetitions)]

    jobs = [(track, scene, tool, rep) for track in args.tracks for scene in scenes
            for tool in selected[track] for rep in range(repetitions)]
    random.Random(run["order_seed"]).shuffle(jobs)
    frontends = {}
    for number, (track, scene, tool, rep) in enumerate(jobs, 1):
        busy = (psutil.cpu_percent(interval=1.0) if args.allow_busy
                else wait_for_idle(run["max_busy_percent"], run["cooldown_s"]))
        out = run_dir / f"{track}_{scene}_{tool}_{rep}"
        if track == "a":
            record, model = bench.run_track_a(tool, scene, rep, out)
        else:
            record, model = bench.run_track_b(tool, scene, rep, out, run_dir, frontends)
        record.update(track=track, scene=scene, tool=tool, repetition=rep, order=number,
                      load_before=os.getloadavg()[0], cpu_busy_before=busy,
                      valid=not (args.smoke or args.allow_busy)
                      and busy <= run["max_busy_percent"])
        if record["status"] == "ok":
            try:
                record["metrics"] = evaluate(bench.data_dir(scene) / "gt", model)
            except (OSError, ValueError) as error:
                record.update(status="failed", log_tail=f"evaluation: {error!r}")
        result["runs"].append(record)
        out_path.parent.mkdir(exist_ok=True)
        # Result files are meant to be published: no home directory in them.
        out_path.write_text(json.dumps(result, indent=1).replace(str(Path.home()), "~"))
        for copy in ("database.db", "matches.omvg"):  # large intermediate copies
            path = out / copy
            if path.is_dir():
                shutil.rmtree(path)
            elif path.exists():
                path.unlink()
        m = record.get("metrics", {})
        print(f"[{number}/{len(jobs)}] {track} {scene} {tool} #{rep}: {record['status']} "
              f"{record['wall_s']:.1f}s {record['peak_rss_mb']:.0f}MB "
              + (f"reg {m['registered']}/{m['total']} AUC@5 {m['auc_5']:.1f}" if m else ""),
              flush=True)
    shutil.rmtree(run_dir / "frontends", ignore_errors=True)  # large databases
    print(out_path)


if __name__ == "__main__":
    main()
