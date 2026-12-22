#!/usr/bin/env python3
"""Markdown tables and one SVG chart from a result file.

    python report.py results/<file>.json [--out DIR]

Writes DIR/report.md and DIR/chart.svg (default DIR: next to the result file).
"""
import argparse
import json
import statistics
from pathlib import Path
from xml.sax.saxutils import escape

TRACKS = {
    "a": "Track A: same features, matches, inliers and intrinsics (mapping only)",
    "b": "Track B: images to poses, each tool's default front end",
}
FRONT_END = {
    ("b", "pytheia"): "pycolmap SIFT (pyTheia has no extractor)",
    ("b", "colmap"): "COLMAP SIFT",
    ("b", "openmvg"): "OpenMVG-rs ALP",
}
NOTES = {
    "a": [
        "COLMAP/GLOMAP use the two-view geometries verified by the COLMAP front end "
        "(not timed); the global mapper decomposes relative poses from them.",
        "pyTheia {two_view}.",
        "OpenMVG-rs receives the verified inliers as putative matches and verifies "
        "them again (column \"two-view\", part of its mapping time, includes reading).",
        "All tools build their own tracks. PoSDK is not included (see README).",
    ],
    "b": [
        "\"total\" is the wall time of all processes of one reconstruction.",
        "All tools get the same resampled images and the ground-truth intrinsics; "
        "OpenMVG-rs downscales to 1600 px by default.",
    ],
}


def median(values):
    values = [v for v in values if v is not None]
    return statistics.median(values) if values else None


def preliminary(result):
    return result["smoke"] or any(not r["valid"] for r in result["runs"])


def per_scene(runs):
    """One (track, scene, tool): medians over repetitions; failures score zero."""
    ok = [r for r in runs if r["status"] == "ok"]
    row = {"runs": len(runs), "failed": len(runs) - len(ok),
           "failure": next((r["status"] for r in runs if r["status"] != "ok"), None),
           "total": ok[0]["metrics"]["total"] if ok else None}
    for key in ("auc_1", "auc_3", "auc_5", "registered"):
        row[key] = statistics.median(
            r["metrics"][key] if r["status"] == "ok" else 0 for r in runs)
    for key in ("median_rotation_deg", "median_center_m", "points", "mean_track_length"):
        row[key] = median(r["metrics"][key] for r in ok)
    for key in ("features_matching_s", "read_s", "convert_s", "two_view_s", "mapping_s"):
        row[key] = median(r["phases"].get(key) for r in ok)
    walls = [r["wall_s"] for r in ok]
    row["wall_s"] = median(walls)
    row["wall_range"] = (min(walls), max(walls)) if walls else None
    mapping = [r["phases"]["mapping_s"] for r in ok if "mapping_s" in r["phases"]]
    row["mapping_range"] = (min(mapping), max(mapping)) if mapping else None
    row["peak_rss_mb"] = median(r["peak_rss_mb"] for r in ok)
    return row


def aggregate(result):
    """{track: {"scenes": [...], "rows": {(scene, tool): row}, "tools": [...]}}"""
    grouped = {}
    for r in result["runs"]:
        grouped.setdefault((r["track"], r["scene"], r["tool"]), []).append(r)
    tracks = {}
    for (track, scene, tool), runs in grouped.items():
        t = tracks.setdefault(track, {"scenes": [], "tools": [], "rows": {}})
        t["rows"][scene, tool] = per_scene(runs)
    for track, t in tracks.items():
        t["scenes"] = sorted({s for s, _ in t["rows"]})
        order = result["settings"]["tools"][track]
        t["tools"] = [x for x in order if any(tool == x for _, tool in t["rows"])]
    return tracks


def summary(track, tool):
    """Over all scenes. Times and memory only if the tool succeeded everywhere."""
    rows = [track["rows"].get((scene, tool)) for scene in track["scenes"]]
    present = [r for r in rows if r]
    complete = len(present) == len(rows) and all(r["wall_s"] is not None for r in present)
    out = {
        "scenes": len(present),
        "failed_runs": sum(r["failed"] for r in present),
        "runs": sum(r["runs"] for r in present),
        "registered": sum(r["registered"] for r in present),
        "total": sum(r["total"] or 0 for r in present) if complete else None,
    }
    for key in ("auc_1", "auc_3", "auc_5"):
        out[key] = statistics.mean(r[key] for r in present) \
            if len(present) == len(rows) else None
    for key in ("features_matching_s", "read_s", "convert_s", "two_view_s",
                "mapping_s", "wall_s"):
        values = [r[key] for r in present]
        out[key] = sum(values) if complete and None not in values else None
    out["peak_rss_mb"] = max(r["peak_rss_mb"] for r in present) if complete else None
    return out


def fmt(value, digits=1):
    return "–" if value is None else f"{value:.{digits}f}"


def label(track, tool):
    front = FRONT_END.get((track, tool.split("-")[0]))
    return f"{tool} ({front})" if front else tool


def table(header, rows):
    lines = ["| " + " | ".join(header) + " |",
             "|" + "---|" + "--:|" * (len(header) - 1)]
    return lines + ["| " + " | ".join(str(c) for c in row) + " |" for row in rows]


def time_columns(track):
    if track == "a":
        return [("read s", "read_s", 2), ("convert s", "convert_s", 2),
                ("two-view s", "two_view_s", 2), ("mapping s", "mapping_s", 2)]
    return [("features+matching s", "features_matching_s", 1),
            ("mapping s", "mapping_s", 1), ("total s", "wall_s", 1)]


def markdown(result):
    settings, system = result["settings"], result["system"]
    out = []
    if preliminary(result):
        out += ["**PRELIMINARY: smoke test or runs marked invalid. "
                "These numbers are not results.**", ""]
    out += [f"{system['cpu']}, {settings['threads']} threads, governor "
            f"`{system['governor']}`, images {settings['long_edge']} px, intrinsics "
            f"{settings['intrinsics']}, {settings['repetitions']} repetition(s), "
            f"{len(settings['scenes'])} ETH3D scene(s).", ""]
    two_view = settings["config"]["pytheia"]["two_view"]
    two_view = ("estimates relative poses again from the shared inliers (column "
                "\"two-view\", part of its mapping time)" if two_view == "own"
                else "uses the relative poses decomposed from COLMAP's E matrices")
    for key, track in sorted(aggregate(result).items()):
        flag = " — PRELIMINARY" if preliminary(result) else ""
        out += [f"## {TRACKS[key]}{flag}", ""]
        columns = time_columns(key)
        header = ["tool", "registered", "AUC@1°", "AUC@3°", "AUC@5°",
                  *[c[0] for c in columns], "peak RSS MB", "failed runs"]
        rows = []
        for tool in track["tools"]:
            s = summary(track, tool)
            registered = f"{s['registered']:g}/{s['total']}" if s["total"] \
                else f"{s['registered']:g}"
            rows.append([label(key, tool), registered,
                         *[fmt(s[f"auc_{t}"]) for t in (1, 3, 5)],
                         *[fmt(s[c[1]], c[2]) for c in columns],
                         fmt(s["peak_rss_mb"], 0), f"{s['failed_runs']}/{s['runs']}"])
        out += [f"Over {len(track['scenes'])} scene(s): mean AUC (a failure counts as "
                "0), summed median times, largest peak RSS. Times are omitted for a tool "
                "that failed a whole scene.", ""]
        out += table(header, rows) + [""]
        out += [f"- {note.format(two_view=two_view)}" for note in NOTES[key]] + [""]
        time_key = "mapping" if key == "a" else "wall"
        for scene in track["scenes"]:
            rows = []
            for tool in track["tools"]:
                r = track["rows"].get((scene, tool))
                if not r:
                    continue
                if r["wall_s"] is None:
                    rows.append([tool, f"**{r['failure']}**", *["–"] * 9])
                    continue
                note = f" ({r['failed']}/{r['runs']} failed)" if r["failed"] else ""
                low, high = r[f"{time_key}_range"]
                rows.append([
                    tool + note, f"{r['registered']:g}/{r['total']}",
                    *[fmt(r[f"auc_{t}"]) for t in (1, 3, 5)],
                    fmt(r["median_rotation_deg"], 3),
                    fmt(None if r["median_center_m"] is None
                        else 1000 * r["median_center_m"]),
                    fmt(r["points"], 0), fmt(r["mean_track_length"], 2),
                    f"{fmt(r[time_key + '_s'], 2)} ({low:.2f}–{high:.2f})",
                    fmt(r["peak_rss_mb"], 0)])
            out += [f"<details><summary>{scene}{flag}</summary>", ""]
            out += table(["tool", "registered", "AUC@1°", "AUC@3°", "AUC@5°",
                          "med. rot. °", "med. centre mm", "points", "track len.",
                          "mapping s (min–max)" if key == "a" else "total s (min–max)",
                          "peak RSS MB"], rows)
            out += ["", "</details>", ""]
    return "\n".join(out)


# One measure per panel, so one hue; the card has its own surface so that it
# stays legible when the page theme and the system theme differ.
STYLE = """
  .card{fill:#fcfcfb;stroke:#e4e3df} .ink{fill:#0b0b0b} .muted{fill:#52514e}
  .bar{fill:#2a78d6} .axis{stroke:#b5b4ae}
  text{font:13px system-ui,-apple-system,Segoe UI,sans-serif}
  .title{font-weight:600;font-size:14px}
  @media (prefers-color-scheme: dark){
    .card{fill:#1a1a19;stroke:#383835} .ink{fill:#fff} .muted{fill:#c3c2b7}
    .bar{fill:#3987e5} .axis{stroke:#5f5e59}
  }
"""


def bar(x, y, width, height):
    """Square at the baseline, rounded at the data end."""
    r = min(4, width, height / 2)
    return (f'<path class="bar" d="M{x},{y}h{width - r:.1f}q{r},0 {r},{r}'
            f'v{height - 2 * r}q0,{r} {-r},{r}h{-(width - r):.1f}z"/>')


def chart(result):
    panels = []
    for key, track in sorted(aggregate(result).items()):
        sums = {tool: summary(track, tool) for tool in track["tools"]}
        name = "Same matches" if key == "a" else "Images to poses"
        metric = "mapping_s" if key == "a" else "wall_s"
        kind = "mapping" if key == "a" else "total"
        panels.append((f"{name}: mean pose AUC@5° (higher is better)",
                       {t: s["auc_5"] for t, s in sums.items()}, 100.0, "{:.1f}"))
        values = {t: s[metric] for t, s in sums.items()}
        panels.append((f"{name}: {kind} time, s (lower is better)", values,
                       max((v for v in values.values() if v), default=1.0), "{:.1f}"))
    width, left, span, row = 720, 190, 440, 24
    y, body = 20, []
    if preliminary(result):
        body.append(f'<text class="title ink" x="20" y="{y + 8}">PRELIMINARY – smoke '
                    "test, not a result</text>")
        y += 34
    for title, values, maximum, pattern in panels:
        body.append(f'<text class="title ink" x="20" y="{y + 8}">{escape(title)}</text>')
        y += 20
        top = y
        for tool, value in values.items():
            body.append(f'<text class="muted" x="{left - 8}" y="{y + 15}" '
                        f'text-anchor="end">{escape(tool)}</text>')
            end = left
            if value is not None:
                end = left + max(span * value / maximum, 1.0)
                body.append(bar(left, y + 3, end - left, 16))
            text = "failed" if value is None else pattern.format(value)
            body.append(f'<text class="ink" x="{end + 6:.1f}" y="{y + 15}">{text}</text>')
            y += row
        body.append(f'<line class="axis" x1="{left}" x2="{left}" y1="{top}" y2="{y}"/>')
        y += 22
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{y}" '
            f'viewBox="0 0 {width} {y}" role="img" aria-label="SfM benchmark summary">'
            f"<style>{STYLE}</style>"
            f'<rect class="card" x="0.5" y="0.5" width="{width - 1}" height="{y - 1}" '
            f'rx="8"/>{"".join(body)}</svg>\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("result", type=Path)
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()
    result = json.loads(a.result.read_text())
    out = a.out or a.result.parent
    out.mkdir(parents=True, exist_ok=True)
    (out / "report.md").write_text(markdown(result) + "\n")
    (out / "chart.svg").write_text(chart(result))
    print(out / "report.md")


if __name__ == "__main__":
    main()
