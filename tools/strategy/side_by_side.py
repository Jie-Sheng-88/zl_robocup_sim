#!/usr/bin/env python3
"""Side-by-side video of two brains' scenario.py recordings (runs on the host; needs ffmpeg with drawtext, stdlib only).

  python3 tools/strategy/side_by_side.py LEFT_DIR RIGHT_DIR --left-label main --right-label "PR" -o out.mp4

LEFT_DIR / RIGHT_DIR hold the clips `<label>__<scenario>__<n>.mp4` + sidecars `.json` written by
`orbit_scenario.py --record`. Clips are paired by (scenario, n) and played in the order they were recorded. Each pair:
both scaled to the same height, the shorter one frozen on its last frame so both end together, left | right, a label
on top of each half ("main - FAIL (CW)"), the scenario and run number at the bottom centre, and a timer (seconds since
the placement). All pairs are concatenated into OUT (H.264, yuv420p, 30 fps); the per-pair files are kept in
`<OUT folder>/pairs/`.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

HEIGHT = 720
FPS = 30
FONT_CANDIDATES = ("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
                   "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf")
DIRS = {1: "CCW", -1: "CW", 0: "none"}


# ---- pairing / labels (pure, unit tested) -------------------------------------------------------------------------
def load_clips(folder: Path) -> dict[tuple[str, int], dict]:
    """{(scenario, n): sidecar dict + 'path' (the mp4)} for every sidecar in folder that has its mp4 next to it."""
    clips: dict[tuple[str, int], dict] = {}
    for side in sorted(Path(folder).glob("*.json")):
        try:
            d = json.loads(side.read_text())
            key = (str(d["scenario"]), int(d["n"]))
        except (OSError, ValueError, KeyError, TypeError):
            continue
        mp4 = side.with_suffix(".mp4")
        if mp4.exists():
            clips[key] = {**d, "path": str(mp4)}
    return clips


def pair_clips(left: dict, right: dict) -> tuple[list[tuple[tuple[str, int], dict, dict]], list[tuple[str, int]]]:
    """Pairs present on both sides, ordered by the left run order (sidecar `order`; then scenario name, n), and the
    keys found on one side only."""
    keys = sorted(set(left) & set(right), key=lambda k: (left[k].get("order", 1 << 30), k[0], k[1]))
    missing = sorted(set(left) ^ set(right))
    return [(k, left[k], right[k]) for k in keys], missing


def direction_text(info: dict) -> str | None:
    """Observed orbit direction (orbit clips only; other checks have none)."""
    if info.get("observed_dir"):
        return str(info["observed_dir"])
    return DIRS.get(info.get("observed"))


def label_text(label: str, info: dict) -> str:
    d = direction_text(info)
    return f"{label} - {info.get('result', '?')}" + (f" ({d})" if d else "")


def title_text(key: tuple[str, int]) -> str:
    return f"{key[0]} - run {key[1]}"


def pad_seconds(dur_l: float, dur_r: float) -> tuple[float, float]:
    """How long to freeze the last frame of each clip so both end together."""
    longest = max(dur_l, dur_r)
    return longest - dur_l, longest - dur_r


# ---- ffmpeg -------------------------------------------------------------------------------------------------------
def duration(path: str) -> float:
    out = subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", path],
                         capture_output=True, text=True, check=True).stdout
    return float(out.strip())


def esc_path(p: str) -> str:
    return p.replace("\\", "\\\\").replace(":", "\\:").replace("'", "\\'")


def build_filter(font: str | None, files: dict[str, str], pad_l: float, pad_r: float) -> str:
    """filter_complex for one pair. files: textfile paths for 'left', 'right', 'title'."""
    f = f"fontfile='{esc_path(font)}':" if font else ""
    box = "fontcolor=white:box=1:boxcolor=black@0.6:boxborderw=8"

    def side(i: int, pad: float) -> str:
        chain = f"[{i}:v]fps={FPS},scale=-2:{HEIGHT},setsar=1"
        if pad > 0.001:
            chain += f",tpad=stop_mode=clone:stop_duration={pad:.3f}"
        return chain + f"[v{i}]"

    timer = r"t = %{eif\:trunc(t)\:d}.%{eif\:mod(trunc(t*10)\,10)\:d} s"
    return ";".join([
        side(0, pad_l), side(1, pad_r), "[v0][v1]hstack=inputs=2[hs]",
        f"[hs]drawtext={f}textfile='{esc_path(files['left'])}':x=(w/2-text_w)/2:y=14:fontsize=34:{box},"
        f"drawtext={f}textfile='{esc_path(files['right'])}':x=w/2+(w/2-text_w)/2:y=14:fontsize=34:{box},"
        f"drawtext={f}textfile='{esc_path(files['title'])}':x=(w-text_w)/2:y=h-text_h-16:fontsize=34:{box},"
        f"drawtext={f}text='{timer}':x=(w-text_w)/2:y=14:fontsize=30:{box}[out]"])


def render_pair(key, left: dict, right: dict, labels: tuple[str, str], out: Path, font: str | None) -> None:
    dl, dr = duration(left["path"]), duration(right["path"])
    pad_l, pad_r = pad_seconds(dl, dr)
    with tempfile.TemporaryDirectory() as tmp:
        files = {}
        for name, text in (("left", label_text(labels[0], left)), ("right", label_text(labels[1], right)),
                           ("title", title_text(key))):
            files[name] = str(Path(tmp) / f"{name}.txt")
            Path(files[name]).write_text(text)
        script = Path(tmp) / "filter.txt"
        script.write_text(build_filter(font, files, pad_l, pad_r))
        subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-i", left["path"], "-i", right["path"],
                        "-filter_complex_script", str(script), "-map", "[out]", "-r", str(FPS),
                        "-c:v", "libx264", "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p", "-an",
                        str(out)], check=True)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("left_dir")
    ap.add_argument("right_dir")
    ap.add_argument("--left-label", default="left")
    ap.add_argument("--right-label", default="right")
    ap.add_argument("-o", "--out", required=True)
    args = ap.parse_args()
    pairs, missing = pair_clips(load_clips(Path(args.left_dir)), load_clips(Path(args.right_dir)))
    for k in missing:
        print(f"warning: {title_text(k)} is on one side only, skipped", file=sys.stderr)
    if not pairs:
        raise SystemExit("no (scenario, n) pairs found in both folders")
    out = Path(args.out)
    pdir = out.parent / "pairs"
    pdir.mkdir(parents=True, exist_ok=True)
    font = next((f for f in FONT_CANDIDATES if Path(f).exists()), None)
    parts = []
    for key, left, right in pairs:
        part = pdir / f"{key[0]}__{key[1]}.mp4"
        print(f"{title_text(key)}: {label_text(args.left_label, left)} | {label_text(args.right_label, right)}")
        render_pair(key, left, right, (args.left_label, args.right_label), part, font)
        parts.append(part)
    with tempfile.TemporaryDirectory() as tmp:
        lst = Path(tmp) / "list.txt"
        lst.write_text("".join(f"file '{p.resolve()}'\n" for p in parts))
        subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-f", "concat", "-safe", "0", "-i", str(lst),
                        "-c", "copy", str(out)], check=True)
    print(f"wrote {out} ({len(parts)} pairs; per-pair files in {pdir})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
