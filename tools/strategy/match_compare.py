#!/usr/bin/env python3
"""Compare a brain change against main in two full 3v3 matches, with a highlights video (runs on the HOST; needs docker,
ffmpeg, a display for the renderer; DISPLAY defaults to :0).

  python3 tools/strategy/match_compare.py --main ../brain_main --pr ../brain_pr --pr-label "PR #9" --seed 7 \\
      --half-minutes 2.5 --out results/match_compare/pr9

Match 1: team A = main, team B = main (the baseline). Match 2: team A = main, team B = the PR (team A is the unchanged
control). Both: ab_match.py --quick --players 3 --seed N --statelog, one period of 2 x --half-minutes. Then
highlights.py turns the traces and state logs into highlights.mp4, match<n>_full.mp4, stats cards, summary.md and
events.json in --out. --skip-matches reruns just the highlights on the matches already in --out. --build builds both
workspaces first (docker/sim.sh build-brain ... -DENABLE_RERUN=OFF).

A match whose <tag>_1.json, trace and state log all exist in --out is reused, not replayed; a match that fails has
its partial outputs renamed to *.failed, so a rerun plays it again.

Each match leaves a state log (model.mjb is about 180 MB) in --out/<tag>_1.state/.
"""
from __future__ import annotations

import argparse
import os
import shlex
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import before_after as ba  # noqa: E402

ROOT, CTR_ROOT = ba.ROOT, ba.CTR_ROOT


def log(msg: str) -> None:
    print(f"[match_compare] {time.strftime('%H:%M:%S')} {msg}", flush=True)


def brain_problems(exes: set[str], main: str, other: str) -> list[str]:
    """What is wrong with the brain executables seen during a match: one from neither workspace, or (when the two
    differ) one workspace never seen."""
    roots = {main: main.rstrip("/") + "/", other: other.rstrip("/") + "/"}
    bad = [e for e in sorted(exes) if not any(e.startswith(r) for r in roots.values())]
    out = [f"brain process from neither workspace: {e}" for e in bad]
    if not exes:
        return ["no brain_node process was seen"]
    for ws, root in roots.items():
        if not any(e.startswith(root) for e in exes):
            out.append(f"no brain_node ran from {ws}")
    return out


def match_complete(out: Path, tag: str) -> bool:
    """The match's outputs are all there: result json, trace, and a state log with records."""
    state = out / f"{tag}_1.state" / "state.bin"
    return ((out / f"{tag}_1.json").exists() and (out / f"{tag}_1.trace.jsonl").exists()
            and state.exists() and state.stat().st_size > 12)


def set_aside(out: Path, tag: str) -> list[Path]:
    """Rename the match's partial outputs (<tag>_1*) to *.failed so a rerun can play it again."""
    moved = []
    for p in sorted(out.glob(f"{tag}_1*")):
        if p.name.endswith(".failed"):
            continue
        dest = p.with_name(p.name + ".failed")
        if dest.is_dir():
            shutil.rmtree(dest)
        elif dest.exists() or dest.is_symlink():
            dest.unlink()
        p.rename(dest)
        moved.append(dest)
    return moved


def play(tag: str, brain_b: str, args, main: str, out: Path, env: dict, workspaces: Path) -> None:
    cmd = (f"cd {CTR_ROOT} && python3 tools/strategy/ab_match.py --brain-a {shlex.quote(main)} "
           f"--brain-b {shlex.quote(brain_b)} --quick --players 3 --seed {args.seed} --statelog --tag {tag} "
           f"--half-minutes {args.half_minutes} --out-dir {shlex.quote(ba.container_path(out, workspaces))}")
    seen: set[str] = set()
    stop = threading.Event()

    def watch() -> None:
        time.sleep(40)  # up, brains, stand-up
        while not stop.is_set():
            seen.update(ba.brain_exes(env))
            stop.wait(10)

    th = threading.Thread(target=watch, daemon=True)
    th.start()
    t0 = time.monotonic()
    with (out / f"{tag}.ab_match.log").open("w") as lf:
        p = subprocess.Popen([str(ba.SIM), "exec", cmd], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env)
        for line in p.stdout:
            sys.stdout.write(line)
            lf.write(line)
        rc = p.wait()
    stop.set()
    th.join(timeout=15)
    log(f"{tag}: ab_match exit {rc} after {time.monotonic() - t0:.0f} s; brains seen: {sorted(seen)}")
    if rc != 0:
        raise SystemExit(f"ab_match for {tag} failed ({rc}); see {out / (tag + '.ab_match.log')}")
    problems = brain_problems(seen, main, brain_b)
    if problems:
        raise SystemExit(f"{tag}: wrong brains running, the comparison would be meaningless:\n  " + "\n  ".join(problems))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--main", required=True, help="main brain workspace (built)")
    ap.add_argument("--pr", required=True, help="PR brain workspace (built)")
    ap.add_argument("--main-label", default="main")
    ap.add_argument("--pr-label", default="PR")
    ap.add_argument("--seed", type=int, default=7, help="spawn seed, the same for both matches")
    ap.add_argument("--half-minutes", type=float, default=2.5)
    ap.add_argument("--out", required=True, help="output folder, under this repo")
    ap.add_argument("--build", action="store_true", help="build both workspaces first")
    ap.add_argument("--skip-matches", action="store_true", help="only rerun highlights.py on the existing matches")
    args, rest = ap.parse_known_args()   # rest goes to highlights.py (e.g. --max-orbits 4 --no-full)
    if args.seed <= 0:
        ap.error("--seed must be > 0 (a seed of 0 or less does not fix the spawn poses)")

    workspaces = ba.workspaces_root()
    wss = {"main": str(Path(args.main).resolve()), "pr": str(Path(args.pr).resolve())}
    out = Path(args.out).resolve()
    if not (ROOT == out or ROOT in out.parents):
        raise SystemExit(f"--out {out} must be under {ROOT}: the sim writes the state logs into it from the container")
    for side, ws in wss.items():
        problem = ba.ws_problem(ws, workspaces, need_built=False)
        if problem:
            raise SystemExit(f"--{side}: {problem}")
        if args.build and not args.skip_matches:
            log(f"building {side}: {ws}")
            ba.sim("build-brain", ws, "--cmake-args", "-DENABLE_RERUN=OFF")
    for side, ws in wss.items():
        problem = ba.ws_problem(ws, workspaces)
        if problem and not args.skip_matches:
            raise SystemExit(f"--{side}: {problem}")
    out.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env.setdefault("DISPLAY", ":0")

    t_matches = time.monotonic()
    if not args.skip_matches:
        todo = []
        for tag, brain_b in (("match1", wss["main"]), ("match2", wss["pr"])):
            if match_complete(out, tag):
                log(f"{tag}: reusing the finished match in {out} ({tag}_1.json, trace, state log)")
                continue
            if set_aside(out, tag):
                log(f"{tag}: partial outputs from an earlier run moved aside as {tag}_1*.failed")
            todo.append((tag, brain_b))
        if todo:
            ba.sim("down", check=False, env=env)
        for tag, brain_b in todo:
            try:
                play(tag, brain_b, args, wss["main"], out, env, workspaces)
            except BaseException:   # SystemExit, Ctrl-C: keep the evidence, free the names for a rerun
                moved = set_aside(out, tag)
                log(f"{tag} failed: partial outputs moved aside ({len(moved)} *.failed); rerun to play it again")
                raise
    t_matches = time.monotonic() - t_matches
    for tag in ("match1", "match2"):
        if not (out / f"{tag}_1.trace.jsonl").exists() or not (out / f"{tag}_1.state" / "state.bin").exists():
            raise SystemExit(f"{tag}: no trace or state log in {out}")

    t_render = time.monotonic()
    cmd = [sys.executable, str(HERE / "highlights.py"),
           "--match", str(out / "match1_1"), "--label", f"Match 1: {args.main_label} vs {args.main_label}",
           "--b-name", args.main_label, "--kind", "baseline",
           "--match", str(out / "match2_1"), "--label", f"Match 2: {args.main_label} vs {args.pr_label}",
           "--b-name", args.pr_label, "--kind", "variant",
           "--a-name", args.main_label, "--out", str(out), *rest]
    log("highlights: " + " ".join(shlex.quote(c) for c in cmd[1:]))
    rc = subprocess.run(cmd, env=env).returncode
    log(f"matches {t_matches:.0f} s, highlights {time.monotonic() - t_render:.0f} s")
    if rc:
        raise SystemExit(f"highlights.py failed ({rc})")
    log(f"done: {out / 'highlights.mp4'}, {out / 'summary.md'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
