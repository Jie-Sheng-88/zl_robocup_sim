#!/usr/bin/env python3
"""Before/after scenario test of a brain change in one command (runs on the HOST; needs docker, ffmpeg, a display).

  python3 tools/strategy/before_after.py --scenarios tools/strategy/scenarios/goal_side_orbit.yaml \\
      --before ../brain_main --after ../brain_pr --before-label main --after-label "PR #9" --repeat 2

For each side (before, then after): `docker/sim.sh down`, `docker/sim.sh up --robots ... --brain-ws-a WS --brain-ws-b WS
--no-layout` (the sim's window is needed for recording, so a DISPLAY is needed; default :0), a check that every
brain process really runs from WS, then scenario.py with --record. Then side_by_side.py joins the clips and
summary.md (a table to paste into a PR comment) is written. The sim is left up on the AFTER brain.

Output folder (default results/before_after/<file stem>_<timestamp>): before/ and after/ (clips, sidecars,
runs.jsonl, scenario.log), side_by_side.mp4, summary.md. The folder must be under this repo (the container mounts it);
the brain workspaces must be built and under ZL_WORKSPACES (default: this repo's parent folder).
"""
from __future__ import annotations

import argparse
import os
import re
import shlex
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
SIM = ROOT / "docker" / "sim.sh"
CTR_ROOT = "/ws/zl_robocup_sim"
BUILD_HINT = "docker/sim.sh build-brain {ws} --cmake-args -DENABLE_RERUN=OFF"
sys.path.insert(0, str(HERE))
import scenario as sc_mod  # noqa: E402
import side_by_side  # noqa: E402


# ---- pure helpers (unit tested) ----------------------------------------------------------------------------------
def workspaces_root(env: dict | None = None) -> Path:
    env = os.environ if env is None else env
    return Path(env.get("ZL_WORKSPACES") or ROOT.parent).resolve()


def ws_problem(ws: str | Path, root: Path, need_built: bool = True) -> str | None:
    """Why a brain workspace cannot be used (None if fine): not under the mounted folder, or not built."""
    p = Path(ws).resolve()
    if root != p and root not in p.parents:
        return (f"{p} is not under {root}, the folder mounted into the container (ZL_WORKSPACES, default: this "
                f"repo's parent folder). Move or check out the workspace there, or set ZL_WORKSPACES to a folder "
                f"that contains it and recreate the container (docker/sim.sh stop).")
    if need_built and not (p / "install" / "setup.bash").exists():
        return (f"{p} has no install/setup.bash: build it with `{BUILD_HINT.format(ws=p)}` "
                "(-DENABLE_RERUN=OFF because the build.sh of some brain workspaces forces an optional Rerun C++ "
                "recorder that the container image does not have), or run this tool with --build.")
    return None


def slug(text: str) -> str:
    return re.sub(r"[^A-Za-z0-9_.-]+", "-", text).strip("-") or "x"


def container_path(p: Path, workspaces: Path) -> str:
    """Path of a host file as the container sees it: the repo is /ws/zl_robocup_sim, workspaces keep their path."""
    p = p.resolve()
    if ROOT == p or ROOT in p.parents:
        return f"{CTR_ROOT}/{p.relative_to(ROOT)}"
    if workspaces == p or workspaces in p.parents:
        return str(p)
    raise SystemExit(f"{p} is neither under this repo nor under {workspaces}: the container cannot see it")


def exe_problems(exes: list[str], ws: str | Path) -> list[str]:
    """Brain executables (readlink of /proc/PID/exe) that do not come from the workspace; none at all is a problem."""
    root = str(Path(ws).resolve()) + "/"
    if not exes:
        return ["no brain_node process is running"]
    return [e for e in exes if not e.startswith(root)]


def cell(text: str) -> str:
    return str(text).replace("|", "\\|").replace("\n", " ")


def run_result(row: dict | None) -> str:
    if row is None:
        return "(no run)"
    return row["result"] + (" (error)" if "error" in row else "")


def run_numbers(row: dict | None) -> str:
    if row is None:
        return "-"
    return row.get("summary") or row.get("error") or "-"


def build_summary(doc: dict, stem: str, before: dict, after: dict, runs_before: list[dict],
                  runs_after: list[dict]) -> str:
    """Markdown for a PR comment. before / after: dict(label, ws (folder name), commit). Runs: JSONL rows, each with
    scenario, n, result, summary (or error)."""
    def index(rows):
        return {(r["scenario"], r.get("n", 1)): r for r in rows}
    ib, ia = index(runs_before), index(runs_after)
    keys = list(dict.fromkeys([(r["scenario"], r.get("n", 1)) for r in runs_before]
                              + [(r["scenario"], r.get("n", 1)) for r in runs_after]))
    out = [f"## Before/after scenario test: {stem}", ""]
    if doc.get("description"):
        out += [doc["description"].strip(), ""]
    out += ["| side | label | workspace | commit |", "|---|---|---|---|",
            f"| before | {cell(before['label'])} | {cell(before['ws'])} | `{cell(before['commit'])}` |",
            f"| after | {cell(after['label'])} | {cell(after['ws'])} | `{cell(after['commit'])}` |", ""]
    out += [f"| scenario | run | before ({cell(before['label'])}) | after ({cell(after['label'])}) | key numbers |",
            "|---|---|---|---|---|"]
    for name, n in keys:
        rb, ra = ib.get((name, n)), ia.get((name, n))
        out.append(f"| {cell(name)} | {n} | {run_result(rb)} | {run_result(ra)} | "
                   f"before: {cell(run_numbers(rb))}<br>after: {cell(run_numbers(ra))} |")
    for label, rows in ((before["label"], runs_before), (after["label"], runs_after)):
        ok = sum(1 for r in rows if r["result"] == "PASS")
        graded = sum(1 for r in rows if r["result"] != "WATCH")
        out.append("")
        out.append(f"{label}: {ok}/{graded} graded runs PASS" if graded else f"{label}: {len(rows)} runs, no verdict (watch)")
    descs = [(s["name"], s["desc"]) for s in doc["scenarios"].values() if s["desc"]]
    if descs:
        out += ["", "Scenarios:", ""] + [f"- `{n}`: {d}" for n, d in descs]
    out += ["", "Verdicts: PASS / FAIL by the scenario's check; INCONCLUSIVE = the brain handed to the kick before "
            "the behaviour could be seen; WATCH = no verdict, look at the video. The sim is not deterministic, so "
            "look at all runs, not one.", ""]
    return "\n".join(out)


def read_jsonl(path: Path) -> list[dict]:
    import json
    rows = []
    try:
        for line in path.read_text().splitlines():
            if line.strip():
                rows.append(json.loads(line))
    except (OSError, ValueError):
        pass
    return rows


# ---- orchestration -----------------------------------------------------------------------------------------------
def sim(*args: str, check: bool = True, capture: bool = False, env: dict | None = None):
    return subprocess.run([str(SIM), *args], check=check, text=True, env=env,
                          stdout=subprocess.PIPE if capture else None, stderr=subprocess.STDOUT if capture else None)


def brain_exes(env: dict) -> list[str]:
    cmd = 'for p in $(pgrep -x brain_node); do readlink /proc/$p/exe; done'
    r = sim("exec", cmd, check=False, capture=True, env=env)
    return [l.strip() for l in (r.stdout or "").splitlines() if l.strip().startswith("/")]


def verify_brains(ws: str, env: dict, tries: int = 10) -> list[str]:
    exes: list[str] = []
    for _ in range(tries):
        exes = brain_exes(env)
        if exes:
            break
        time.sleep(2)
    bad = exe_problems(exes, ws)
    if bad:
        raise SystemExit(f"the running brain is not from {ws}: {bad}")
    return exes


def run_side(side: str, label: str, ws: str, args, out: Path, scen_file: Path, workspaces: Path, env: dict) -> int:
    print(f"\n=== {side}: {label} ({ws}) ===", flush=True)
    sim("down", env=env)
    sim("up", "--robots", args.robots, "--brain-ws-a", ws, "--brain-ws-b", ws, "--no-layout", env=env)
    exes = verify_brains(ws, env)
    print(f"[before_after] {len(exes)} brain process(es), all from {ws}", flush=True)
    d = out / side
    d.mkdir(parents=True, exist_ok=True)
    cmd = (f"cd {CTR_ROOT} && python3 tools/strategy/scenario.py {shlex.quote(container_path(scen_file, workspaces))}"
           f" {shlex.quote(args.only or 'all')} --repeat {args.repeat} --record {shlex.quote(container_path(d, workspaces))}"
           f" --label {side} --brain-ws {shlex.quote(ws)}"
           f" --out {shlex.quote(container_path(d / 'runs.jsonl', workspaces))}")
    with (d / "scenario.log").open("w") as log:
        p = subprocess.Popen([str(SIM), "exec", cmd], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env)
        for line in p.stdout:
            sys.stdout.write(line)
            log.write(line)
        return p.wait()


def git_commit(ws: str) -> str:
    r = subprocess.run(["git", "-C", ws, "log", "--oneline", "-1"], capture_output=True, text=True)
    return r.stdout.strip() or "(not a git checkout)"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--scenarios", required=True, help="scenario file (YAML, see docs/strategy-testing.md)")
    ap.add_argument("--before", required=True, help="brain workspace of the baseline (built)")
    ap.add_argument("--after", required=True, help="brain workspace with the change (built)")
    ap.add_argument("--before-label", default="before")
    ap.add_argument("--after-label", default="after")
    ap.add_argument("--robots", default=None, help="robots to start, space separated (default: robots_needed of the file)")
    ap.add_argument("--repeat", type=int, default=1)
    ap.add_argument("--only", default=None, help="run just this scenario")
    ap.add_argument("--out", default=None, help="output folder (default results/before_after/<file stem>_<timestamp>)")
    ap.add_argument("--build", action="store_true", help=f"build both workspaces first ({BUILD_HINT.format(ws='WS')})")
    args = ap.parse_args()

    scen_file = Path(args.scenarios).resolve()
    try:
        doc = sc_mod.load_scenarios(scen_file)
    except sc_mod.ScenarioError as e:
        raise SystemExit(f"scenario file error: {e}")
    if args.only and args.only not in doc["scenarios"]:
        raise SystemExit(f"--only {args.only!r}: not in the file ({', '.join(doc['scenarios'])})")
    if args.robots is None:
        args.robots = " ".join(doc["robots_needed"])
    workspaces = workspaces_root()
    wss = {"before": str(Path(args.before).resolve()), "after": str(Path(args.after).resolve())}
    for side, ws in wss.items():
        problem = ws_problem(ws, workspaces, need_built=False)
        if problem:
            raise SystemExit(f"--{side}: {problem}")
        if args.build:
            print(f"[before_after] building {side}: {ws}", flush=True)
            sim("build-brain", ws, "--cmake-args", "-DENABLE_RERUN=OFF")
    for side, ws in wss.items():
        problem = ws_problem(ws, workspaces)
        if problem:
            raise SystemExit(f"--{side}: {problem}")
    stem = scen_file.stem
    out = Path(args.out or ROOT / "results/before_after" / f"{stem}_{time.strftime('%Y%m%d_%H%M%S')}").resolve()
    container_path(out, workspaces)   # must be visible in the container
    if not (ROOT == out or ROOT in out.parents):
        raise SystemExit(f"--out {out} must be under {ROOT}: the sim records into it from inside the container")
    out.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env.setdefault("DISPLAY", ":0")

    rcs = {}
    labels = {"before": args.before_label, "after": args.after_label}
    for side in ("before", "after"):
        rcs[side] = run_side(side, labels[side], wss[side], args, out, scen_file, workspaces, env)

    video = out / "side_by_side.mp4"
    r = subprocess.run([sys.executable, str(HERE / "side_by_side.py"), str(out / "before"), str(out / "after"),
                        "--left-label", args.before_label, "--right-label", args.after_label, "-o", str(video)])
    if r.returncode:
        print(f"[before_after] WARNING: side_by_side.py failed ({r.returncode}); no video", file=sys.stderr)
    info = {s: dict(label=labels[s], ws=Path(wss[s]).name, commit=git_commit(wss[s])) for s in wss}
    only = {args.only: doc["scenarios"][args.only]} if args.only else doc["scenarios"]
    md = build_summary(dict(doc, scenarios=only), stem, info["before"], info["after"],
                       read_jsonl(out / "before" / "runs.jsonl"), read_jsonl(out / "after" / "runs.jsonl"))
    (out / "summary.md").write_text(md)
    print(f"\n[before_after] video:   {video if video.exists() else '(none)'}")
    print(f"[before_after] summary: {out / 'summary.md'}")
    print(f"[before_after] clips + runs.jsonl + scenario.log: {out / 'before'}, {out / 'after'}")
    print(f"[before_after] scenario.py exit status: before {rcs['before']}, after {rcs['after']} "
          "(non-zero = some run failed; read summary.md)")
    print("[before_after] the sim is still up on the AFTER brain; stop it with: docker/sim.sh down")
    return 0


if __name__ == "__main__":
    sys.exit(main())
