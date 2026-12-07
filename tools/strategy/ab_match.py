#!/usr/bin/env python3
"""Play recorded A/B matches (or keeper drills) on this repo's sim with two brain workspaces.

Run from the sim's own environment (ROS 2 Humble, e.g. `docker/sim.sh exec "python3 tools/strategy/ab_match.py ..."`),
the same place `./robocup_sim` runs.
One match:
  1. write runtime/ab_match.roster.yaml (1v1, 2v2, 3v3 or --lineup; passed to each `up` with --roster) and bring
     the sim up without its built-in referee: `up --role control`, `up --role sim --no-match`, then one `up --role brain` with
     --brain-ws-a / --brain-ws-b (team A's robots run workspace A, team B's run workspace B);
  2. start the brains' own GameController receiver (`brain/game_controller_node`, UDP 3838, domain 100) from
     workspace A, plus this repo's referee pieces: referee_ui/app/gc_ui.py (panel on :8090), match_manager.py
     (linesman and ball placement, panel on :8092) and one pose_reporter per robot (the brain's own localisation);
  3. stand the robots up, record a trace (recorder.py), kick off, wait for full time, tear everything down.

  python3 tools/strategy/ab_match.py --brain-a ../brain_feature --brain-b ../brain_main --players 3 --half-minutes 5

Both workspaces must be built already (install/setup.bash) and define the same GameController messages: both
teams read the one /soccer/game_controller topic that A's receiver publishes. --brain-b defaults to --brain-a.

The match is one period of 2 x --half-minutes (the referee has no halves), kicked off automatically
(INITIAL -> READY -> SET -> PLAYING), or by you with --manual on http://localhost:8090.

Keeper drill: --keeper-drill SECS fires a diagonal shot at team A's goal every SECS of open play (keeper_drill.py,
<tag>.shots.jsonl); grade with drill_report.py, compare two keepers with compare.py. --lineup A=goal_keeper leaves
the keeper alone with the shots.

Field: if your brain reads ~/agents/soccer/brain.yaml for the field dimensions, pass
--brain-config tools/strategy/examples/brain_field_adult_size.yaml (copied there before the brains start).

--seed N fixes the spawn poses (`up --seed N`) and, in a keeper drill, the shot stream (default: the match index).
--statelog also logs the sim state (/sim/statelog) from kick-off to the end into <tag>_<n>.state/, for
highlights.py / sim_replay to render from any camera afterwards.

Outputs per match, in --out-dir (default results/): <tag>_<n>.trace.jsonl + .json (meta), .shots.jsonl (drill),
<tag>_<n>.state/ (--statelog), logs, and a row in <out-dir>/matches.csv.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import shlex
import shutil
import signal
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent  # the sim repo
ROS_SETUP = "/opt/ros/humble/setup.bash"
GC_MSGS = ("GameControlData.msg", "TeamInfo.msg", "RobotInfo.msg")
GC_MSG_DIR = "src/interface/game_controller_interface/msg"
GC_NODE = "install/brain/lib/brain/game_controller_node"
BRAIN_YAML = Path.home() / "agents/soccer/brain.yaml"

ROSTERS = {
    1: [("robot_02", "A", 2, "striker"), ("robot_05", "B", 2, "striker")],
    2: [("robot_01", "A", 1, "goal_keeper"), ("robot_02", "A", 2, "striker"),
        ("robot_04", "B", 1, "goal_keeper"), ("robot_05", "B", 2, "striker")],
    3: [("robot_01", "A", 1, "goal_keeper"), ("robot_02", "A", 2, "striker"), ("robot_03", "A", 3, "striker"),
        ("robot_04", "B", 1, "goal_keeper"), ("robot_05", "B", 2, "striker"), ("robot_06", "B", 3, "striker")],
}
ROLES = ("goal_keeper", "striker")
GC_UI = ROOT / "referee_ui/app"
GC_UI_URL = "http://127.0.0.1:8090"
QUICK_SPOTS = {"goal_keeper": [(-6.5, 0.0)], "striker": [(-2.0, 1.5), (-2.0, -1.5), (-3.5, 0.0)]}  # own frame

PROCS: list[subprocess.Popen] = []  # helper processes this script started (killed at teardown)


def log(msg: str) -> None:
    print(f"[ab_match] {time.strftime('%H:%M:%S')} {msg}", flush=True)


def parse_lineup(specs: list[str]) -> list[tuple[str, str, int, str]]:
    """["A=goal_keeper", "B=striker,striker"] -> roster rows. A team's robots are robot_01-03 (B: robot_04-06) with
    player numbers 1-3; a goal_keeper takes number 1 and strikers fill 2, 3 (then 1), as in ROSTERS. A team left out
    has no robots (e.g. just "A=goal_keeper" for a keeper on its own)."""
    teams = {}
    for spec in specs:
        team, _, roles = spec.partition("=")
        team = team.strip().upper()
        roles = [r.strip() for r in roles.split(",") if r.strip()]
        if team not in ("A", "B") or team in teams or not 1 <= len(roles) <= 3 or set(roles) - set(ROLES) \
                or roles.count("goal_keeper") > 1:
            raise SystemExit(f"bad --lineup {spec!r}: want A=... and B=..., 1-3 of {'/'.join(ROLES)}, one keeper at most")
        teams[team] = roles
    if not teams:
        raise SystemExit("--lineup needs a team, e.g. --lineup A=goal_keeper B=striker,striker")
    rows = []
    for team, roles in sorted(teams.items()):
        free = [2, 3, 1]
        if "goal_keeper" in roles:
            free.remove(1)
        for role in sorted(roles, key=lambda r: r != "goal_keeper"):
            pid = 1 if role == "goal_keeper" else free.pop(0)
            rows.append((f"robot_0{pid + (3 if team == 'B' else 0)}", team, pid, role))
    return rows


def team_ids(roster: list) -> dict[str, int]:
    """Team numbers as the launcher gives them: A is 29; B is 39 (mixed_b_team_id) when both teams play, else 30."""
    return {"A": 29, "B": 39 if {r[1] for r in roster} == {"A", "B"} else 30}


def write_roster(roster: list, path: Path) -> None:
    lines = ["# Written by tools/strategy/ab_match.py (under runtime/, gitignored).",
             "match:", "  team_a_id: 29", "  team_b_id: 30", "  players_per_team: 3", "", "robots:"]
    for name, team, pid, role in roster:
        lines.append(f"  - {{name: {name}, team: {team}, player_id: {pid}, role: {role}, enabled: true, "
                     f"control_host: sim-host, brain_host: sim-host}}")
    path.write_text("\n".join(lines) + "\n")


def brain_label(path: Path) -> str:
    """folder@sha (+ '*' when dirty), for the trace meta and the CSV."""
    def git(*args: str) -> str:
        return subprocess.run(["git", "-C", str(path), *args], text=True, capture_output=True).stdout.strip()
    sha = git("rev-parse", "--short", "HEAD")
    dirty = "*" if git("status", "--porcelain", "--untracked-files=no") else ""
    return f"{path.name}@{sha}{dirty}" if sha else path.name


# ---- ROS environment for helper processes -----------------------------------------------------------------------
def run_env(dom: int) -> str:
    """Shell prefix: ROS 2 + this repo's install, on the active run's DDS setup, domain `dom`."""
    try:
        run_id = json.loads((ROOT / "runtime/active.json").read_text())["run_id"]
    except (OSError, ValueError, KeyError):
        raise SystemExit("no active run (runtime/active.json): is the sim up?")
    run = ROOT / "runtime" / run_id
    return (f"source {ROS_SETUP}; source {ROOT}/install/setup.bash; "
            f"export ROS_DOMAIN_ID={dom} RMW_IMPLEMENTATION=rmw_cyclonedds_cpp "
            f"CYCLONEDDS_URI=file://{run}/dds/dds.xml ROS_HOME={run}/ros_home ROS_LOG_DIR={run}/ros_log; "
            f"unset ROS_LOCALHOST_ONLY; ")


def bg(cmd: str, logfile: Path, dom: int, overlay: Path | None = None) -> None:
    """Start a detached helper process on the active run's DDS setup. overlay: a brain workspace sourced on top
    (its messages, e.g. /soccer/game_controller, are the ones to decode)."""
    pre = f"source {overlay}/install/setup.bash; " if overlay else ""
    f = open(logfile, "w")
    PROCS.append(subprocess.Popen(["bash", "-c", run_env(dom) + pre + f"exec {cmd}"], cwd=ROOT, stdout=f,
                                  stderr=subprocess.STDOUT, start_new_session=True))


def fg(cmd: str, dom: int) -> subprocess.CompletedProcess:
    return subprocess.run(["bash", "-c", run_env(dom) + cmd], cwd=ROOT, text=True, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT)


def stop_helpers(sig: int) -> None:
    for p in PROCS:
        try:
            os.killpg(p.pid, sig)
        except (ProcessLookupError, PermissionError):
            pass


def sim(*args: str, check: bool = True) -> str:
    """./robocup_sim <args> from the repo root; its output (stdout + stderr)."""
    p = subprocess.run([str(ROOT / "robocup_sim"), *args], cwd=ROOT, text=True, stdout=subprocess.PIPE,
                       stderr=subprocess.STDOUT)
    if check and p.returncode != 0:
        raise SystemExit(f"robocup_sim {' '.join(args)} failed ({p.returncode}):\n{p.stdout[-2000:]}")
    return p.stdout


# ---- brain workspaces -------------------------------------------------------------------------------------------
def gc_layout(msg_dir: Path) -> tuple[str, ...]:
    """The game_controller_interface message definitions in msg_dir, comments and blank lines dropped."""
    def fields(name: str) -> str:
        f = msg_dir / name
        lines = (ln.split("#", 1)[0].strip() for ln in f.read_text().splitlines()) if f.is_file() else ()
        return "\n".join(ln for ln in lines if ln)
    return tuple(fields(n) for n in GC_MSGS)


def check_brains(brain_a: Path, brain_b: Path) -> None:
    """Both teams read the one /soccer/game_controller topic, published by brain A's game_controller_node, so both
    must define the same GameController messages; raises SystemExit otherwise."""
    for b in dict.fromkeys((brain_a, brain_b)):
        if not (b / "install/setup.bash").is_file():
            raise SystemExit(f"brain workspace not built: {b / 'install/setup.bash'} is missing")
    la, lb = (gc_layout(b / GC_MSG_DIR) for b in (brain_a, brain_b))
    if any(la) and la != lb:
        raise SystemExit(f"{brain_a.name} and {brain_b.name} define different GameController messages ({GC_MSG_DIR}): "
                         f"both teams read one /soccer/game_controller topic, so bring the older one up to date")
    if not (brain_a / GC_NODE).is_file():
        raise SystemExit(f"{brain_a} has no {GC_NODE} (the brains' GameController receiver); use a newer workspace as A")


# ---- referee panel ----------------------------------------------------------------------------------------------
def ui(cmd: dict | None = None) -> dict:
    """GET the referee_ui snapshot, or POST a command to it; {} when it doesn't answer."""
    try:
        if cmd is None:
            req = urllib.request.Request(GC_UI_URL + "/api/snapshot")
        else:
            req = urllib.request.Request(GC_UI_URL + "/api/command", data=json.dumps(cmd).encode(),
                                         headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=2.0) as r:
            return json.loads(r.read() or b"{}")
    except (OSError, ValueError):
        return {}


def start_referee(a, out_dir: Path, tag: str) -> None:
    """referee_ui + match_manager + one pose_reporter per robot (see the module docstring)."""
    ids = team_ids(a.roster)
    bg(f"python3 {GC_UI}/gc_ui.py --target 127.0.0.1 --port 3838 --team-id {ids['A']} "
       f"--opponent-team-id {ids['B']} --players-per-team 3 --quiet", out_dir / f"{tag}.referee_ui.log", 100)
    names = " ".join(r[0] for r in a.roster)
    # match_manager decodes /soccer/game_controller with the brain's messages
    bg(f"python3 {GC_UI}/match_manager.py --robots {names} --our-side a --referee-url {GC_UI_URL}",
       out_dir / f"{tag}.match_manager.log", 10, overlay=a.brain_a)
    for name, team, pid, _role in a.roster:
        brain = a.brain_a if team == "A" else a.brain_b
        bg(f"python3 {GC_UI}/pose_reporter.py --target 127.0.0.1 --team-id {ids[team]} "
           f"--player-id {pid} --robot-name {name} --suffix /{name} --print-every 60",
           out_dir / f"{tag}.pose_{name}.log", 100, overlay=brain)
    if a.viewer and not a.no_layout and os.environ.get("DISPLAY"):
        # the 3D viewer beside the referee panels (as `./robocup_sim up` does)
        f = open(out_dir / f"{tag}.layout.log", "w")
        PROCS.append(subprocess.Popen([sys.executable, str(ROOT / "tools/viewer_layout.py")], cwd=ROOT, stdout=f,
                                      stderr=subprocess.STDOUT, start_new_session=True))


def quick_place(a) -> None:
    """--quick: every robot straight onto its spot, facing the far goal: a keeper on its goal line's middle, strikers
    in their own half. Each team's own frame (it defends -x) -> world: team A's is rotated 180 deg, team B's is not."""
    used: dict[tuple[str, str], int] = {}
    pubs = []
    for name, team, _pid, role in a.roster:
        k = used.get((team, role), 0)
        used[(team, role)] = k + 1
        x, y = QUICK_SPOTS[role][k]
        wx, wy, th = (-x, -y, math.pi) if team == "A" else (x, y, 0.0)
        pubs.append(f"timeout 30 ros2 topic pub -w 1 -t 3 -r 5 /sim/set_robot_pose_{name[-2:]} geometry_msgs/msg/Pose2D "
                    f"{shlex.quote(f'{{x: {wx}, y: {wy}, theta: {th}}}')} > /dev/null &")
    p = fg(" ".join(pubs) + " wait", 10)
    if p.returncode != 0:
        log(f"quick placement failed: {p.stdout[-500:]}")


def statelog(cmd: str, path: Path | None = None) -> None:
    """Publish `start <abs dir>` / `stop` to /sim/statelog (domain 10): the sim logs its state for sim_replay.
    A repeated `start` restarts the log, so this publishes once, after the sim's subscriber is matched."""
    text = f"{cmd} {path}" if path else cmd
    msg = shlex.quote("{data: '" + text + "'}")
    p = fg(f"timeout 20 ros2 topic pub --once -w 1 /sim/statelog std_msgs/msg/String {msg}", 10)
    if p.returncode != 0:
        log(f"statelog {cmd} failed: {p.stdout[-300:]}")
    else:
        log(f"statelog {cmd}" + (f" -> {path}" if path else ""))
    time.sleep(0.5)


def statelog_start(state_dir: Path) -> None:
    """Start the state log and check the sim really began it: state.bin with more than its 12-byte header must appear
    within ~5 s. If not, publish `start` once more (safe: no log exists yet), then fail loudly."""
    for attempt in (1, 2):
        statelog("start", state_dir)
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            f = state_dir / "state.bin"
            if f.exists() and f.stat().st_size > 12:
                return
            time.sleep(0.25)
        log(f"statelog: no records in {state_dir}/state.bin after 5 s (attempt {attempt})")
    raise SystemExit(f"the sim did not start the state log in {state_dir} (no state.bin records after two `start`s); "
                     "is the sim up with a model loaded?")


def kickoff(a) -> None:
    """INITIAL -> READY -> SET -> PLAYING on the panel, as an operator would click it."""
    for state, wait in ((1, a.ready_secs), (2, 5.0), (3, 0.0)):  # READY, SET, PLAYING
        ui({"cmd": "patch", "patch": {"state": state}})
        time.sleep(wait)


# ---- one match --------------------------------------------------------------------------------------------------
def play_one(a, n: int) -> dict:
    t_wall = time.monotonic()
    tag = f"{a.tag}_{n}"
    try:
        _run(a, n, tag)
    finally:  # whatever went wrong (SystemExit, OSError, Ctrl-C): stop the sim and every helper
        teardown()
    out_dir = Path(a.out_dir).resolve()
    js = out_dir / f"{tag}.json"
    doc = json.loads(js.read_text()) if js.exists() else {"meta": {}}
    m = doc.get("meta", {})
    row = {"tag": tag, "players": a.lineup_label, "brain_a": brain_label(a.brain_a), "brain_b": brain_label(a.brain_b),
           "half_minutes": a.half_minutes, "goals_home": m.get("goals_home"), "goals_away": m.get("goals_away"),
           "play_s": m.get("play_s"), "wall_s": round(time.monotonic() - t_wall, 1)}
    log(f"match {tag} done: {row}")
    return row


def _run(a, n: int, tag: str) -> None:
    out_dir = Path(a.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    # its own roster file, passed to every `up` (not roster.local.yaml, which is the user's and robocup_sim reads
    # by default: a plain `./robocup_sim up` afterwards must not inherit this match's line-up)
    roster_path = ROOT / "runtime/ab_match.roster.yaml"
    roster_path.parent.mkdir(parents=True, exist_ok=True)
    write_roster(a.roster, roster_path)
    log(f"wrote {roster_path} ({a.lineup_label})")
    sim("down", check=False)
    PROCS.clear()
    head = [] if a.viewer else ["--headless"]  # --viewer: the MuJoCo window on the host display
    log(f"match {tag}: {a.lineup_label}, half={a.half_minutes} min, "
        f"A={brain_label(a.brain_a)} B={brain_label(a.brain_b)}")
    # --no-match leaves out the built-in referee_ui, match_manager and HL v12 game_controller node
    ros = ("--roster", str(roster_path))
    sim("up", "--role", "control", *ros, *head)
    seed_args = ["--seed", str(a.seed)] if a.seed else []
    sim("up", "--role", "sim", "--no-match", *ros, *head, *seed_args)
    if a.brain_config:
        install_brain_config(a.brain_config)
    brain_args = ["--brain-ws-a", str(a.brain_a)]
    if any(r[1] == "B" for r in a.roster):
        brain_args += ["--brain-ws-b", str(a.brain_b)]
    for team in ("a", "b"):
        for kv in getattr(a, f"brain_param_{team}") or []:
            brain_args += [f"--brain-param-{team}", kv]
    sim("up", "--role", "brain", *ros, *brain_args)
    # the brains' GameController receiver (v20 or v12 on 3838) publishes /soccer/game_controller with their messages
    bg("ros2 run brain game_controller_node --ros-args -p port:=3838 -p enable_ip_white_list:=false",
       out_dir / f"{tag}.receiver.log", 100, overlay=a.brain_a)
    start_referee(a, out_dir, tag)
    if a.keeper_drill:
        (out_dir / f"{tag}.shots.jsonl").unlink(missing_ok=True)
        solo = not any(r[1] == "B" for r in a.roster)  # no opponent: nobody else to wait for at restarts
        keeper = next((r[0] for r in a.roster if r[1] == "A" and r[3] == "goal_keeper"), None)
        bg(f"python3 {HERE}/keeper_drill.py --every {a.keeper_drill} --seed {a.seed or n} "
           f"--speed {shlex.quote(a.shot_speed)} --approach {a.shot_approach} --shots {a.drill_shots}" +
           (f" --only {a.drill_shot_ids}" if a.drill_shot_ids else "") + (" --release-gates " if solo else " ") +
           (f"--quick --keeper {keeper} " if a.quick and keeper else "") +
           f"--out {out_dir}/{tag}.shots.jsonl", out_dir / f"{tag}.shooter.log", 10)
    time.sleep(a.boot_secs)
    if "全部机器人已站立" not in sim("standup", check=False):  # "all robots standing"
        log("standup incomplete; retrying once")
        time.sleep(5)
        sim("standup", check=False)
    meta = {"profile": "z01", "match": n, "seed": a.seed or n, "half_minutes": a.half_minutes, "players": a.players,
            "lineup": a.lineup_label, "home_brain": brain_label(a.brain_a), "away_brain": brain_label(a.brain_b),
            "home_brain_path": str(a.brain_a), "away_brain_path": str(a.brain_b)}
    state_dir = out_dir / f"{tag}.state"
    if a.statelog:
        meta["statelog_dir"] = str(state_dir)
    # the recorder reads the score off /soccer/game_controller: decode it with the brains' messages
    bg(f"python3 {HERE}/recorder.py --roster {roster_path} --out {out_dir}/{tag} --meta {shlex.quote(json.dumps(meta))}",
       out_dir / f"{tag}.rec.log", 10, overlay=a.brain_a)
    time.sleep(2.0)
    log("referee panel: http://localhost:8090 (match manager: http://localhost:8092)")
    ui({"cmd": "patch", "patch": {"secs_remaining": int(2 * a.half_minutes * 60)}})  # one period
    # each goal can hold READY for the referee's 30 s "robots in place" fallback
    limit = 2 * a.half_minutes * 60 + a.ready_secs + 600 + a.timeout_extra
    if a.keeper_drill:  # each drill shot can be a goal, and each goal a READY of up to 30 s
        limit += 45 * 2 * a.half_minutes * 60 / a.keeper_drill
    if a.manual:
        limit = 24 * 3600.0
        log("--manual: run the match from the panel; it ends at FINISHED with 0 s left, or Ctrl-C")
    elif a.quick:
        quick_place(a)
        time.sleep(1.0)
        if a.statelog:
            statelog_start(state_dir)
        ui({"cmd": "patch", "patch": {"state": 3}})  # straight to PLAYING
    else:
        if a.statelog:
            statelog_start(state_dir)
        kickoff(a)
    deadline = time.monotonic() + limit
    last, shots_done = "", None
    shots_file = out_dir / f"{tag}.shots.jsonl"
    while time.monotonic() < deadline:
        if a.drill_shots:  # ends after the last shot has had time to play out (the report follows it for 5 s)
            fired = sum(1 for _ in open(shots_file)) if shots_file.exists() else 0
            if fired >= a.drill_shots:
                shots_done = shots_done or time.monotonic()
                if time.monotonic() - shots_done > 6.0:
                    log(f"all {fired} drill shots done")
                    break
        snap = ui()
        if snap.get("state_name") == "FINISHED" and snap.get("secs_remaining") == 0:
            break
        if snap:
            line = (f"{snap.get('secs_remaining')}s left {snap.get('our_score')}-{snap.get('opp_score')} "
                    f"{snap.get('state_name')}/{snap.get('secondary_name')}")
            if line != last:
                log(line)
                last = line
        time.sleep(5)
    else:
        log(f"timeout after {limit:.0f} s")
    if a.statelog:
        statelog("stop")
    if a.drill_shots:
        fired = sum(1 for _ in open(shots_file)) if shots_file.exists() else 0
        if fired < a.drill_shots:
            log(f"WARNING: only {fired} of {a.drill_shots} drill shots were fired before the match ended; "
                f"the results cover fewer shots than asked for")


_BRAIN_YAML_STATE: dict = {}


def install_brain_config(config: Path) -> None:
    """Copy config to ~/agents/soccer/brain.yaml; an existing, different file is kept as brain.yaml.bak and put back
    by restore_brain_config() at teardown."""
    bak = BRAIN_YAML.with_name(BRAIN_YAML.name + ".bak")
    BRAIN_YAML.parent.mkdir(parents=True, exist_ok=True)
    if not _BRAIN_YAML_STATE:
        existed = BRAIN_YAML.exists()
        differs = existed and BRAIN_YAML.read_bytes() != config.read_bytes()
        _BRAIN_YAML_STATE.update(existed=existed, backed_up=False)
        if differs:
            if bak.exists():
                log(f"WARNING: {bak} already exists (a crashed run?); not overwriting it, {BRAIN_YAML} will not be restored")
            else:
                shutil.copyfile(BRAIN_YAML, bak)
                _BRAIN_YAML_STATE["backed_up"] = True
                log(f"saved the existing {BRAIN_YAML} as {bak}; it is restored when the run ends")
    shutil.copyfile(config, BRAIN_YAML)
    log(f"copied {config} -> {BRAIN_YAML}")


def restore_brain_config() -> None:
    if not _BRAIN_YAML_STATE:
        return
    bak = BRAIN_YAML.with_name(BRAIN_YAML.name + ".bak")
    try:
        if _BRAIN_YAML_STATE["backed_up"]:
            os.replace(bak, BRAIN_YAML)
            log(f"restored {BRAIN_YAML}")
        elif not _BRAIN_YAML_STATE["existed"]:
            BRAIN_YAML.unlink(missing_ok=True)
    except OSError as e:
        log(f"could not restore {BRAIN_YAML}: {e}")
    _BRAIN_YAML_STATE.clear()


def teardown() -> None:
    """Stop helpers and the sim. Safe to call twice and from failure paths; a second Ctrl-C is ignored meanwhile."""
    old = {s: signal.signal(s, signal.SIG_IGN) for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    try:
        if PROCS:
            stop_helpers(signal.SIGINT)  # the recorder writes its .json on SIGINT
            time.sleep(3)
        try:
            sim("down", check=False)
        except (OSError, SystemExit) as e:
            log(f"robocup_sim down failed: {e}")
        stop_helpers(signal.SIGKILL)
        PROCS.clear()
        restore_brain_config()
    finally:
        for s, h in old.items():
            signal.signal(s, h)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--players", type=int, choices=sorted(ROSTERS), default=3, help="per team")
    ap.add_argument("--lineup", nargs="+", metavar="TEAM=ROLES",
                    help="uneven teams instead of --players, e.g. A=goal_keeper B=striker,striker; "
                         "a team left out has no robots (A=goal_keeper: the keeper alone)")
    ap.add_argument("--half-minutes", type=float, default=10.0)
    ap.add_argument("--matches", type=int, default=1)
    ap.add_argument("--viewer", action="store_true",
                    help="open the MuJoCo window (needs a display), arranged beside the referee panels")
    ap.add_argument("--no-layout", action="store_true",
                    help="with --viewer: leave the windows where they open (no tools/viewer_layout.py)")
    ap.add_argument("--brain-a", type=Path, required=True, help="team A (home) brain workspace (built)")
    ap.add_argument("--brain-b", type=Path, default=None, help="team B (away) brain workspace (default: --brain-a)")
    ap.add_argument("--brain-param-a", action="append", default=None, metavar="KEY=VALUE",
                    help="brain parameter override for team A only (repeat), e.g. RLVisionKick.enableAutoVisualKick=false")
    ap.add_argument("--brain-param-b", action="append", default=None, metavar="KEY=VALUE",
                    help="same, for team B only")
    ap.add_argument("--brain-config", type=Path, default=None, metavar="FILE",
                    help="copied to ~/agents/soccer/brain.yaml before the brains start, e.g. "
                         "tools/strategy/examples/brain_field_adult_size.yaml (default: that file is left alone)")
    ap.add_argument("--manual", action="store_true", help="don't kick off; run the whole match from the panel")
    ap.add_argument("--keeper-drill", type=float, default=0.0, metavar="SECS",
                    help="every SECS of open play, a diagonal shot at team A's goal (0 = off)")
    ap.add_argument("--quick", action="store_true",
                    help="robots straight onto their spots (team A's keeper in its goal) and straight to PLAYING, "
                         "no READY/SET walk; in a keeper drill, also after each goal")
    ap.add_argument("--drill-shots", type=int, default=0, metavar="N",
                    help="keeper drill: end the match after N shots, or when the clock runs out (warns if fewer were "
                         "fired). Match n uses seed n, so every keeper faces the same N shots; the clock is "
                         "stretched to fit, with a margin")
    ap.add_argument("--drill-shot-ids", default="", metavar="N,N,...",
                    help="keeper drill: fire just these shot numbers of each match's seed (match n uses seed n), e.g. to replay "
                         "chosen shots")
    ap.add_argument("--shot-approach", type=float, default=1.5, metavar="M_S",
                    help="keeper drill: speed the ball is rolled to each shot's start, m/s (0 = placed there at once)")
    ap.add_argument("--shot-speed", default="4-6", metavar="SPEED",
                    help="keeper drill shot speed, m/s: 5 (fixed), 3-6 (random in range) or 2,3,4,5 (each in turn, "
                         "once from each side) (default 4-6)")
    ap.add_argument("--seed", type=int, default=0, metavar="N",
                    help="fixed spawn poses (`up --seed N`) and, in a keeper drill, the shot stream (default: random "
                         "spawn; the drill uses the match index)")
    ap.add_argument("--statelog", action="store_true",
                    help="log the sim state to <out-dir>/<tag>_<n>.state/ from kick-off to the end (/sim/statelog; "
                         "model.mjb is ~180 MB per match); render it with highlights.py / sim_replay")
    ap.add_argument("--ready-secs", type=float, default=20.0)
    ap.add_argument("--boot-secs", type=float, default=8.0, help="wait after up before standup")
    ap.add_argument("--timeout-extra", type=float, default=180.0)
    ap.add_argument("--tag", default="ab")
    ap.add_argument("--out-dir", default=str(ROOT / "results"))
    a = ap.parse_args()
    a.roster = parse_lineup(a.lineup) if a.lineup else ROSTERS[a.players]
    a.players = a.players if not a.lineup else None
    n_a = sum(r[1] == "A" for r in a.roster)
    a.lineup_label = f"{n_a}v{len(a.roster) - n_a}"
    if a.drill_shot_ids:
        a.drill_shots = len(a.drill_shot_ids.split(","))
    if a.drill_shots:
        if not a.keeper_drill:
            ap.error("--drill-shots needs --keeper-drill SECS")
        # room for every shot (gap + roll-in + settle + play-out, generously) on one clock
        a.half_minutes = max(a.half_minutes, 1.5 * a.drill_shots * (a.keeper_drill + 8.0) / 120.0)
    if a.keeper_drill and not any(r[1] == "A" and r[3] == "goal_keeper" for r in a.roster):
        ap.error("--keeper-drill needs a team A goal_keeper in the roster")
    if (Path(a.out_dir) / f"{a.tag}_1.trace.jsonl").exists():  # never overwrite an earlier run's traces
        a.tag = f"{a.tag}_{time.strftime('%Y%m%d_%H%M%S')}"
    a.brain_a = a.brain_a.expanduser().resolve()
    a.brain_b = (a.brain_b or a.brain_a).expanduser().resolve()
    if not any(r[1] == "B" for r in a.roster):
        a.brain_b = a.brain_a  # no team B robots: no workspace needed for it
    if a.brain_config:
        a.brain_config = a.brain_config.expanduser().resolve()
        if not a.brain_config.is_file():
            ap.error(f"--brain-config {a.brain_config}: no such file")
    check_brains(a.brain_a, a.brain_b)

    def on_term(*_):  # SIGTERM / SIGHUP: tear down as on Ctrl-C
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)
    signal.signal(signal.SIGHUP, on_term)
    rows = []
    try:
        for n in range(1, a.matches + 1):
            rows.append(play_one(a, n))
    except KeyboardInterrupt:
        log("interrupted: stopped")  # play_one's finally has torn everything down
        sys.exit(130)
    csv_path = Path(a.out_dir) / "matches.csv"
    if csv_path.exists():  # columns changed since that file was started: keep it aside rather than misalign rows
        with csv_path.open() as f:
            if next(csv.reader(f), None) != list(rows[0]):
                csv_path.rename(csv_path.with_name(f"matches.{time.strftime('%Y%m%d_%H%M%S')}.csv"))
    new = not csv_path.exists()
    with csv_path.open("a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        if new:
            w.writeheader()
        w.writerows(rows)
    log(f"{len(rows)} match(es) -> {csv_path}")


if __name__ == "__main__":
    main()
