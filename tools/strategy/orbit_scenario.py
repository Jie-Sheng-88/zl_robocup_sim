#!/usr/bin/env python3
"""Placement scenarios for the striker's orbit around the ball (Adjust / Chase circle_back).

Teleports one robot and the ball to a start in the robot's OWN field frame (own goal at x = -7, attacking +x),
then watches how the robot circles the ball and reports it: observed orbit direction, whether it went round the
own-goal side, time to get behind the ball, decisions seen, the brain's `adjust5` orbitSign telemetry, wobble.

  python3 tools/strategy/orbit_scenario.py --list
  python3 tools/strategy/orbit_scenario.py all --robot robot_05 --brain-ws /path/to/brain_ws
  docker/sim.sh exec "cd /ws/zl_robocup_sim && python3 tools/strategy/orbit_scenario.py all"

  ... --record DIR [--label NAME]     also record the sim's 3D view of every run (clips + sidecar json, see below)

Needs the sim up with the robot standing and playing. If ROS is not sourced the script re-runs itself under this
repo's ROS environment (see ab_match.py run_env). Domain 10 carries the poses, the ball and the brain strategy; the
brain's /soccer/telemetry/events (domain 100) is read by a helper subprocess (this script with --events-helper) and
is optional: it is rate limited to 5 Hz per path, so treat it as a bonus confirmation.

Frames: team A (robot_01..03) defends +x in the world, so its own frame is the world rotated by 180 deg
(x' = -x, y' = -y, th' = th + pi); team B (robot_04..06) own frame = world. /soccer/ground_truth_pose/<robot> is
already in the robot's own frame for both teams (the sim's relay rotates team A); /sim/ball_pose and the
/sim/set_* topics are in the world.

Recording (--record DIR, a path the sim can write: in the container the repo is /ws/zl_robocup_sim): needs the sim
with its window (not --headless). Per run, `<label>__<scenario>__<n>.mp4` (+ `.json` with scenario, n, label, result,
end, observed, expected, t_behind, wobble) is written; the clip starts when the placement is verified and ends 1.5 s
after the run, and the clip path is in the JSONL row. The view is centred on the ball, looking from the robot's own
goal towards the opponent goal (own goal at the bottom of the image), 4.5 m away, 65 deg down. tools/strategy/
side_by_side.py joins the clips of two brains. There is no randomness: placements, the order (scenario by scenario,
`--repeat` times each) and the ball (at rest) are fixed, so two brains see identical runs; no seed is needed.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import shlex
import signal
import subprocess
import sys
import threading
import time
import urllib.request
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
ROS_SETUP = "/opt/ros/humble/setup.bash"

GOAL_X = 7.0             # goal line |x|
GUARD_ARC = 0.35         # rad: "behind the ball" tolerance around the kick line
BEHIND_RANGE = 0.7       # m
BALL_MOVED_M = 0.3
WOBBLE_DPHI = 0.03       # rad over 0.2 s
SAMPLE_HZ = 10.0
KICK_DECISIONS = ("kick", "auto_visual_kick", "cross", "kickoff_walk")

# name: ball (own frame); the robot starts r metres from the ball at angle phi (seen from the ball), or at
# phi_off from the spot behind the ball (K + pi); it faces the ball. expect: orbit sign (+1 CCW, -1 CW) or "short"
# (the shorter arc to the spot behind the ball).
SCENARIOS = {
    "goal-side-right": dict(ball=(1.0, -2.0), r=0.92, phi=0.2, expect=+1,
                            desc="ahead of the ball on the right side: orbit CCW via the own-goal side "
                                 "(the shorter arc is CW, the old rule)"),
    "goal-side-left": dict(ball=(1.0, 2.0), r=0.92, phi=-0.2, expect=-1,
                           desc="mirror: ahead of the ball on the left side: orbit CW via the own-goal side"),
    "behind-ball": dict(ball=(1.0, -2.0), r=0.6, phi_off=0.7, expect="short",
                        desc="behind the ball, 40 deg off the kick line (under the 60 deg release): shorter-arc correction, no latch, no wobble"),
}


# ---- pure geometry (unit tested) ---------------------------------------------------------------------------------
def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def sign(v: float, eps: float = 0.0) -> int:
    return 1 if v > eps else -1 if v < -eps else 0


def is_team_a(robot: str) -> bool:
    return int(robot.rsplit("_", 1)[1]) <= 3


def own_to_world(team_a: bool, x: float, y: float, th: float) -> tuple[float, float, float]:
    """Own field frame -> world (the 180 deg rotation of team A is its own inverse)."""
    return (-x, -y, wrap(th + math.pi)) if team_a else (x, y, wrap(th))


world_to_own = own_to_world


def kick_dir(ball: tuple[float, float]) -> float:
    """Direction from the ball to the opponent goal centre."""
    return math.atan2(-ball[1], GOAL_X - ball[0])


def behind_angle(ball: tuple[float, float]) -> float:
    """Angle, seen from the ball, of the spot behind it on the kick line."""
    return wrap(kick_dir(ball) + math.pi)


def guard_angle(ball: tuple[float, float]) -> float:
    """Angle, seen from the ball, of the ray towards the own goal centre."""
    return math.atan2(-ball[1], -GOAL_X - ball[0])


def start_pose(sc: dict) -> tuple[tuple[float, float], tuple[float, float, float], float]:
    """(ball, robot pose (x, y, th) facing the ball, start angle phi seen from the ball), own frame."""
    bx, by = sc["ball"]
    phi = wrap(behind_angle(sc["ball"]) + sc["phi_off"]) if "phi_off" in sc else wrap(sc["phi"])
    rx, ry = bx + sc["r"] * math.cos(phi), by + sc["r"] * math.sin(phi)
    return (bx, by), (rx, ry, wrap(phi + math.pi)), phi


def shorter_dir(phi0: float, target: float) -> int:
    """Orbit direction (+1 CCW, -1 CW) of the shorter arc from phi0 to target (the old rule)."""
    return sign(wrap(target - phi0))


def unwrap(seq: list[float]) -> list[float]:
    out: list[float] = []
    for a in seq:
        out.append(a if not out else out[-1] + wrap(a - out[-1]))
    return out


def arrival_index(phis: list[float], target: float, tol: float = GUARD_ARC) -> int | None:
    """First sample within tol of the target angle (None if never)."""
    for i, p in enumerate(phis):
        if abs(wrap(p - target)) < tol:
            return i
    return None


def crossed_guard(phis: list[float], guard: float) -> bool:
    """Did the path phis (angles seen from the ball) pass over the guard ray?"""
    for a, b in zip(phis, phis[1:]):
        d = wrap(b - a)
        g = wrap(guard - a)
        if (d > 0 and 0 <= g <= d) or (d < 0 and d <= g <= 0):
            return True
    return False


def wobble(phis: list[float], target: float, arrival: int | None, step: int = 2) -> tuple[int, float]:
    """(sign reversals of dphi/dt over `step` samples where |dphi| > WOBBLE_DPHI, max |phi - target| after arrival)."""
    signs = []
    for i in range(len(phis) - step):
        d = wrap(phis[i + step] - phis[i])
        if abs(d) > WOBBLE_DPHI:
            signs.append(sign(d))
    rev = sum(1 for a, b in zip(signs, signs[1:]) if a != b)
    after = max((abs(wrap(p - target)) for p in phis[arrival:]), default=0.0) if arrival is not None else 0.0
    return rev, after


MOVED_PHI = 0.1          # rad: the robot must have orbited at least this much for behind-ball to count


def analyse(sc: dict, rows: list[dict], events: list[int], end: str = "timeout") -> dict:
    """rows: dicts with t, robot (x, y, th), ball (x, y), dec; events: adjust5 orbitSign values seen;
    end: why the run stopped ("behind", "timeout" or "decision:<dec>").
    result: PASS | FAIL | INCONCLUSIVE (behind-ball only: the brain handed to the kick before Adjust moved)."""
    ball0, _, phi0 = start_pose(sc)
    target, guard = behind_angle(ball0), guard_angle(ball0)
    phis = [math.atan2(r["robot"][1] - ball0[1], r["robot"][0] - ball0[0]) for r in rows]
    arr = arrival_index(phis, target)
    upto = phis if arr is None else phis[:arr + 1]
    uw = unwrap(upto)
    net = (uw[-1] - uw[0]) if uw else 0.0
    direction = sign(net, 0.02)
    short = shorter_dir(phi0, target)
    rev, after = wobble(phis, target, arr)
    decs: dict[str, int] = {}
    for r in rows:
        if r["dec"]:
            decs[r["dec"]] = decs.get(r["dec"], 0) + 1
    signs: dict[str, int] = {}
    for s in events:
        signs[str(s)] = signs.get(str(s), 0) + 1
    moved = max((math.hypot(r["ball"][0] - ball0[0], r["ball"][1] - ball0[1]) for r in rows), default=0.0)
    crossed = crossed_guard(upto, guard)
    exp = sc["expect"]
    moved_phi = abs(net)
    note = ""
    if exp == "short":
        by_kick = end.startswith("decision:")
        if direction == short and rev <= 2 and (arr is not None or (by_kick and moved_phi >= MOVED_PHI)):
            result = "PASS"
        elif by_kick and moved_phi < MOVED_PHI and arr is None:
            result, note = "INCONCLUSIVE", "handed to the kick before Adjust moved"
        else:
            result = "FAIL"
    else:
        result = "PASS" if direction == exp and crossed and arr is not None else "FAIL"
    return dict(phi0=round(phi0, 3), target=round(target, 3), guard=round(guard, 3), observed=direction,
                expected=exp, shorter=short, goal_side=crossed, t_behind=None if arr is None else rows[arr]["t"],
                decisions=decs, orbit_signs=signs, wobble_reversals=rev, max_dev_after=round(after, 3),
                ball_moved=round(moved, 2), ball_shoved=moved > BALL_MOVED_M, samples=len(rows), end=end,
                moved_phi=round(moved_phi, 3), result=result, note=note, passed=result == "PASS")


# ---- environment -------------------------------------------------------------------------------------------------
def run_env(dom: int) -> str:
    """Shell prefix: ROS 2 + this repo's install, on the active run's DDS setup, domain `dom` (as ab_match.py)."""
    try:
        run_id = json.loads((ROOT / "runtime/active.json").read_text())["run_id"]
    except (OSError, ValueError, KeyError):
        raise SystemExit("no active run (runtime/active.json): is the sim up?")
    run = ROOT / "runtime" / run_id
    return (f"source {ROS_SETUP}; source {ROOT}/install/setup.bash; "
            f"export ROS_DOMAIN_ID={dom} RMW_IMPLEMENTATION=rmw_cyclonedds_cpp "
            f"CYCLONEDDS_URI=file://{run}/dds/dds.xml ROS_HOME={run}/ros_home ROS_LOG_DIR={run}/ros_log; "
            f"unset ROS_LOCALHOST_ONLY; ")


def default_brain_ws() -> str | None:
    if os.environ.get("BRAIN_WS"):
        return os.environ["BRAIN_WS"]
    try:
        m = re.search(r"^\s*brain_ws:\s*(\S+)", (ROOT / "inventory.local.yaml").read_text(), re.M)
        return m.group(1) if m else None
    except OSError:
        return None


def reexec_with_ros(argv: list[str]) -> None:
    cmd = run_env(10) + f"exec python3 {shlex.quote(str(Path(__file__).resolve()))} " + " ".join(map(shlex.quote, argv))
    os.execvpe("bash", ["bash", "-c", cmd], {**os.environ, "ORBIT_REEXEC": "1"})


# ---- events helper (domain 100) ----------------------------------------------------------------------------------
def events_helper() -> None:
    """Print `adjust*` and `Chase4` telemetry events as JSON lines (runs on domain 100 with the brain workspace sourced)."""
    try:
        import rclpy
        from brain.msg import TelemetryEvent
    except ImportError as e:
        print(json.dumps({"error": f"no TelemetryEvent: {e}"}), flush=True)
        return
    rclpy.init()
    node = rclpy.create_node("orbit_scenario_events")

    def on(m):
        if m.path.startswith("adjust") or m.path == "Chase4":
            print(json.dumps({"path": m.path, "text": m.text}), flush=True)
    # the brain publishes best_effort (depth 256): a reliable subscriber would never match it
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    node.create_subscription(TelemetryEvent, "/soccer/telemetry/events", on,
                             QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT))
    print(json.dumps({"ready": True}), flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


class EventStream:
    """Runs the helper and collects (monotonic time, orbitSign) from its lines."""

    def __init__(self, brain_ws: str | None, log: Path | None = None):
        self.log = log
        self.signs: list[tuple[float, int]] = []    # adjust5 "orbitSign = n" (rare: see the docs)
        self.circle: list[tuple[float, int]] = []   # Chase4 "circleBackDir = d"
        self.n_adjust: list[float] = []             # every adjust5 event (proves the stream is alive)
        self.note = "telemetry: off (no --brain-ws)"
        self.proc = None
        if not brain_ws:
            return
        pre = f"source {brain_ws}/install/setup.bash; "
        cmd = run_env(100) + pre + f"exec python3 {shlex.quote(str(Path(__file__).resolve()))} --events-helper"
        errf = open(log, "w") if log else subprocess.DEVNULL
        self.proc = subprocess.Popen(["bash", "-c", cmd], stdout=subprocess.PIPE, stderr=errf, text=True,
                                     start_new_session=True)
        self.note = "telemetry: starting"
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self) -> None:
        for line in self.proc.stdout:
            try:
                d = json.loads(line)
            except ValueError:
                continue
            if "error" in d:
                self.note = "telemetry: " + d["error"]
            elif d.get("ready"):
                self.note = "telemetry: on"
            else:
                now, text = time.monotonic(), d.get("text", "")
                if d.get("path", "").startswith("adjust"):
                    self.n_adjust.append(now)
                m = re.search(r"orbitSign\s*=\s*(-?\d+)", text)
                if m:
                    self.signs.append((now, int(m.group(1))))
                m = re.search(r"circleBackDir\s*=\s*(-?\d+)", text)
                if m:
                    self.circle.append((now, int(m.group(1))))

    def since(self, t0: float) -> list[int]:
        return [s for t, s in self.signs if t >= t0]

    def circle_since(self, t0: float) -> list[int]:
        return [s for t, s in self.circle if t >= t0]

    def adjust_events_since(self, t0: float) -> int:
        return sum(1 for t in self.n_adjust if t >= t0)

    def report(self) -> None:
        """If the helper died, say so and show the tail of its stderr."""
        if self.proc and self.proc.poll() is not None and not self.signs and not self.n_adjust:
            tail = ""
            if self.log:
                try:
                    tail = "".join(self.log.read_text().splitlines(True)[-8:])
                except OSError:
                    pass
            print(f"[orbit] WARNING telemetry helper exited ({self.proc.returncode}); {self.note}\n{tail}", flush=True)

    def close(self) -> None:
        if self.proc:
            try:
                os.killpg(self.proc.pid, 15)
            except (ProcessLookupError, PermissionError):
                pass


# ---- the run -----------------------------------------------------------------------------------------------------
REFEREE_URL = "http://127.0.0.1:8090"   # gc_ui panel (GameController state)
MANAGER_URL = "http://127.0.0.1:8092"   # match_manager panel (linesman, auto referee)
GC_PLAYING = 3
PLACE_TIMEOUT = 2.0      # s: re-publish the placement until the robot / ball are seen there
PLACE_TOL_ROBOT = 0.15   # m
PLACE_TOL_BALL = 0.10    # m
REC_TAIL = 1.5           # s: keep recording this long after a run ends
CAM_DIST, CAM_ELEV = 4.5, -65.0   # recording camera: metres from the ball, degrees (negative = looking down)
MIN_KICK_T = 0.3         # s: a kick decision this early after t0 is not taken as the end of the run


def http_get(url: str) -> dict:
    try:
        with urllib.request.urlopen(url, timeout=1.0) as r:
            return json.loads(r.read())
    except (OSError, ValueError):
        return {}


def http_post(url: str, cmd: dict) -> bool:
    try:
        req = urllib.request.Request(url, data=json.dumps(cmd).encode(), headers={"Content-Type": "application/json"},
                                     method="POST")
        urllib.request.urlopen(req, timeout=1.0).read()
        return True
    except OSError:
        return False


def kick_off_team_id(robot: str) -> int | None:
    """GameController team number of the robot's team (None if the panels are unreachable). The panel's
    `team_id` is the match manager's own side (mode.our_team); the other team is `opponent_team_id`."""
    ref, mm = http_get(REFEREE_URL + "/api/snapshot"), http_get(MANAGER_URL + "/api/snapshot")
    our = (mm.get("mode") or {}).get("our_team")
    if our not in ("A", "B") or not isinstance(ref.get("team_id"), int) or not isinstance(
            ref.get("opponent_team_id"), int):
        return None
    mine = "A" if is_team_a(robot) else "B"
    return ref["team_id"] if our == mine else ref["opponent_team_id"]


def gc_playing(node, robot: str, timeout: float = 10.0) -> str | None:
    """Put the GameController in PLAYING with the robot's team kicking off and wait until the brain shows gc PLAY.
    Returns None when ready, else the failure reason. Never depends on how the previous run ended."""
    import rclpy
    tid = kick_off_team_id(robot)
    if tid is None:
        return "cannot determine the robot's GameController team id (referee :8090 / match manager :8092 unreachable?)"
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        http_post(REFEREE_URL + "/api/command", {"cmd": "patch", "patch": {
            "state": GC_PLAYING, "secondary_state": 0, "kick_off_team": tid}})
        t = time.monotonic() + 0.5
        while time.monotonic() < t:
            rclpy.spin_once(node, timeout_sec=0.05)
        if node.gc.startswith("PLAY") and http_get(REFEREE_URL + "/api/snapshot").get("kick_off_team") == tid:
            return None
    return f"brain gc is {node.gc!r}, never PLAY within {timeout:.0f} s"


def view_azimuth(team_a: bool) -> float:
    """MuJoCo azimuth (deg) of a camera looking along the robot's attacking direction (own goal at the image bottom).
    The camera looks along (cos az, sin az) in the world: team B attacks +x (az 0), team A attacks -x (az 180)."""
    return 180.0 if team_a else 0.0


class Recorder:
    """Drives the sim's /sim/record and /sim/view for one clip per run (no-op when dir is None)."""

    def __init__(self, node, out_dir: str | None, label: str):
        self.node, self.dir, self.label, self.path, self.count = node, out_dir, label, None, 0
        if out_dir:
            os.makedirs(out_dir, exist_ok=True)

    def view(self, ball_world: tuple[float, float], team_a: bool) -> None:
        if self.dir:
            self.node.pub_view.publish(self.node.String(
                data=f"{ball_world[0]:.3f} {ball_world[1]:.3f} 0.1 {CAM_DIST} {view_azimuth(team_a)} {CAM_ELEV}"))

    def start(self, name: str, n: int) -> None:
        if self.dir:
            self.count += 1
            self.path = os.path.join(self.dir, f"{self.label}__{name}__{n}.mp4")
            self.node.pub_rec.publish(self.node.String(data=f"start {self.path}"))

    def stop(self) -> None:
        if self.dir and self.path:
            self.node.pub_rec.publish(self.node.String(data="stop"))


def run_scenario(node, name: str, robot: str, events: EventStream, timeout: float,
                 rec: Recorder | None = None, n: int = 1) -> dict:
    import rclpy
    sc = SCENARIOS[name]
    team_a = is_team_a(robot)
    ball0, rpose, phi0 = start_pose(sc)
    bw = world_to_own(team_a, ball0[0], ball0[1], 0.0)
    rw = own_to_world(team_a, *rpose)

    def spin(sec: float) -> None:
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    if rec:
        rec.path = None
        rec.view(bw[:2], team_a)
    reason = gc_playing(node, robot)
    if reason:
        return dict(scenario=name, robot=robot, ts=time.strftime("%Y-%m-%dT%H:%M:%S"), passed=False, error=reason)

    # place, and wait until the observed poses really are the placed ones (fresh samples, not the old ones)
    node.pose = node.ball = None
    verified = False
    ver_end = time.monotonic() + PLACE_TIMEOUT
    while time.monotonic() < ver_end and not verified:
        node.pub_ball.publish(node.Point(x=bw[0], y=bw[1], z=0.11))
        node.pub_twist.publish(node.Vector3(x=0.0, y=0.0, z=0.0))
        node.pub_robot.publish(node.Pose2D(x=rw[0], y=rw[1], theta=rw[2]))
        spin(0.15)
        if node.pose and node.ball:
            b = world_to_own(team_a, node.ball[0], node.ball[1], 0.0)
            verified = (math.hypot(node.pose[0] - rpose[0], node.pose[1] - rpose[1]) < PLACE_TOL_ROBOT
                        and math.hypot(b[0] - ball0[0], b[1] - ball0[1]) < PLACE_TOL_BALL)
    if not verified:
        return dict(scenario=name, robot=robot, ts=time.strftime("%Y-%m-%dT%H:%M:%S"), passed=False, result="FAIL",
                    error=f"teleport not verified within {PLACE_TIMEOUT:.0f} s (robot {node.pose}, ball {node.ball})")

    node.dec = ""   # only decisions received from here on count
    t0 = time.monotonic()
    if rec:
        rec.start(name, n)
    rows, nxt, end = [], t0, "timeout"
    while time.monotonic() - t0 < timeout:
        spin(max(0.0, nxt - time.monotonic()))
        nxt += 1.0 / SAMPLE_HZ
        if node.pose is None or node.ball is None:
            continue
        b = world_to_own(team_a, node.ball[0], node.ball[1], 0.0)[:2]
        t = round(time.monotonic() - t0, 2)
        rows.append(dict(t=t, robot=list(node.pose), ball=list(b), dec=node.dec))
        phi = math.atan2(node.pose[1] - ball0[1], node.pose[0] - ball0[0])
        behind = abs(wrap(phi - behind_angle(ball0))) < GUARD_ARC and math.hypot(
            node.pose[0] - ball0[0], node.pose[1] - ball0[1]) < BEHIND_RANGE
        if behind and t > 0.0:
            end = "behind"
            break
        if node.dec in KICK_DECISIONS and t >= MIN_KICK_T:   # node.dec was cleared at t0: this one is fresh
            end = f"decision:{node.dec}"
            break
    if rec and rec.path:
        spin(REC_TAIL)
        rec.stop()
        spin(0.7)   # let ffmpeg finish the file before the next run
    res = analyse(sc, rows, events.since(t0), end)
    res["adjust5_events"] = events.adjust_events_since(t0)
    res["circle_back_dir"] = {str(k): v for k, v in sorted(Counter(events.circle_since(t0)).items())}
    res.update(scenario=name, robot=robot, ts=time.strftime("%Y-%m-%dT%H:%M:%S"), trace=rows[::5])
    if rec and rec.path:
        res["clip"] = rec.path
        side = dict(scenario=name, n=n, order=rec.count, label=rec.label, result=res["result"], end=res["end"],
                    observed=res["observed"], observed_dir=DIRS[res["observed"]], expected=res["expected"],
                    t_behind=res["t_behind"], wobble=res["wobble_reversals"])
        Path(rec.path[:-4] + ".json").write_text(json.dumps(side, indent=1) + "\n")
    return res


DIRS = {1: "CCW", -1: "CW", 0: "none"}


def summary(r: dict) -> str:
    if "error" in r:
        return f"[FAIL] {r['scenario']}: {r['error']}"
    tb = "never" if r["t_behind"] is None else f"{r['t_behind']:.1f}s"
    exp = r["expected"] if r["expected"] == "short" else DIRS[r["expected"]]
    return (f"[{r['result']}] {r['scenario']}: expected {exp}, observed "
            f"{DIRS[r['observed']]} (shorter arc {DIRS[r['shorter']]}), goal side {r['goal_side']}, behind in {tb}, end {r['end']}{' - ' + r['note'] if r['note'] else ''}\n"
            f"        decisions {r['decisions']}  orbitSign {r['orbit_signs'] or '-'} (optional; adjust5 events {r['adjust5_events']}, Chase4 circleBackDir {r['circle_back_dir'] or '-'})  wobble {r['wobble_reversals']} "
            f"reversals, max dev after arrival {r['max_dev_after']} rad, ball moved {r['ball_moved']} m"
            f"{' (SHOVED)' if r['ball_shoved'] else ''}"
            f"{'  NOTE: kickoff_walk seen' if 'kickoff_walk' in r['decisions'] else ''}")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("scenario", nargs="?", help="scenario name or 'all'")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--robot", default="robot_05")
    ap.add_argument("--brain-ws", default=default_brain_ws(), help="brain workspace (adjust5 telemetry); default $BRAIN_WS "
                    "or brain_ws in inventory.local.yaml")
    ap.add_argument("--timeout", type=float, default=15.0)
    ap.add_argument("--repeat", type=int, default=1)
    ap.add_argument("--out", default=None, help="JSONL, one line per run (default results/orbit/<timestamp>.jsonl)")
    ap.add_argument("--record", default=None, metavar="DIR", help="record the sim's 3D view of each run into DIR "
                    "(a path the sim can write; needs the window, not --headless)")
    ap.add_argument("--label", default=None, help="clip name prefix (default: the --brain-ws folder name)")
    ap.add_argument("--events-helper", action="store_true", help=argparse.SUPPRESS)
    args = ap.parse_args()
    if args.events_helper:
        events_helper()
        return 0
    if args.list or not args.scenario:
        for n, s in SCENARIOS.items():
            print(f"{n:16s} ball {s['ball']}  expect {s['expect']:>5}  {s['desc']}")
        return 0
    names = list(SCENARIOS) if args.scenario == "all" else [args.scenario]
    if any(n not in SCENARIOS for n in names):
        raise SystemExit(f"unknown scenario {args.scenario!r}; --list shows them")
    try:
        import rclpy  # noqa: F401
        have_ros = os.environ.get("ROS_DOMAIN_ID") == "10"
    except ImportError:
        have_ros = False
    if not have_ros:
        if os.environ.get("ORBIT_REEXEC"):
            raise SystemExit("ROS environment missing even after re-exec")
        reexec_with_ros(sys.argv[1:])
    import rclpy
    from geometry_msgs.msg import Point, Pose2D, Vector3
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    rclpy.init()
    node = Node("orbit_scenario")
    node.Point, node.Pose2D, node.Vector3, node.String = Point, Pose2D, Vector3, String
    rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
    num = args.robot.rsplit("_", 1)[1]
    node.pub_robot = node.create_publisher(Pose2D, f"/sim/set_robot_pose_{num}", rel)
    node.pub_ball = node.create_publisher(Point, "/sim/set_ball_pose", rel)
    node.pub_twist = node.create_publisher(Vector3, "/sim/set_ball_twist", rel)
    node.pub_view = node.create_publisher(String, "/sim/view", rel)
    node.pub_rec = node.create_publisher(String, "/sim/record", rel)
    node.pose = node.ball = None
    node.dec = ""
    node.gc = ""
    node.n_strategy = 0

    def on_pose(m):
        node.pose = (m.x, m.y, m.theta)

    def on_ball(m):
        node.ball = (m.x, m.y)

    def on_strat(m):
        node.n_strategy += 1
        try:
            d = json.loads(m.data)
            node.dec, node.gc = str(d.get("dec", "")), str(d.get("gc", ""))
        except ValueError:
            pass
    node.create_subscription(Pose2D, f"/soccer/ground_truth_pose/{args.robot}", on_pose, 10)
    node.create_subscription(Point, "/sim/ball_pose", on_ball, 10)
    node.create_subscription(String, f"/soccer/brain_strategy/{args.robot}", on_strat, 10)

    def _terminate(signum, _frame):
        raise SystemExit(128 + signum)   # unwinds through the `finally` below: restore auto, stop the helper
    signal.signal(signal.SIGTERM, _terminate)
    signal.signal(signal.SIGHUP, _terminate)

    out = Path(args.out or ROOT / "results/orbit" / (time.strftime("%Y%m%d_%H%M%S") + ".jsonl"))
    out.parent.mkdir(parents=True, exist_ok=True)
    events = None
    prev_auto = None
    results = []
    try:
        events = EventStream(args.brain_ws, out.parent / "events_helper.log")
        print(f"[orbit] {args.robot} (team {'A' if is_team_a(args.robot) else 'B'}), out {out}", flush=True)
        t_wait = time.monotonic()
        while (node.pose is None or node.n_strategy == 0 or node.ball is None) and time.monotonic() - t_wait < 20:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.pose is None or node.n_strategy == 0:
            raise SystemExit(f"{args.robot}: no ground-truth pose / brain_strategy within 20 s: is it up and playing?")
        time.sleep(1.0)
        print(f"[orbit] {events.note}", flush=True)

        prev_auto = (http_get(MANAGER_URL + "/api/snapshot").get("mode") or {}).get("auto")
        if prev_auto:
            ok = http_post(MANAGER_URL + "/api/command", {"cmd": "set_auto", "on": False})
            now = True
            for _ in range(20):   # the manager queues the command and applies it on its next tick
                time.sleep(0.1)
                now = (http_get(MANAGER_URL + "/api/snapshot").get("mode") or {}).get("auto")
                if now is False:
                    break
            if ok and now is False:
                print("[orbit] match manager auto referee off (restored at exit)", flush=True)
            else:
                print("[orbit] WARNING: could not switch the match manager's auto referee off "
                      f"(POST ok={ok}, auto={now}): goals may stall later runs", flush=True)
        label = args.label or (Path(args.brain_ws).name if args.brain_ws else "brain")
        rec = Recorder(node, args.record, label) if args.record else None
        print(f"[orbit] order: {', '.join(f'{n} x{args.repeat}' for n in names)} (fixed placements, no randomness)"
              + (f"; recording to {args.record} as {label}" if rec else ""), flush=True)
        for n in names:
            for k in range(1, args.repeat + 1):
                r = run_scenario(node, n, args.robot, events, args.timeout, rec, k)
                results.append(r)
                print(summary(r), flush=True)
                with out.open("a") as f:
                    f.write(json.dumps(r) + "\n")
    finally:
        if events:
            events.report()
            events.close()
        if prev_auto:
            if not http_post(MANAGER_URL + "/api/command", {"cmd": "set_auto", "on": True}):
                print("[orbit] WARNING: could not restore the match manager's auto referee: "
                      "turn it back on in the panel (:8092)", flush=True)
    print(f"\n{'scenario':16s} {'expect':>6s} {'observed':>8s} {'goal-side':>9s} {'behind':>7s} {'wobble':>6s} "
          f"{'end':<22s} result")
    for r in results:
        if "error" in r:
            print(f"{r['scenario']:16s} FAIL: {r['error']}")
            continue
        e = r["expected"] if r["expected"] == "short" else DIRS[r["expected"]]
        tb = "-" if r["t_behind"] is None else f"{r['t_behind']:.1f}s"
        print(f"{r['scenario']:16s} {e:>6s} {DIRS[r['observed']]:>8s} {str(r['goal_side']):>9s} {tb:>7s} "
              f"{r['wobble_reversals']:>6d} {r['end']:<22s} {r['result']}" + (f" ({r['note']})" if r["note"] else ""))
    return 0 if all(r["passed"] for r in results) else 1


if __name__ == "__main__":
    sys.exit(main())
