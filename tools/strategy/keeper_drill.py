#!/usr/bin/env python3
"""Keeper drill for this repo's referee: diagonal shots at team A's goal from wide in team A's half.

Runs on the internal domain (10), beside match_manager, and moves the ball the way it does
(/sim/set_ball_pose, /sim/set_ball_twist). It reads the referee panel (gc_ui /api/snapshot on :8090) and counts
only open play (PLAYING, no set play); every --every seconds of it, it fires a ground shot, alternating left and right:

  origin  2.5-4.5 m out from team A's goal line, 2.6-3.6 m wide (the touch lines are at 4.5 m)
  target  the far half of the goal mouth, 0.2-1.05 m from the centre (posts at 1.3 m)
  speed   --speed: 5 (fixed), 3-6 (random in range) or 2,3,4,5 (each in turn, once from each side); default 4-6 m/s

The ball never jumps (unless --approach 0): it is rolled along the ground from wherever it is to the shot's origin at
--approach m/s (its velocity re-set at 20 Hz so it does not die on the way), held still there for --settle s, then
shot from where it actually stopped at the planned point on the goal line.

Shot n is drawn from its own seeded stream (seed, n): the same --seed gives every keeper the same shots in the same
order, and a dropped shot is retried as the same shot. --shots N stops after N. The keeper can watch it all the way.
If play stops meanwhile (a goal, a set play) the shot is dropped and the open-play count starts again.

With --quick, a goal or a stop does not wait for the robots to walk back: --keeper is put straight back on its goal
line and the panel straight to PLAYING.

With --release-gates (no opponent on the pitch) it also presses the panel's "robots in place" and "kicker ready"
releases, so a goal or a restart doesn't hold the drill for the 30 s fallback.

Coordinates are logged in team A's frame (the trace frame: team A defends -x, its goal line at x = -7) and in the
world frame (team A defends +x). Each shot is a line of --out (JSONL); drill_report.py grades them against the
recorder's trace.

Started by ab_match.py with the sim's ROS 2 environment (Humble, Python 3.10).
"""
from __future__ import annotations

import argparse
import json
import math
import random
import time
import urllib.request

import rclpy
from geometry_msgs.msg import Point, Pose2D, Vector3
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

GOAL_X, POST_Y, BALL_Z = -7.0, 1.3, 0.11  # team A's frame
TICK = 0.05
ARRIVE_M = 0.12          # close enough to the origin
CARRY_TIMEOUT = 20.0     # s: give up rolling and place it (stuck against a robot, say)


def snapshot(url: str) -> dict:
    try:
        with urllib.request.urlopen(url + "/api/snapshot", timeout=0.5) as r:
            return json.loads(r.read())
    except (OSError, ValueError):
        return {}


def post(url: str, cmd: dict) -> None:
    try:
        req = urllib.request.Request(url + "/api/command", data=json.dumps(cmd).encode(),
                                     headers={"Content-Type": "application/json"}, method="POST")
        urllib.request.urlopen(req, timeout=0.5).read()
    except OSError:
        pass


def shot_rng(seed: int, n: int) -> random.Random:
    """Shot n's own random stream: the same seed gives the same shot n whatever happened before it (a dropped and
    retried shot, a different keeper), so keepers under test face identical shots."""
    return random.Random(seed * 1_000_003 + n)


def speed_picker(spec: str, seed: int):
    """'5' -> 5 every time; '3-6' -> uniform in [3, 6]; '2,3,4' -> 2, 2, 3, 3, 4, 4, 2, ... (each from both sides)."""
    if "," in spec:
        speeds = [float(v) for v in spec.split(",")]
        return lambda n: speeds[((n - 1) // 2) % len(speeds)]
    if "-" in spec.strip("-"):
        lo, hi = (float(v) for v in spec.split("-", 1))
        return lambda n: shot_rng(seed + 7919, n).uniform(lo, hi)
    return lambda n: float(spec)


def plan_shot(rng: random.Random, side: int, speed: float) -> dict:
    """side +1 = from team A's left (+y in team A's frame, as its keeper faces +x), -1 = from its right."""
    ox, oy = GOAL_X + rng.uniform(2.5, 4.5), side * rng.uniform(2.6, 3.6)
    ty = -side * rng.uniform(0.2, POST_Y - 0.25)
    return {"side": "left" if side > 0 else "right", "x": round(ox, 2), "y": round(oy, 2), "target_y": round(ty, 2),
            "speed": round(speed, 2)}


class Shooter(Node):
    def __init__(self):
        super().__init__("keeper_drill")
        # reliable, like match_manager: the sim's set_ball_* subscriptions use the default reliable QoS
        self.pub_ball = self.create_publisher(Point, "/sim/set_ball_pose", 10)
        self.pub_twist = self.create_publisher(Vector3, "/sim/set_ball_twist", 10)
        self.ball: tuple[float, float] | None = None  # team A's frame
        self.pub_robot: dict[str, rclpy.publisher.Publisher] = {}
        self.create_subscription(Point, "/sim/ball_pose", self._on_ball,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))

    def _on_ball(self, m: Point) -> None:
        self.ball = (-m.x, -m.y)  # world -> team A's frame

    def keeper_home(self, name: str) -> None:
        """Team A's keeper on its goal line's middle, facing the field (team A's frame (-6.5, 0, 0) in world)."""
        if name not in self.pub_robot:
            self.pub_robot[name] = self.create_publisher(Pose2D, f"/sim/set_robot_pose_{name[-2:]}", 10)
            time.sleep(0.3)  # let the new publisher match the sim's subscription
        self.pub_robot[name].publish(Pose2D(x=-GOAL_X - 0.5, y=0.0, theta=math.pi))

    def place(self, x: float, y: float) -> None:
        self.pub_ball.publish(Point(x=-x, y=-y, z=BALL_Z))

    def roll(self, vx: float, vy: float) -> None:
        """Ball velocity, team A's frame."""
        self.pub_twist.publish(Vector3(x=-vx, y=-vy, z=0.0))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--every", type=float, default=30.0, help="seconds of open play between shots")
    ap.add_argument("--referee-url", default="http://127.0.0.1:8090")
    ap.add_argument("--out", required=True, help="JSONL, one line per shot")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--speed", default="4-6", help="m/s: 5, 3-6 or 2,3,4,5")
    ap.add_argument("--shots", type=int, default=0, help="stop after this many shots (0 = no limit)")
    ap.add_argument("--only", default="", help="fire just these shot numbers of --seed, in order, e.g. 4,6,13")
    ap.add_argument("--approach", type=float, default=1.5,
                    help="m/s to roll the ball to the shot's origin (0 = place it there at once)")
    ap.add_argument("--settle", type=float, default=0.5, help="s the ball rests at the origin before the shot")
    ap.add_argument("--quick", action="store_true",
                    help="after a goal or a stop: --keeper back on its goal line and the panel straight to PLAYING")
    ap.add_argument("--keeper", default="robot_01", help="team A's keeper, for --quick")
    ap.add_argument("--release-gates", action="store_true",
                    help="no opponent: release their READY and kicker gates at once")
    a = ap.parse_args()
    rclpy.init()
    node = Shooter()
    pick_speed = speed_picker(a.speed, a.seed)
    first_side = random.Random(a.seed).choice((1, -1))  # then alternating: shot n's side depends on n only
    ids = [int(v) for v in a.only.split(",")] if a.only else None
    open_play, k, n, last, last_poll = 0.0, 0, 0, time.monotonic(), 0.0  # k shots fired; n = this shot's number
    phase, shot, t_phase, snap = "wait", None, 0.0, {}
    last_good = 0.0
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=TICK)
        now = time.monotonic()
        if now - last_poll >= 0.25:
            last_poll = now
            fresh = snapshot(a.referee_url)
            if fresh:
                snap, last_good = fresh, now
            elif now - last_good > 1.0:  # one missed poll must not drop a shot: keep the last snapshot for 1 s
                snap = {}
            if a.quick and snap.get("state_name") in ("READY", "SET"):
                node.keeper_home(a.keeper)
                node.place(0.0, 0.0)
                node.roll(0.0, 0.0)
                post(a.referee_url, {"cmd": "patch", "patch": {"state": 3}})
                snap = {}  # re-read next poll
            if a.release_gates and snap.get("state_name") == "READY":
                post(a.referee_url, {"cmd": "goal_ready"})
            if a.release_gates and snap.get("secondary_name") not in (None, "NONE"):
                post(a.referee_url, {"cmd": "kicker_ready"})
        in_play = snap.get("state_name") == "PLAYING" and snap.get("secondary_name") == "NONE"
        dt, last = now - last, now

        if phase == "wait":
            open_play = open_play + dt if in_play else open_play
            if open_play >= a.every and node.ball is not None:
                if (a.shots and k >= a.shots) or (ids and k >= len(ids)):
                    print(f"all {k} shots fired", flush=True)
                    break
                k += 1
                n = ids[k - 1] if ids else k
                shot = plan_shot(shot_rng(a.seed, n), first_side * (-1) ** (n - 1), pick_speed(n))
                phase, t_phase = ("carry", now) if a.approach > 0 else ("settle", now)
                if a.approach <= 0:
                    node.place(shot["x"], shot["y"])
            continue

        if not in_play:  # a goal or a set play meanwhile: drop this shot
            print(f"shot {n} dropped: play stopped ({snap.get('state_name')}/{snap.get('secondary_name')})", flush=True)
            k -= 1  # the same shot again next time
            phase, open_play = "wait", 0.0
            continue

        bx, by = node.ball
        if phase == "carry":
            ex, ey = shot["x"] - bx, shot["y"] - by
            d = math.hypot(ex, ey)
            if d < ARRIVE_M or now - t_phase > CARRY_TIMEOUT:
                if d >= ARRIVE_M:
                    node.place(shot["x"], shot["y"])
                node.roll(0.0, 0.0)
                phase, t_phase = "settle", now
            else:
                v = min(a.approach, max(0.3, 1.5 * d))  # slow down over the last metre
                node.roll(v * ex / d, v * ey / d)
            continue

        if phase == "settle":
            node.roll(0.0, 0.0)
            if now - t_phase < a.settle:
                continue
            d = math.atan2(shot["target_y"] - by, GOAL_X - bx)
            node.roll(shot["speed"] * math.cos(d), shot["speed"] * math.sin(d))
            rec = {"n": n, "wall": round(time.time(), 2), "secs_remaining": snap.get("secs_remaining"),
                   "score": f"{snap.get('our_score')}-{snap.get('opp_score')}", **shot,
                   "x": round(bx, 2), "y": round(by, 2), "planned": {"x": shot["x"], "y": shot["y"]},
                   "direction_deg": round(math.degrees(d), 1), "approach": a.approach,
                   "world": {"x": round(-bx, 2), "y": round(-by, 2)}}
            with open(a.out, "a") as f:
                f.write(json.dumps(rec) + "\n")
            print(f"shot {n} from the {shot['side']} ({bx:+.2f}, {by:+.2f}) at y {shot['target_y']:+.2f}, "
                  f"{shot['speed']} m/s", flush=True)
            phase, open_play = "wait", 0.0


if __name__ == "__main__":
    main()
