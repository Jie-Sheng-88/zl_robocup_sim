#!/usr/bin/env python3
"""Record a match on this repo's sim (the sim + two brain workspaces) as a JSONL trace.

Writes <out>.trace.jsonl (one JSON row per 0.1 s of PLAYING, the schema match_node._trace_row writes) and
<out>.json (score, play time, meta).

Inputs, all on the internal DDS domain (10) that the sim and its ground-truth relay publish on:
  /sim/ball_pose                      geometry_msgs/Point   world frame
  /soccer/ground_truth_pose/<robot>   geometry_msgs/Pose2D  team A rotated 180 deg by the sim's relay (undone here)
  /soccer/brain_strategy/<robot>      std_msgs/String       brain JSON: role, decision ("dec"), gc state
  /soccer/game_controller             game_controller_interface/GameControlData (the brain workspace's messages)

Frame: this tool's convention is "home defends -x". Team A (home here) attacks -x in the zl world, so rows are
written in the world rotated by 180 deg: x' = -x, y' = -y, theta' = theta + pi. That is exactly team A's own
ground-truth frame. The sim does not swap ends at half time, so the frame is fixed for the whole match.

Run by ab_match.py with the sim and brain A's workspaces sourced; stdlib + rclpy + PyYAML.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import signal
import threading
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Point, Pose2D
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

try:
    from game_controller_interface.msg import GameControlData
except ImportError:  # sim workspace not sourced: record poses only
    GameControlData = None

ROOT = Path(__file__).resolve().parent.parent.parent  # the sim repo
TRACE_HZ = 10.0
# The sim pitch: goal lines |x| = 7, touch lines |y| = 4.5 (match_manager.py); the rest from the brain FD_ADULTSIZE.
# Written to the meta file so a viewer can draw the pitch.
FIELD_ADULTSIZE = {"length": 14.0, "width": 9.0, "penalty_dist": 2.1, "goal_width": 2.6, "circle_radius": 1.5,
                   "penalty_area_length": 3.0, "penalty_area_width": 5.8, "goal_area_length": 1.0,
                   "goal_area_width": 4.0}
STATES = {0: "INITIAL", 1: "READY", 2: "SET", 3: "PLAYING", 4: "FINISHED"}


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def load_roster(path: Path) -> tuple[list[dict], dict[str, int]]:
    """Enabled robots from a roster yaml ([{name, team 'A'|'B', player_id, role}]) and the team numbers.

    The launcher gives team B `match.mixed_b_team_id` (default 39) whenever A and B play on the same field."""
    import yaml
    doc = yaml.safe_load(path.read_text())
    robots = [r for r in doc.get("robots", []) if r.get("enabled")]
    m = doc.get("match") or {}
    mixed = {str(r.get("team", "A")).upper() for r in robots} == {"A", "B"}
    b = int(m.get("mixed_b_team_id", 39)) if mixed else int(m.get("team_b_id", 30))
    return robots, {"A": int(m.get("team_a_id", 29)), "B": b}


class Recorder(Node):
    def __init__(self, roster: list[dict], team_ids: dict[str, int], out: Path, meta: dict, trace_all: bool):
        super().__init__("strategy_recorder")
        self.roster = roster
        self.team_ids = team_ids               # {"A": 29, "B": 30}
        self.out = out
        self.meta = meta
        self.trace_all = trace_all
        self.lock = threading.Lock()
        self.ball: tuple[float, float] | None = None
        self.ball_prev: tuple[float, float, float] | None = None
        self.vel = (0.0, 0.0)
        self.pose: dict[str, tuple[float, float, float]] = {}
        self.strat: dict[str, dict] = {}
        self.gc = None
        self.play_s = 0.0
        self.rows = 0
        self.t0 = time.monotonic()
        self.last_tick = None
        self.out.parent.mkdir(parents=True, exist_ok=True)
        self.trace = open(str(self.out) + ".trace.jsonl", "w")
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Point, "/sim/ball_pose", self._on_ball, qos)  # best-effort matches any publisher
        for r in roster:
            name, team_a = r["name"], r["team"] == "A"
            self.create_subscription(Pose2D, f"/soccer/ground_truth_pose/{name}",
                                     lambda m, n=name, a=team_a: self._on_pose(n, a, m), 10)
            self.create_subscription(String, f"/soccer/brain_strategy/{name}",
                                     lambda m, n=name: self._on_strat(n, m), 10)
        if GameControlData is not None:
            self.create_subscription(GameControlData, "/soccer/game_controller", self._on_gc, 10)
        self.create_timer(1.0 / TRACE_HZ, self._tick)

    # ---- inputs -------------------------------------------------------------------------------------------
    def _on_ball(self, m: Point) -> None:
        now = time.monotonic()
        x, y = -m.x, -m.y                      # into team A's frame
        with self.lock:
            if self.ball_prev is not None:
                dt = now - self.ball_prev[2]
                if dt > 0.02:
                    self.vel = ((x - self.ball_prev[0]) / dt, (y - self.ball_prev[1]) / dt)
                    self.ball_prev = (x, y, now)
            else:
                self.ball_prev = (x, y, now)
            self.ball = (x, y)

    def _on_pose(self, name: str, team_a: bool, m: Pose2D) -> None:
        # The relay already rotated team A into its own frame, which is our recording frame; rotate team B there.
        p = (m.x, m.y, m.theta) if team_a else (-m.x, -m.y, wrap(m.theta + math.pi))
        with self.lock:
            self.pose[name] = p

    def _on_strat(self, name: str, m: String) -> None:
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        with self.lock:
            self.strat[name] = d

    def _on_gc(self, m) -> None:
        with self.lock:
            self.gc = m

    # ---- output -------------------------------------------------------------------------------------------
    def _score(self) -> dict:
        score = {"home": 0, "away": 0}
        if self.gc is not None:
            for t in self.gc.teams:
                if t.team_number == self.team_ids["A"]:
                    score["home"] = int(t.score)
                elif t.team_number == self.team_ids["B"]:
                    score["away"] = int(t.score)
        return score

    def _tick(self) -> None:
        now = time.monotonic()
        dt = 0.0 if self.last_tick is None else now - self.last_tick
        self.last_tick = now
        with self.lock:
            if self.ball is None or not self.pose:
                return
            if self.gc is None:  # no game state yet: don't guess PLAYING (it wrote a stray row before kick-off)
                return
            state = STATES.get(int(self.gc.state), "UNKNOWN")
            if state == "PLAYING":
                self.play_s += dt
            if state != "PLAYING" and not self.trace_all:
                return
            robots = []
            for r in self.roster:
                p = self.pose.get(r["name"])
                if p is None:
                    continue
                s = self.strat.get(r["name"], {})
                robots.append({"id": int(r["player_id"]), "team": "home" if r["team"] == "A" else "away",
                               "x": round(p[0], 3), "y": round(p[1], 3), "theta": round(p[2], 3),
                               "decision": s.get("dec"), "player_role": s.get("role") or r.get("role"),
                               # brain telemetry fields the brain does not publish: present but empty
                               "im_lead": None, "outfield_rank": None, "role_own_view": None, "comm_mode": None,
                               "links": [], "fused_ball": None, "own_ball": None,
                               "robot": r["name"], "penalized": bool(int(s.get("pen", 0) or 0))})
            row = {"t": round(self.play_s, 3),
                   "ball": {"x": round(self.ball[0], 3), "y": round(self.ball[1], 3),
                            "vx": round(self.vel[0], 3), "vy": round(self.vel[1], 3)},
                   "blackout": False, "ramp": False, "robots": robots, "state": state,
                   "half": (1 if self.gc is None or self.gc.first_half else 2),
                   "score": self._score(), "sim_t": round(now - self.t0, 3),
                   "wall": round(time.time(), 3)}  # unix time: lines a row up with the state log
        self.trace.write(json.dumps(row, separators=(",", ":")) + "\n")
        self.rows += 1

    def close(self) -> None:
        self.trace.close()
        score = self._score()
        meta = dict(self.meta, play_s=round(self.play_s, 2), wall_s=round(time.monotonic() - self.t0, 1),
                    goals_home=score["home"], goals_away=score["away"], goal_diff=score["home"] - score["away"])
        doc = {"meta": meta, "score": score, "play_s": round(self.play_s, 2), "samples": self.rows}
        tmp = Path(str(self.out) + ".json.tmp")
        tmp.write_text(json.dumps(doc, indent=1))
        os.replace(tmp, str(self.out) + ".json")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--roster", type=Path, default=ROOT / "runtime/ab_match.roster.yaml")
    ap.add_argument("--out", type=Path, required=True, help="output stem: writes STEM.trace.jsonl and STEM.json")
    ap.add_argument("--team-a", type=int, default=None, help="override team A's number (default: from roster)")
    ap.add_argument("--team-b", type=int, default=None, help="override team B's number (default: from roster)")
    ap.add_argument("--duration", type=float, default=0.0, help="stop after this many PLAYING seconds (0 = until SIGINT)")
    ap.add_argument("--trace-all", action="store_true", help="also write rows outside PLAYING")
    ap.add_argument("--meta", default="{}", help="JSON merged into meta (profile, seed, home_brain, ...)")
    a = ap.parse_args()
    roster_path = a.roster if a.roster.exists() else ROOT / "roster.yaml"
    roster, team_ids = load_roster(roster_path)
    team_ids = {"A": a.team_a or team_ids["A"], "B": a.team_b or team_ids["B"]}
    meta = {"profile": "z01", "roster": [r["name"] for r in roster], "backend": "zl_robocup_sim",
            "team_numbers": team_ids, "field": FIELD_ADULTSIZE,
            # rows are in team A's frame (home attacks +x) and the robots keep their ends all match
            "swap_at_half": False}
    meta.update(json.loads(a.meta))
    out = a.out.with_name(a.out.name.removesuffix(".json").removesuffix(".trace.jsonl"))
    rclpy.init()
    node = Recorder(roster, team_ids, out, meta, a.trace_all)
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    try:
        while rclpy.ok() and not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
            if a.duration and node.play_s >= a.duration:
                break
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
    print(f"recorder: {node.rows} rows, {node.play_s:.1f} s PLAYING -> {out}.trace.jsonl")


if __name__ == "__main__":
    main()
