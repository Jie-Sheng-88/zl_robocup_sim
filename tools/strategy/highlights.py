#!/usr/bin/env python3
"""Highlights video and stats cards from recorded matches (runs on the HOST; stdlib + ffmpeg, docker/sim.sh).

  python3 tools/strategy/highlights.py --match results/cmp/match1_1 --label "Match 1: main vs main" --b-name main \\
      --match results/cmp/match2_1 --label "Match 2: main vs PR" --b-name PR --out results/cmp

Each --match is the stem of an ab_match.py run made with --statelog: STEM.trace.jsonl, STEM.json, STEM.state/ (a
folder with a single trace may be given instead). --label / --b-name / --kind (baseline | variant) are repeated once
per match, in order (kind defaults to baseline for the first match, variant for the others). Team A is the control
(--a-name), team B the one under test.

What it does:
  1. detects, per match, the striker's ORBIT MOMENTS (see detect_orbits), goals and shots from the 10 Hz trace;
  2. picks highlights (all goals, up to 3 shots, the orbits that show the contrast best) and renders each from
     several cameras with `sim_replay` inside the container (one call per match, the model is loaded once);
  3. renders one wide 1x video of each whole match (match<n>_full.mp4), the focus team's own goal at the bottom;
  4. draws overlays with ffmpeg drawtext, adds stats cards, and writes highlights.mp4, summary.md, events.json.

Frames. The trace is in team A's frame (A defends x = -7, attacks +x; team B is rotated to match). Analysis uses each
robot's OWN frame (own goal at x = -7). The renderer uses the WORLD frame, which is team B's own frame: team A's frame
is the world rotated by 180 deg.

Needs: ffmpeg/ffprobe on the host (with drawtext), a running container (docker/sim.sh start; DISPLAY set for
sim_replay, default :0).
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import os
import statistics
import struct
import subprocess
import sys
import tempfile
import textwrap
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import before_after as ba  # noqa: E402
import scenario as sc  # noqa: E402
import side_by_side as sbs  # noqa: E402

FAMILY = ("chase", "adjust", "clear_chase", "clear_adjust")  # striker chase/adjust, keeper clearance chase/adjust
ORBIT_NEAR = 1.5          # m: robot this close to the ball
ORBIT_START_DELTA = math.pi / 2
ORBIT_END_DELTA = math.pi / 4   # got behind the ball
ORBIT_BALL_MOVED = 1.0    # m
ORBIT_MAX_S = 12.0
ORBIT_FAR = 2.5           # m: the robot wandered off
ORBIT_MIN_S = 0.6
ORBIT_LEAVE_ROWS = 3      # consecutive rows out of the family that end a moment
ORBIT_MIN_SWEEP = 0.35    # rad
LOST_DIST = 0.5           # m: an opponent this close to the ball = lost the ball
SHOT_SPEED = 2.0
SHOT_HALF_WIDTH = 1.3
SHOT_MAX_T = 4.0          # s: the projected crossing must be this soon
GOAL_PRE, GOAL_POST = 6.0, 2.0
SHOT_PRE, SHOT_POST = 4.0, 2.0
CROSS_MERGE_S = 0.5       # s: cross stretches closer than this are one cross (also bridges 1-2 row blips)
CROSS_STRUCK_SPEED = 1.0  # m/s: the ball is "struck" when it rises above this during / within 1.5 s of the stretch start
CROSS_STRUCK_WITHIN = 1.5
CROSS_LANDS_S = 2.5       # s after the strike: where the ball "ended up"
CROSS_REACH_DIST, CROSS_REACH_S = 0.5, 4.0   # m / s: the next robot to touch the ball
CROSS_GOAL_S = 8.0        # s: a goal this soon after the strike belongs to the cross
CROSS_PRE, CROSS_POST = 3.0, 4.0
# Cross target in the kicker's own frame: (length/2 - penalty_dist/2, 0), adult-size pitch (recorder.FIELD_ADULTSIZE:
# length 14, penalty_dist 2.1) = (5.95, 0).
FIELD_LENGTH, PENALTY_DIST = 14.0, 2.1
CROSS_TARGET = (FIELD_LENGTH / 2 - PENALTY_DIST / 2, 0.0)
FPS = 30
W, H = 1280, 720
GOAL_X = 7.0
FONT = next((f for f in sbs.FONT_CANDIDATES if Path(f).exists()), None)
MONO = next((f for f in ("/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf",
                         "/usr/share/fonts/truetype/liberation/LiberationMono-Bold.ttf") if Path(f).exists()), FONT)


def log(msg: str) -> None:
    print(f"[highlights] {msg}", flush=True)


# ---- frames -------------------------------------------------------------------------------------------------------
def own_xy(team: str, x: float, y: float) -> tuple[float, float]:
    """Trace frame (team A's own) -> the robot's own frame."""
    return (x, y) if team == "home" else (-x, -y)


def world_xy(x: float, y: float) -> tuple[float, float]:
    """Trace frame -> world frame (team B's own): a 180 deg rotation."""
    return -x, -y


def own_goal_world_x(team: str) -> float:
    """World x of the goal line a team defends (B defends -7, A +7)."""
    return -GOAL_X if team == "away" else GOAL_X


def attack_azimuth(team: str) -> float:
    """MuJoCo free-camera azimuth (deg) for which the screen's up is the team's attacking direction, i.e. its own goal
    is at the bottom of the picture: forward = (cos az, sin az) horizontally. B attacks world +x, A attacks -x."""
    return 0.0 if team == "away" else 180.0


def team_letter(team: str) -> str:
    return "A" if team == "home" else "B"


# ---- loading ------------------------------------------------------------------------------------------------------
def resolve_prefix(p: str | Path) -> Path:
    """A match stem (without .trace.jsonl); a folder holding exactly one trace is accepted."""
    p = Path(p)
    if p.is_dir():
        traces = sorted(p.glob("*.trace.jsonl"))
        if len(traces) != 1:
            raise SystemExit(f"{p}: want exactly one *.trace.jsonl in it, found {len(traces)}; pass the stem instead")
        return p / traces[0].name.removesuffix(".trace.jsonl")
    s = str(p).removesuffix(".trace.jsonl").removesuffix(".json")
    return Path(s)


def load_trace(prefix: Path) -> list[dict]:
    rows = []
    with open(str(prefix) + ".trace.jsonl") as f:
        for line in f:
            if line.strip():
                rows.append(json.loads(line))
    return drop_stray_lead(rows)


def drop_stray_lead(rows: list[dict], gap: float = 2.0) -> list[dict]:
    """Older recorders wrote one row before the first game-controller message (state unknown, taken as PLAYING),
    seconds before kick-off. Drop leading rows followed by a wall-clock gap of more than `gap` seconds."""
    k = 0
    for i in range(min(len(rows) - 1, 5)):
        w0, w1 = rows[i].get("wall"), rows[i + 1].get("wall")
        if w0 is not None and w1 is not None and w1 - w0 > gap:
            k = i + 1
    if k:
        log(f"dropped {k} stray trace row(s) before kick-off")
    return rows[k:]


class StateLog:
    """The sim's state log (docs/topics.md): sim time of every record, to line trace rows up with it."""

    def __init__(self, d: Path):
        self.dir = Path(d)
        self.meta = json.loads((self.dir / "meta.json").read_text())
        nq = int(self.meta["nq"])
        size = 8 * (2 + nq)
        sims, walls = [], []
        with open(self.dir / "state.bin", "rb") as f:
            head = f.read(12)
            if head[:4] != b"ZLST":
                raise SystemExit(f"{self.dir}/state.bin is not a ZLST state log")
            n = (os.fstat(f.fileno()).st_size - 12) // size
            for i in range(n):
                f.seek(12 + i * size)
                s, w = struct.unpack("<dd", f.read(16))
                if sims and s < sims[-1]:
                    raise SystemExit(f"{self.dir}/state.bin: sim time decreases at record {i} ({sims[-1]:.3f} -> "
                                     f"{s:.3f}): the log contains a sim reset; log each stretch separately")
                sims.append(s)
                walls.append(w)
        if not sims:
            raise SystemExit(f"{self.dir}/state.bin has no records")
        self.sims, self.walls = sims, walls
        self.first, self.last = sims[0], sims[-1]

    def sim_of_wall(self, wall: float) -> float:
        i = bisect.bisect_left(self.walls, wall)
        if i <= 0:
            return self.sims[0]
        if i >= len(self.walls):
            return self.sims[-1]
        w0, w1 = self.walls[i - 1], self.walls[i]
        f = 0.0 if w1 <= w0 else (wall - w0) / (w1 - w0)
        return self.sims[i - 1] + f * (self.sims[i] - self.sims[i - 1])

    def robot_names(self) -> set[str]:
        return {r["name"] for r in self.meta.get("robots", [])}


def rows_sim_times(rows: list[dict], first: float, last: float, sim_of_wall=None) -> list[float]:
    """State-log sim time of each trace row: through the row's unix `wall` stamp when it has one (load_match has checked
    that the log covers the rows' wall range), else assuming the log started at the first PLAYING row. No clamping:
    rows without a wall stamp that fall outside [first, last] are reported."""
    out = []
    outside = 0
    for r in rows:
        if sim_of_wall is not None and "wall" in r:
            s = sim_of_wall(r["wall"])
        else:
            s = first + r["t"]
            outside += not first <= s <= last
        out.append(s)
    if outside:
        log(f"WARNING: {outside} trace rows have no wall stamp and fall outside the state log's sim range "
            f"[{first:.1f}, {last:.1f}]")
    return out


def coverage_problem(rows: list[dict], sl: "StateLog", tol: float = 2.0) -> str | None:
    """None when the state log's wall range covers the trace rows' (to within tol s), else what is wrong."""
    walls = [r["wall"] for r in rows if "wall" in r]
    if not walls:
        return None
    r0, r1 = min(walls), max(walls)
    l0, l1 = sl.walls[0], sl.walls[-1]
    if l0 > r0 + tol:
        return (f"the state log starts {l0 - r0:.1f} s after the first trace row (wall {l0:.1f} vs {r0:.1f}): "
                "the log was started late")
    if l1 < r1 - tol:
        return (f"the state log ends {r1 - l1:.1f} s before the last trace row (wall {l1:.1f} vs {r1:.1f}): "
                "the log stopped early")
    return None


def match_segments(rows: list[dict], sims: list[float], gap: float = 1.0) -> list[tuple[float, float, float]]:
    """The PLAYING stretches of the state log: [(sim_a, sim_b, t_a)], the match clock being t_a + (sim - sim_a)
    inside one. The log also covers stoppages (READY/SET after a goal), where the trace has no rows: a jump of more
    than `gap` s of sim time between consecutive rows starts a new stretch."""
    segs: list[tuple[float, float, float]] = []
    for i, (r, s) in enumerate(zip(rows, sims)):
        if not segs or s - sims[i - 1] > gap:
            segs.append((s, s, r["t"]))
        else:
            segs[-1] = (segs[-1][0], s, segs[-1][2])
    return segs


def clock_plan(segs: list[tuple[float, float, float]], s0: float, s1: float, speed: float
               ) -> list[tuple[float, float, float, bool]]:
    """What the match clock shows over the sim window [s0, s1] played at `speed`: [(c_a, c_b, t_match, running)] in
    clip seconds. running: the clock counts from t_match (PLAYING s at c_a) at `speed`; else it is frozen at t_match
    (a stoppage, or before the first PLAYING row)."""
    out: list[tuple[float, float, float, bool]] = []
    cur = s0
    frozen = 0.0
    c = lambda sim: (sim - s0) / speed
    for a, b, ta in segs:
        if b <= s0:
            frozen = ta + (b - a)
            continue
        if a >= s1:
            break
        lo, hi = max(a, s0), min(b, s1)
        if lo > cur:
            out.append((c(cur), c(lo), frozen, False))
        out.append((c(lo), c(hi), ta + (lo - a), True))
        cur = hi
        frozen = ta + (b - a)
    if cur < s1:
        out.append((c(cur), c(s1), frozen, False))
    return out


def replay_frames(t0: float, t1: float, speed: float, hold_s: float = 0.0) -> int:
    """Frames sim_replay renders for a shot (sim_replay.cc main loop): max(1, ceil((t1 - t0) / speed * fps)) plus
    lround(hold_s * fps) frozen frames, t0 / t1 as written to the shots file (rounded to 3 decimals)."""
    n = max(1, math.ceil((round(t1, 3) - round(t0, 3)) / speed * FPS))
    return n + int(math.floor(hold_s * FPS + 0.5))


# ---- analysis (pure) ----------------------------------------------------------------------------------------------
def robot_index(rows: list[dict]) -> dict[str, str]:
    """{robot name: 'home'|'away'}"""
    out: dict[str, str] = {}
    for r in rows:
        for b in r["robots"]:
            out.setdefault(b["robot"], b["team"])
    return out


def role_of(rows: list[dict], name: str) -> str:
    for r in rows:
        for b in r["robots"]:
            if b["robot"] == name and b.get("player_role"):
                return "goalkeeper" if "keeper" in b["player_role"] else b["player_role"]
    return "striker"


def goal_side_dir(phi0: float, behind: float, guard: float) -> int:
    """Direction (+1 CCW, -1 CW) of the arc from phi0 to the spot behind the ball that passes the ray towards the own
    goal (all angles seen from the ball, own frame)."""
    ccw = lambda a, b: (b - a) % (2 * math.pi)
    return 1 if ccw(phi0, guard) < ccw(phi0, behind) else -1


def detect_orbits(rows: list[dict]) -> list[dict]:
    """Orbit moments: a robot in a chase/adjust decision (FAMILY), within ORBIT_NEAR of the ball, ahead of or beside it
    (|deltaDir| > 90 deg, deltaDir = angle between ball->robot and ball->the spot behind the ball on the line from the
    opponent goal centre through the ball). The moment ends when |deltaDir| < 45 deg (behind), the decision has left the
    family for ORBIT_LEAVE_ROWS rows, the ball moved more than 1 m, the robot is farther than ORBIT_FAR, or after 12 s.

    Side: the net swept angle around the ball (its sign) against the direction of the arc that passes between the ball
    and the own goal: 'goal' or 'touchline' ('none' when it swept less than 0.35 rad)."""
    teams = robot_index(rows)
    out: list[dict] = []
    for name, team in teams.items():
        cur = None
        miss = 0

        def finish(end_i: int, reason: str, behind_i: int | None = None) -> None:
            nonlocal cur
            m, cur = cur, None
            if m is None:
                return
            dur = rows[end_i]["t"] - rows[m["i0"]]["t"]
            if dur < ORBIT_MIN_S:
                return
            phis = sc.unwrap(m["phis"])
            sweep = phis[-1] - phis[0]
            b0 = m["ball0"]
            beh, grd = sc.behind_angle(b0), sc.guard_angle(b0)
            gdir = goal_side_dir(sc.wrap(m["phis"][0]), beh, grd)
            if abs(sweep) < ORBIT_MIN_SWEEP:
                side, dirn = "none", 0
            else:
                dirn = sc.sign(sweep)
                side = "goal" if dirn == gdir else "touchline"
            i0 = m["i0"]
            lost = any(m["lost"])
            rb = rows[i0]["ball"]
            out.append({
                "kind": "orbit", "robot": name, "team": team, "role": role_of(rows, name),
                "i0": i0, "i1": end_i, "t0": rows[i0]["t"], "t1": rows[end_i]["t"], "dur": round(dur, 2),
                "side": side, "dir": dirn, "goal_dir": gdir, "sweep_deg": round(math.degrees(sweep), 1),
                "behind_s": None if behind_i is None else round(rows[behind_i]["t"] - rows[i0]["t"], 2),
                "lost": lost, "end": reason, "decision": m["dec"],
                "ball_w0": world_xy(rb["x"], rb["y"]),
                "robot_w0": world_xy(m["r0"][0], m["r0"][1]),
            })

        for i, row in enumerate(rows):
            me = next((b for b in row["robots"] if b["robot"] == name), None)
            if me is None:
                continue
            ball = own_xy(team, row["ball"]["x"], row["ball"]["y"])
            pos = own_xy(team, me["x"], me["y"])
            dist = math.hypot(pos[0] - ball[0], pos[1] - ball[1])
            phi = math.atan2(pos[1] - ball[1], pos[0] - ball[0])
            delta = abs(sc.wrap(phi - sc.behind_angle(ball)))
            infam = me.get("decision") in FAMILY
            if cur is None:
                if infam and dist <= ORBIT_NEAR and delta > ORBIT_START_DELTA:
                    cur = {"i0": i, "ball0": ball, "phis": [phi], "lost": [], "dec": me["decision"],
                           "r0": (me["x"], me["y"])}
                    miss = 0
                else:
                    continue
            else:
                cur["phis"].append(phi)
            others = [b for b in row["robots"] if b["team"] != team]
            cur["lost"].append(any(math.hypot(b["x"] - row["ball"]["x"], b["y"] - row["ball"]["y"]) <= LOST_DIST
                                   for b in others))
            miss = 0 if infam else miss + 1
            if delta < ORBIT_END_DELTA:
                finish(i, "behind", i)
            elif miss >= ORBIT_LEAVE_ROWS:
                finish(i, "left_family")
            elif math.hypot(ball[0] - cur["ball0"][0], ball[1] - cur["ball0"][1]) > ORBIT_BALL_MOVED:
                finish(i, "ball_moved")
            elif dist > ORBIT_FAR:
                finish(i, "far")
            elif row["t"] - rows[cur["i0"]]["t"] >= ORBIT_MAX_S:
                finish(i, "timeout")
        if cur is not None:
            finish(len(rows) - 1, "end_of_match")
    out.sort(key=lambda o: o["i0"])
    return out


def detect_goals(rows: list[dict]) -> list[dict]:
    """A goal is a step in the score. team = the scorer ('home' = team A)."""
    out = []
    prev = None
    for i, r in enumerate(rows):
        s = (r["score"]["home"], r["score"]["away"])
        if prev is not None:
            for k, team in ((0, "home"), (1, "away")):
                if s[k] > prev[k]:
                    j = max(0, i - 30)  # the ball a few seconds before: where the move started
                    b0 = rows[j]["ball"]
                    mates = [x for x in rows[j]["robots"] if x["team"] == team]
                    who = min(mates, key=lambda x: math.hypot(x["x"] - b0["x"], x["y"] - b0["y"]), default=None)
                    out.append({"kind": "goal", "team": team, "i0": i, "i1": i, "t0": r["t"], "t1": r["t"],
                                "score": f"{s[0]}-{s[1]}", "robot": who["robot"] if who else None,
                                "ball_w0": world_xy(rows[j]["ball"]["x"], rows[j]["ball"]["y"]),
                                "goal_x_w": -GOAL_X if team == "home" else GOAL_X})
        prev = s
    return out


def detect_shots(rows: list[dict]) -> list[dict]:
    """Ball faster than SHOT_SPEED whose straight projection crosses a goal line (|x| = 7) within |y| < 1.3 in under
    SHOT_MAX_T seconds. Deduped within 2 s (the first row of a shot is kept). team: toward +x (trace) = team A's."""
    out: list[dict] = []
    last_t = -1e9
    for i, r in enumerate(rows):
        b = r["ball"]
        sp = math.hypot(b["vx"], b["vy"])
        if not SHOT_SPEED < sp < 15.0 or abs(b["vx"]) < 0.3:
            continue
        gx = GOAL_X if b["vx"] > 0 else -GOAL_X
        tc = (gx - b["x"]) / b["vx"]
        if not 0 < tc <= SHOT_MAX_T:
            continue
        if abs(b["y"] + b["vy"] * tc) >= SHOT_HALF_WIDTH:
            continue
        if r["t"] - last_t < 2.0:
            continue
        last_t = r["t"]
        team = "home" if gx > 0 else "away"
        mates = [x for x in r["robots"] if x["team"] == team]
        shooter = min(mates, key=lambda x: math.hypot(x["x"] - b["x"], x["y"] - b["y"]), default=None)
        out.append({"kind": "shot", "team": team, "i0": i, "i1": i, "t0": r["t"], "t1": r["t"],
                    "speed": round(sp, 2), "robot": shooter["robot"] if shooter else None,
                    "ball_w0": world_xy(b["x"], b["y"]), "goal_x_w": -gx})
    return out


def detect_crosses(rows: list[dict]) -> list[dict]:
    """Cross events: a stretch of rows where a robot's decision is `cross` (stretches less than CROSS_MERGE_S apart are
    merged, which also bridges 1-2 row blips). Per event (own-frame coordinates are the kicker's own frame):
      struck: the ball sped up above CROSS_STRUCK_SPEED (rising from below it) during the stretch or within 1.5 s of
        its start; strike_i / strike_t = that row. kick_own = ball just before the strike, end_own = ball 2.5 s after
        it, target_dist = from there to CROSS_TARGET.
      next_touch: the nearest other robot within 0.5 m of the ball within 4 s of the strike (kicker excluded):
        'teammate' / 'opponent' / 'none' (next_robot, next_t).
      goal: team that scored within 8 s of the strike (None when no goal)."""
    teams = robot_index(rows)
    goals = detect_goals(rows)
    out: list[dict] = []
    speed = [math.hypot(r["ball"]["vx"], r["ball"]["vy"]) for r in rows]
    for name, team in teams.items():
        idx = []
        for i, row in enumerate(rows):
            me = next((b for b in row["robots"] if b["robot"] == name), None)
            if me is not None and me.get("decision") == "cross":
                idx.append(i)
        stretches: list[list[int]] = []
        for i in idx:
            if stretches and rows[i]["t"] - rows[stretches[-1][1]]["t"] < CROSS_MERGE_S:
                stretches[-1][1] = i
            else:
                stretches.append([i, i])
        for i0, i1 in stretches:
            t0, t1 = rows[i0]["t"], rows[i1]["t"]
            strike = None
            for k in range(i0, len(rows)):
                if rows[k]["t"] > max(t1, t0 + CROSS_STRUCK_WITHIN):
                    break
                if speed[k] > CROSS_STRUCK_SPEED and (k == 0 or speed[k - 1] <= CROSS_STRUCK_SPEED):
                    strike = k
                    break
            kick_i = max(strike - 1, 0) if strike is not None else i1
            kb = rows[kick_i]["ball"]
            ev = {"kind": "cross", "robot": name, "team": team, "role": role_of(rows, name), "i0": i0, "i1": i1,
                  "t0": t0, "t1": t1, "struck": strike is not None, "strike_i": strike,
                  "strike_t": rows[strike]["t"] if strike is not None else None,
                  "kick_own": own_xy(team, kb["x"], kb["y"]), "end_own": None, "target_dist": None,
                  "next_touch": None, "next_robot": None, "next_t": None, "goal": None,
                  "ball_w0": world_xy(kb["x"], kb["y"]),
                  "target_w": world_xy(*own_xy(team, *CROSS_TARGET))}
            if strike is not None:
                ts = rows[strike]["t"]
                end_i = next((j for j in range(strike, len(rows)) if rows[j]["t"] >= ts + CROSS_LANDS_S), len(rows) - 1)
                eb = rows[end_i]["ball"]
                ev["end_own"] = own_xy(team, eb["x"], eb["y"])
                ev["target_dist"] = round(math.hypot(ev["end_own"][0] - CROSS_TARGET[0],
                                                     ev["end_own"][1] - CROSS_TARGET[1]), 2)
                ev["next_touch"] = "none"
                for j in range(strike + 1, len(rows)):
                    if rows[j]["t"] > ts + CROSS_REACH_S:
                        break
                    b = rows[j]["ball"]
                    near = [(math.hypot(x["x"] - b["x"], x["y"] - b["y"]), x) for x in rows[j]["robots"]
                            if x["robot"] != name]
                    if near:
                        d, x = min(near, key=lambda c: c[0])
                        if d <= CROSS_REACH_DIST:
                            ev["next_touch"] = "teammate" if x["team"] == team else "opponent"
                            ev["next_robot"], ev["next_t"] = x["robot"], rows[j]["t"]
                            break
                g = next((g for g in goals if ts <= g["t0"] <= ts + CROSS_GOAL_S), None)
                ev["goal"] = g["team"] if g else None
            out.append(ev)
    out.sort(key=lambda e: e["i0"])
    return out


def cross_metrics(mine: list[dict]) -> dict:
    """Cross statistics of one team: counts next to percentages (reached / intercepted are over the struck crosses)."""
    struck = [c for c in mine if c["struck"]]
    pct = lambda k, n: round(100 * k / n, 1) if n else None
    dist = [c["target_dist"] for c in struck]
    mates = sum(c["next_touch"] == "teammate" for c in struck)
    opps = sum(c["next_touch"] == "opponent" for c in struck)
    return {"crosses": len(mine), "struck": len(struck),
            "target_dist_median_m": round(statistics.median(dist), 2) if dist else None,
            "teammate_pct": pct(mates, len(struck)), "teammate_k": mates,
            "opponent_pct": pct(opps, len(struck)), "opponent_k": opps,
            "goals_8s": sum(1 for c in struck if c["goal"] == c["team"])}


def cross_stats(crosses: list[dict], goals: list[dict]) -> dict:
    return {team: {**cross_metrics([c for c in crosses if c["team"] == team]),
                   "goals": sum(1 for g in goals if g["team"] == team)} for team in ("home", "away")}


def select_crosses(crosses: list[dict], goals: list[dict], max_crosses: int = 10, with_goals: bool = True) -> list[dict]:
    """Up to max_crosses crosses (the struck ones first, then in time order) and the goals, in match order."""
    struck = [c for c in crosses if c["struck"]]
    pick = sorted(struck or crosses, key=lambda c: c["i0"])[:max_crosses]   # a cross that never kicked shows nothing
    for c in pick:
        c["score"] = 1.0 if c["struck"] else 0.0
    return sorted(pick + (goals if with_goals else []), key=lambda e: e["i0"])


def is_striker_orbit(o: dict) -> bool:
    """By the decision family the moment started in (chase / adjust = the striker; clear_* = the keeper's clearance):
    the family is what the orbit detector keys on and what the change under test affects."""
    return o["decision"] in ("chase", "adjust")


def orbit_metrics(mine: list[dict]) -> dict:
    """Orbit statistics of a set of moments: counts (`*_k` of `*_n`) next to the percentages. goal-side % is over the
    moments with a clear side (n_sided), the others over all moments."""
    sided = [o for o in mine if o["side"] != "none"]
    behind = [o["behind_s"] for o in mine if o["behind_s"] is not None]
    pct = lambda k, n: round(100 * k / n, 1) if n else None
    goal_k, lost_k = sum(o["side"] == "goal" for o in sided), sum(o["lost"] for o in mine)
    return {"orbits": len(mine), "sided": len(sided),
            "goal_side_pct": pct(goal_k, len(sided)), "goal_side_k": goal_k,
            "behind_median_s": round(statistics.median(behind), 2) if behind else None,
            "got_behind_pct": pct(len(behind), len(mine)), "got_behind_k": len(behind),
            "lost_pct": pct(lost_k, len(mine)), "lost_k": lost_k}


def match_stats(rows: list[dict], orbits: list[dict], goals: list[dict], shots: list[dict]) -> dict:
    """Per team ('home' = A, 'away' = B): goals, shots, orbit moments (all players, flat keys; the same metrics for
    the striker's moments only under "striker", see is_striker_orbit): goal-side %, median s to get behind, got-behind %,
    lost-the-ball %, possession proxy %, mean ball distance to the own goal."""
    res = {}
    for team in ("home", "away"):
        mine = [o for o in orbits if o["team"] == team]
        poss_me = poss_all = 0
        dsum = n = 0
        own = (-GOAL_X, 0.0) if team == "home" else (GOAL_X, 0.0)
        for r in rows:
            b = r["ball"]
            near = {"home": [], "away": []}
            for x in r["robots"]:
                near[x["team"]].append(math.hypot(x["x"] - b["x"], x["y"] - b["y"]))
            if near["home"] and near["away"]:
                poss_all += 1
                other = "away" if team == "home" else "home"
                poss_me += min(near[team]) < min(near[other])
            dsum += math.hypot(b["x"] - own[0], b["y"] - own[1])
            n += 1
        res[team] = {
            "goals": sum(1 for g in goals if g["team"] == team),
            "shots": sum(1 for s in shots if s["team"] == team),
            **orbit_metrics(mine),
            "striker": orbit_metrics([o for o in mine if is_striker_orbit(o)]),
            "possession_pct": round(100 * poss_me / poss_all, 1) if poss_all else None,
            "own_goal_dist_m": round(dsum / n, 2) if n else None,
        }
    return res


# ---- selection and camera plans (pure) ------------------------------------------------------------------------------
def orbit_score(o: dict, kind: str) -> float:
    """Contrast ranking: team B (the variable team) first; in the baseline the long, lost-ball, touchline orbits; in the
    variant match the clear goal-side ones that got behind quickly."""
    s = 100.0 if o["team"] == "away" else 0.0
    bh = o["behind_s"]
    if kind == "baseline":
        s += (20 if o["side"] == "touchline" else 0) + (15 if o["lost"] else 0) + (10 if bh is None else min(bh, 10))
    else:
        s += (20 if o["side"] == "goal" else 0) + (0 if bh is None else 10 - min(bh, 10)) + (0 if o["lost"] else 5)
    if o["side"] == "none":
        s -= 50
    return s


def select_highlights(orbits: list[dict], goals: list[dict], shots: list[dict], kind: str,
                      max_shots: int = 3, max_orbits: int = 6) -> list[dict]:
    """All goals, up to max_shots shots (fastest first, not the ones inside a goal's window), the best max_orbits orbits;
    returned in match order."""
    shots = [s for s in shots if not any(g["t0"] - SHOT_PRE <= s["t0"] <= g["t0"] for g in goals)]
    shots = sorted(shots, key=lambda s: -s["speed"])[:max_shots]
    best = sorted(orbits, key=lambda o: -orbit_score(o, kind))[:max_orbits]
    for o in best:
        o["score"] = orbit_score(o, kind)
    return sorted(goals + shots + best, key=lambda e: e["i0"])


def side_text(o: dict) -> str:
    return {"goal": "goal side", "touchline": "touchline side", "none": "no clear side"}[o["side"]]


def event_text(ev: dict, a_name: str, b_name: str) -> str:
    who = lambda team: f"Team {team_letter(team)} ({a_name if team == 'home' else b_name})"
    if ev["kind"] == "goal":
        return f"Goal: {who(ev['team'])} scores, {ev['score']}"
    if ev["kind"] == "shot":
        return f"Shot by {who(ev['team'])}, {ev['speed']:.1f} m/s, on target"
    if ev["kind"] == "cross":
        head = f"{who(ev['team'])} {ev['role']} - cross from ({ev['kick_own'][0]:.1f}, {ev['kick_own'][1]:.1f})"
        if not ev["struck"]:
            return head + ": ball not struck"
        other = "home" if ev["team"] == "away" else "away"
        reach = {"teammate": "teammate reached it", "opponent": f"intercepted by Team {team_letter(other)}",
                 "none": "nobody reached it"}[ev["next_touch"]]
        goal = f", goal for Team {team_letter(ev['goal'])}" if ev["goal"] else ""
        return (f"{head}: ball to ({ev['end_own'][0]:.1f}, {ev['end_own'][1]:.1f}), {ev['target_dist']:.1f} m from the "
                f"target, {reach}{goal}")
    bh = f"behind in {ev['behind_s']:.1f} s" if ev["behind_s"] is not None else "did not get behind"
    return (f"{who(ev['team'])} {ev['role']} - orbit: {side_text(ev)}, {bh}" +
            (", lost the ball" if ev["lost"] else ""))


def clamp_window(t0: float, t1: float, lo: float, hi: float) -> tuple[float, float]:
    return max(t0, lo + 0.05), min(t1, hi - 0.05)


def build_clips(ev: dict, sim0: float, sim1: float, lo: float, hi: float) -> list[dict]:
    """The camera shots for one highlight: [{'angle': name, 'shot': shots.json entry, 'speed': x, 'clock0': None}].
    sim0 / sim1: sim time of the event's first/last row; lo / hi: the log's span. World frame throughout."""
    team = ev["team"]
    focus = ev.get("robot")
    az = attack_azimuth(team)
    bx, by = ev["ball_w0"]
    common = {"trail_s": 5.0}
    if ev["kind"] == "orbit":   # the line ball -> own goal belongs to the orbit story, not to goals and shots
        common["guard"] = {"own_goal_x": own_goal_world_x(team)}
    if ev["kind"] == "cross":   # the line ball -> cross target
        common["target"] = [round(ev["target_w"][0], 3), round(ev["target_w"][1], 3)]
    if focus:
        common["focus_robot"] = focus
    clips = []

    def add(angle: str, t0: float, t1: float, speed: float, cam: dict, cam_end: dict | None = None) -> None:
        t0, t1 = clamp_window(t0, t1, lo, hi)
        if t1 - t0 < 0.5:
            return
        shot = {"t0": round(t0, 3), "t1": round(t1, 3), "speed": speed, "camera": cam, **common}
        if cam_end:
            shot["camera_end"] = cam_end
        frames = replay_frames(shot["t0"], shot["t1"], speed)   # exactly what sim_replay renders
        clips.append({"angle": angle, "shot": shot, "speed": speed, "frames": frames, "dur": frames / FPS,
                      "t0": shot["t0"], "t1": shot["t1"]})

    if ev["kind"] == "cross":
        tx, ty = ev["target_w"]
        sk = ev.get("sim_k", sim0)   # the strike (the end of the stretch when the ball was not struck)
        span = math.hypot(tx - bx, ty - by)
        wide = {"type": "free", "lookat": [(bx + tx) / 2, (by + ty) / 2, 0.0], "distance": max(9.0, 0.9 * span + 6.0),
                "azimuth": az, "elevation": -65.0}
        add("wide", sim0 - CROSS_PRE, sk + CROSS_POST, 1.0, wide)
        side_az = -90.0 if by >= 0 else 90.0   # from the touchline the kicker is nearer to, looking inwards
        close = {"type": "track", "body": focus, "distance": 2.0, "azimuth": side_az, "elevation": -20.0}
        add("close-up 0.5x", sk - 1.5, sk + 1.0, 0.5, close)
        follow = {"type": "track", "body": "soccer_ball", "distance": 6.0, "azimuth": side_az, "elevation": -40.0}
        add("ball follow", sk, sk + 3.0, 1.0, follow)
        behind = {"type": "behind", "robot": focus, "distance": 2.5, "elevation": -10.0, "height": 0.8}
        add("behind the kicker", sk - 1.5, sk + 2.0, 1.0, behind)
    elif ev["kind"] == "orbit":
        rx, ry = ev["robot_w0"]
        mid = [(bx + rx) / 2, (by + ry) / 2, 0.0]
        wide = {"type": "free", "lookat": mid, "distance": 10.0, "azimuth": az, "elevation": -70.0}
        a0, a1 = sim0 - 1.5, min(sim1 + 1.5, sim0 - 1.5 + 9.0)
        add("wide", a0, a1, 1.0, wide)
        side_az = -90.0 if ry >= 0 else 90.0   # camera on the touchline the robot is nearer to, looking inwards
        close = {"type": "track", "body": focus, "distance": 2.5, "azimuth": side_az, "elevation": -35.0}
        add("close-up 0.5x", sim0 - 0.5, min(sim1 + 0.5, sim0 + 4.0), 0.5, close)
        behind = {"type": "behind", "robot": focus, "distance": 2.0, "elevation": -12.0, "height": 0.6}
        add("behind robot", sim0 - 1.0, min(sim1 + 1.0, sim0 + 6.0), 1.0, behind)
    else:
        gx = ev["goal_x_w"]
        pre, post = (GOAL_PRE, GOAL_POST) if ev["kind"] == "goal" else (SHOT_PRE, SHOT_POST)
        mid = [(bx + gx) / 2, by / 2, 0.0]
        end = [gx * 0.8, 0.0, 0.0]
        wide = {"type": "free", "lookat": mid, "distance": 12.0, "azimuth": az, "elevation": -62.0}
        add("wide", sim0 - pre, sim0 + post, 1.0, wide, dict(wide, lookat=[(mid[0] + end[0]) / 2, 0.0, 0.0]))
        sgn = 1.0 if gx > 0 else -1.0
        goal_cam = {"type": "free", "lookat": [gx - sgn * 3.0, 0.0, 0.5], "distance": 7.0,
                    "azimuth": 180.0 if gx > 0 else 0.0, "elevation": -12.0}
        add("behind the goal", sim0 - pre / 2, sim0 + post, 1.0, goal_cam)
    return clips


def reel_seconds(highlights: list[dict]) -> float:
    return sum(c["dur"] for h in highlights for c in h["clips"])


def full_match_shot(lo: float, hi: float) -> dict:
    """One wide 1x shot of the whole field, team B's own goal (world x = -7) at the bottom."""
    return {"t0": round(lo + 0.05, 3), "t1": round(hi - 0.05, 3), "speed": 1.0,
            "camera": {"type": "free", "lookat": [0.0, 0.0, 0.0], "distance": 24.0, "azimuth": 0.0, "elevation": -85.0}}


def clock_text(t_start: float, speed: float) -> str:
    """drawtext text (expansion syntax) of the match clock mm:ss: t_start (PLAYING s) at clip time 0, running at
    `speed` match seconds per clip second."""
    e = f"({t_start:.3f}+t*{speed})"
    return f"%{{eif:trunc({e}/60):d:2}}:%{{eif:mod(trunc({e}),60):d:2}}"


# ---- ffmpeg -------------------------------------------------------------------------------------------------------
def ffmpeg(*args: str) -> None:
    subprocess.run(["ffmpeg", "-loglevel", "error", "-y", *args], check=True)


ENC = ["-r", str(FPS), "-c:v", "libx264", "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p", "-an"]
BOX = "fontcolor=white:box=1:boxcolor=black@0.6:boxborderw=8"


def textfile(tmp: Path, name: str, text: str) -> str:
    p = tmp / name
    p.write_text(text)
    return sbs.esc_path(str(p))


def clock_filters(plan: list[tuple[float, float, float, bool]], speed: float, f: str, k: str, tmp: Path) -> str:
    """One drawtext per stretch of the clock plan: a running clock, or one frozen (stoppage) with 'paused' after it."""
    parts = []
    for j, (ca, cb, t_match, running) in enumerate(plan):
        if running:
            text = clock_text(t_match - ca * speed, speed)
            exp = ""
        else:
            text = f"{int(t_match // 60):02d}:{int(t_match % 60):02d} paused"
            exp = ":expansion=none"
        en = f"enable='gte(t,{ca:.4f})*lt(t,{cb:.4f})'"
        parts.append(f"drawtext={f}textfile='{textfile(tmp, f'{k}.clock{j}', text)}':x=w-text_w-14:y=14:fontsize=34:"
                     f"{BOX}:{en}{exp}")
    return ",".join(parts)


def overlay_clip(src: Path, start: float, dur: float, out: Path, label: str, event: str, angle: str,
                 plan: list[tuple[float, float, float, bool]], speed: float, tmp: Path) -> None:
    """Cut [start, start+dur) from src and draw the overlays: label top left, match clock top right (per the clock
    plan: it stops over a stoppage), event text and angle name at the bottom."""
    f = f"fontfile='{sbs.esc_path(FONT)}':" if FONT else ""
    k = out.stem
    # long event texts (crosses) go on two lines, one drawtext each: a newline inside one drawtext with
    # expansion=none is drawn as a box glyph
    lines = textwrap.wrap(event, 66) or [""]
    txt = lambda name, text: textfile(tmp, f"{k}.{name}", text)
    ev = ",".join(
        f"drawtext={f}textfile='{txt(f'event{j}', ln)}':x=(w-text_w)/2:y=h-102-{44 * (len(lines) - 1 - j)}:"
        f"fontsize=30:{BOX}:expansion=none" for j, ln in enumerate(lines))
    flt = (f"drawtext={f}textfile='{txt('label', label)}':x=14:y=14:fontsize=30:{BOX}:expansion=none,"
           f"{clock_filters(plan, speed, f, k, tmp)},"
           f"{ev},"
           f"drawtext={f}textfile='{txt('angle', angle)}':x=(w-text_w)/2:y=h-text_h-14:fontsize=26:{BOX}:expansion=none")
    ffmpeg("-ss", f"{start:.4f}", "-t", f"{dur:.4f}", "-i", str(src), "-vf", flt, *ENC, str(out))


def card_png(lines: list[tuple[str, int, str]], out: Path, tmp: Path, mono: bool = False) -> None:
    """A 1280x720 card: lines = [(text, fontsize, colour)], drawn top down from the left. On a mono card the font
    sizes shrink (together) until the widest line fits."""
    font = MONO if mono else FONT
    if mono and lines:
        t_w, sz_w, _ = max(lines, key=lambda ln: len(ln[0]) * ln[1])   # widest on screen
        fit = (W - 100) / (0.61 * max(1, len(t_w)))
        if fit < sz_w:
            lines = [(t, max(10, int(sz * fit / sz_w)), c) for t, sz, c in lines]
        total = 40 + sum(int(sz * 1.45) for _, sz, _ in lines)
        if total > H - 20:   # too tall as well: shrink everything to fit
            k = (H - 60) / (total - 40)
            lines = [(t, max(10, int(sz * k)), c) for t, sz, c in lines]
    f = f"fontfile='{sbs.esc_path(font)}':" if font else ""
    y = 40
    parts = []
    for i, (text, size, colour) in enumerate(lines):
        if text:
            parts.append(f"drawtext={f}textfile='{textfile(tmp, f'{out.stem}.{i}', text)}':x=50:y={y}:"
                         f"fontsize={size}:fontcolor={colour}:expansion=none")
        y += int(size * 1.45)
    ffmpeg("-f", "lavfi", "-i", f"color=c=0x0e1621:s={W}x{H}", "-vf", ",".join(parts) or "null",
           "-frames:v", "1", str(out))


def card_clip(png: Path, secs: float, out: Path) -> None:
    ffmpeg("-loop", "1", "-framerate", str(FPS), "-i", str(png), "-t", f"{secs:.2f}", "-vf", f"scale={W}:{H}", *ENC,
           str(out))


def concat(parts: list[Path], out: Path) -> None:
    with tempfile.TemporaryDirectory() as tmp:
        lst = Path(tmp) / "list.txt"
        lst.write_text("".join(f"file '{p.resolve()}'\n" for p in parts))
        ffmpeg("-f", "concat", "-safe", "0", "-i", str(lst), "-c", "copy", str(out))


# ---- stats cards --------------------------------------------------------------------------------------------------
def frac_cell(pct, k, n) -> str:
    return "-" if pct is None else f"{pct:.0f} ({k}/{n})"


def cells(st: dict) -> list[tuple[str, str, float | None]]:
    """One team's rows: [(label, text, number for the change column)]. Striker rows first (the change under test only
    affects the striker's chase/adjust orbit), then all players (keeper clearances included), then the rest."""
    out: list[tuple[str, str, float | None]] = []
    for who, o in (("striker", st["striker"]), ("all players", st)):
        n, ns = o["orbits"], o["sided"]
        med = o["behind_median_s"]
        out += [(f"{who}: orbit moments", f"{n}", n),
                (f"{who}: with a clear side", f"{ns}", ns),
                (f"{who}: goal side %", frac_cell(o["goal_side_pct"], o["goal_side_k"], ns), o["goal_side_pct"]),
                (f"{who}: median s to behind", fmt(med, "{:.1f}"), med),
                (f"{who}: got behind %", frac_cell(o["got_behind_pct"], o["got_behind_k"], n), o["got_behind_pct"]),
                (f"{who}: lost the ball %", frac_cell(o["lost_pct"], o["lost_k"], n), o["lost_pct"])]
    out += [("goals", f"{st['goals']}", st["goals"]), ("shots on target", f"{st['shots']}", st["shots"]),
            ("possession proxy %", fmt(st["possession_pct"], "{:.0f}"), st["possession_pct"]),
            ("ball to own goal, mean m", fmt(st["own_goal_dist_m"], "{:.1f}"), st["own_goal_dist_m"])]
    return out


def fmt(v, pat: str) -> str:
    return "-" if v is None else pat.format(v)


def stats_table_lines(matches: list[dict], a_name: str) -> list[str]:
    """Plain-text table: one column per match and team."""
    cols = []
    for m in matches:
        cols.append((f"M{m['n']} A ({a_name})", cells(m["stats"]["home"])))
        cols.append((f"M{m['n']} B ({m['b_name']})", cells(m["stats"]["away"])))
    w0 = max(len(lbl) for lbl, _, _ in cols[0][1]) + 2
    cw = max(max(len(c[0]) for c in cols), 10) + 2
    lines = ["".ljust(w0) + "".join(c[0].rjust(cw) for c in cols)]
    for i, (lbl, _, _) in enumerate(cols[0][1]):
        lines.append(lbl.ljust(w0) + "".join(c[1][i][1].rjust(cw) for c in cols))
    return lines


def headline_lines(base: dict, var: dict, a_name: str) -> list[str]:
    """Team B in the baseline match vs team B in the variant match, team A as the control."""
    bn, vn = base["b_name"], var["b_name"]
    cb, cv = cells(base["stats"]["away"]), cells(var["stats"]["away"])
    ca1, ca2 = cells(base["stats"]["home"]), cells(var["stats"]["home"])
    w0 = max(len(lbl) for lbl, _, _ in cb) + 2
    head = ["".ljust(w0) + f"{'B ' + bn:>12}{'B ' + vn:>12}{'change':>10}{'A ' + a_name + ' M1/M2':>26}"]
    rows = []
    for (lbl, tb, nb), (_, tv, nv), (_, t1, _), (_, t2, _) in zip(cb, cv, ca1, ca2):
        d = "-" if nb is None or nv is None else f"{nv - nb:+.1f}".removesuffix(".0")
        rows.append(lbl.ljust(w0) + f"{tb:>12}{tv:>12}{d:>10}{t1 + ' / ' + t2:>26}")
    return head + rows


def cross_cells(st: dict) -> list[tuple[str, str]]:
    n = st["struck"]
    return [("crosses", f"{st['crosses']}"), ("struck", f"{n}"),
            ("median m from target", fmt(st["target_dist_median_m"], "{:.1f}")),
            ("reached by teammate %", frac_cell(st["teammate_pct"], st["teammate_k"], n)),
            ("intercepted by opp. %", frac_cell(st["opponent_pct"], st["opponent_k"], n)),
            ("goals within 8 s", f"{st['goals_8s']}"), ("goals in the match", f"{st['goals']}")]


def cross_table_lines(matches: list[dict], a_name: str) -> list[str]:
    cols = []
    for m in matches:
        cols.append((f"M{m['n']} A ({a_name})", cross_cells(m["cross_stats"]["home"])))
        cols.append((f"M{m['n']} B ({m['b_name']})", cross_cells(m["cross_stats"]["away"])))
    w0 = max(len(lbl) for lbl, _ in cols[0][1]) + 2
    cw = max(max(len(c[0]) for c in cols), 10) + 2
    lines = ["".ljust(w0) + "".join(c[0].rjust(cw) for c in cols)]
    for i, (lbl, _) in enumerate(cols[0][1]):
        lines.append(lbl.ljust(w0) + "".join(c[1][i][1].rjust(cw) for c in cols))
    return lines


def match_card_lines(m: dict, a_name: str) -> list[str]:
    """Final score and every goal (match clock, scorer) of one match."""
    sc_ = m["rows"][-1]["score"]
    lines = [f"Score: Team A ({a_name}) {sc_['home']} - {sc_['away']} Team B ({m['b_name']})"]
    for g in m["goals"]:
        who = a_name if g["team"] == "home" else m["b_name"]
        lines.append(f"  {int(g['t0'] // 60):02d}:{int(g['t0'] % 60):02d}  Team {team_letter(g['team'])} ({who}) "
                     f"scores, {g['score']}")
    if not m["goals"]:
        lines.append("  no goals")
    return lines


# ---- orchestration ------------------------------------------------------------------------------------------------
def container_state_dir(prefix: Path, workspaces: Path) -> str:
    return ba.container_path(Path(str(prefix) + ".state"), workspaces)


def sim_replay(state_dir: str, shots_file: Path, out: Path, workspaces: Path) -> None:
    cmd = (f"source /ws/zl_robocup_sim/install/setup.bash && ros2 run mj_sim sim_replay --dir {state_dir} "
           f"--shots {ba.container_path(shots_file, workspaces)} --out {ba.container_path(out, workspaces)} "
           f"--width {W} --height {H} --fps {FPS}")
    env = dict(os.environ)
    env.setdefault("DISPLAY", ":0")
    r = subprocess.run([str(ba.SIM), "exec", cmd], env=env, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if r.returncode != 0 or not out.exists():
        raise SystemExit(f"sim_replay failed ({r.returncode}):\n{r.stdout[-3000:]}")


def event_sims(e: dict, sims: list[float]) -> tuple[float, float]:
    """Sim time of an event's first/last row. A goal is seen in the first PLAYING row AFTER the goal stoppage (the
    trace has no rows during READY/SET), so it is anchored at the row before: the play that scored, not the pause."""
    i0, i1 = e["i0"], e["i1"]
    if e["kind"] == "goal" and i0 > 0:
        i0 = i1 = i0 - 1
    return sims[i0], sims[i1]


def load_match(n: int, prefix: Path, label: str, a_name: str, b_name: str, kind: str, a: argparse.Namespace) -> dict:
    rows = load_trace(prefix)
    if not rows:
        raise SystemExit(f"{prefix}.trace.jsonl is empty")
    sl = StateLog(Path(str(prefix) + ".state"))
    problem = coverage_problem(rows, sl)
    if problem:
        raise SystemExit(f"{prefix}: {problem}; the highlights would be cut from the wrong moments")
    sims = rows_sim_times(rows, sl.first, sl.last, sl.sim_of_wall)
    orbits, goals, shots = detect_orbits(rows), detect_goals(rows), detect_shots(rows)
    crosses = detect_crosses(rows)
    if getattr(a, "crosses", False):
        chosen = select_crosses(crosses, goals, a.max_crosses, not a.no_goals)
    elif getattr(a, "orbits_only", False):
        # only the variable team's striker orbits with a clear side: the behaviour a striker-orbit change is about
        mine = [o for o in orbits if o["team"] == "away" and is_striker_orbit(o) and o["side"] != "none"]
        chosen = select_highlights(mine, [], [], kind, 0, a.max_orbits)
    else:
        chosen = select_highlights(orbits, goals, shots, kind, a.max_shots, a.max_orbits)
    meta = {}
    try:
        meta = json.loads(Path(str(prefix) + ".json").read_text()).get("meta", {})
    except (OSError, ValueError):
        pass
    for lst in (orbits, goals, shots, crosses):
        for e in lst:
            e["sim0"], e["sim1"] = event_sims(e, sims)
    for e in crosses:
        e["sim_k"] = sims[e["strike_i"]] if e["struck"] else e["sim1"]
    return {"n": n, "prefix": prefix, "label": label, "a_name": a_name, "b_name": b_name, "kind": kind, "rows": rows,
            "sl": sl, "sims": sims, "segs": match_segments(rows, sims), "orbits": orbits, "goals": goals, "shots": shots, "crosses": crosses,
            "chosen": chosen, "stats": match_stats(rows, orbits, goals, shots),
            "cross_stats": cross_stats(crosses, goals), "meta": meta}


def plan_clips(m: dict) -> None:
    for h in m["chosen"]:
        h["clips"] = build_clips(h, h["sim0"], h["sim1"], m["sl"].first, m["sl"].last)
        h["text"] = event_text(h, m["a_name"], m["b_name"])


def render_match(m: dict, work: Path, out: Path, workspaces: Path, tmp: Path, full: bool) -> list[Path]:
    """Render and cut the match's highlight clips (returns the overlaid clip files, in reel order) and its full video."""
    clips = [(h, c) for h in m["chosen"] for c in h["clips"]]
    segs: list[Path] = []
    state = container_state_dir(m["prefix"], workspaces)
    if clips:
        shots_file = work / f"match{m['n']}.shots.json"
        shots_file.write_text(json.dumps([c["shot"] for _, c in clips], indent=1))
        raw = work / f"match{m['n']}.raw.mp4"
        log(f"match {m['n']}: rendering {len(clips)} camera shots ({sum(c['dur'] for _, c in clips):.0f} s)")
        sim_replay(state, shots_file, raw, workspaces)
        got, want = sbs.duration(str(raw)), sum(c["dur"] for _, c in clips)
        if abs(got - want) > 0.05 * len(clips) + 1:
            log(f"WARNING: raw render is {got:.1f} s, planned {want:.1f} s; clip cuts may be off")
        pos = 0   # in frames: each clip is exactly the frames sim_replay rendered for it (c["frames"])
        for k, (h, c) in enumerate(clips):
            seg = work / f"match{m['n']}_clip{k:02d}.mp4"
            plan = clock_plan(m["segs"], c["t0"], c["t0"] + c["frames"] / FPS * c["speed"], c["speed"])
            # start half a frame early: the cut lands between frames, so none of the previous clip's tail is kept
            overlay_clip(raw, max(0.0, (pos - 0.5) / FPS), c["frames"] / FPS, seg, m["label"], h["text"], c["angle"],
                         plan, c["speed"], tmp)
            segs.append(seg)
            pos += c["frames"]
    if full:
        sl = m["sl"]
        shots_file = work / f"match{m['n']}.full.shots.json"
        shots_file.write_text(json.dumps([full_match_shot(sl.first, sl.last)]))
        raw = work / f"match{m['n']}.full.raw.mp4"
        log(f"match {m['n']}: rendering the full match ({sl.last - sl.first:.0f} s)")
        sim_replay(state, shots_file, raw, workspaces)
        plan = clock_plan(m["segs"], sl.first + 0.05, sl.last - 0.05, 1.0)
        overlay_clip(raw, 0.0, sbs.duration(str(raw)), out / f"match{m['n']}_full.mp4", m["label"],
                     "Full match, wide view, Team B defends the bottom goal", "wide 1x", plan, 1.0, tmp)
    return segs


def summary_md(matches: list[dict], a_name: str, args) -> str:
    out = ["# Match comparison", "", "Same seed, same spawn poses, team A = " + a_name + " in both matches (control); "
           "team B is the brain under test. The sim is not deterministic, so the matches are not bit-identical: "
           "read the stats as a guide and judge the behaviour from the highlights.", ""]
    for m in matches:
        name = m["label"] if m["label"].startswith(f"Match {m['n']}") else f"Match {m['n']}: {m['label']}"
        out.append(f"- {name} ({m['meta'].get('half_minutes', '?')} min halves, "
                   f"seed {m['meta'].get('seed', '?')}, {m['meta'].get('home_brain', '?')} vs "
                   f"{m['meta'].get('away_brain', '?')})")
    if getattr(args, "crosses", False):
        out += ["", "## Cross stats", "", "```"] + cross_table_lines(matches, a_name) + ["```", ""]
        out += ["Cross target (kicker's own frame): (%.2f, 0). Reached / intercepted: nearest other robot within %.1f m "
                "of the ball within %.0f s of the strike; the percentages are over the struck crosses." %
                (CROSS_TARGET[0], CROSS_REACH_DIST, CROSS_REACH_S), "", "## Crosses", ""]
        for m in matches:
            out += [f"### {m['label']}", "", "| match clock | sim time | cross |", "|---|---|---|"]
            for c in m["crosses"]:
                out.append(f"| {int(c['t0'] // 60):02d}:{int(c['t0'] % 60):02d} | {c['sim0']:.1f} | "
                           f"{event_text(c, a_name, m['b_name'])} |")
            out.append("")
        out += ["## Match", ""] + [f"- {ln.strip()}" for m in matches for ln in match_card_lines(m, a_name)] + [""]
    else:
        out += ["", "## Stats", "", "```"] + stats_table_lines(matches, a_name) + ["```", ""]
    base = next((m for m in matches if m["kind"] == "baseline"), None)
    var = next((m for m in matches if m["kind"] != "baseline"), None)
    if base and var and not getattr(args, "crosses", False):
        out += ["## Team B: baseline vs change (team A is the control)", "", "```"] + headline_lines(base, var, a_name) \
            + ["```", ""]
    out += ["## Highlights", ""]
    for m in matches:
        out += [f"### {m['label']}", "", "| match clock | sim time | what | camera angles |", "|---|---|---|---|"]
        for h in m["chosen"]:
            t = h["t0"]
            out.append(f"| {int(t // 60):02d}:{int(t % 60):02d} | {h['sim0']:.1f} | {h['text']} | "
                       f"{', '.join(c['angle'] for c in h['clips'])} |")
        out.append("")
    out += ["## Files", "", "- `highlights.mp4`: title, highlights of each match, stats cards",
            "- `match<n>_full.mp4`: the whole match, wide, 1x", "- `cards/`: the stats cards (PNG)",
            "- `events.json`: every detected orbit moment, goal and shot, and what was selected",
            "- `work/`: shots files, raw renders and clips", ""]
    return "\n".join(out)


def events_json(matches: list[dict]) -> dict:
    def clean(e):
        return {k: v for k, v in e.items() if k not in ("clips",)}
    return {f"match{m['n']}": {"label": m["label"], "kind": m["kind"], "stats": m["stats"],
                               "orbits": [clean(e) for e in m["orbits"]], "goals": [clean(e) for e in m["goals"]],
                               "shots": [clean(e) for e in m["shots"]], "crosses": [clean(e) for e in m["crosses"]],
                               "cross_stats": m["cross_stats"],
                               "selected": [{"kind": h["kind"], "t0": h["t0"], "sim0": h["sim0"], "text": h["text"],
                                             "angles": [c["angle"] for c in h["clips"]]} for h in m["chosen"]]}
            for m in matches}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--match", action="append", required=True, metavar="STEM", help="match stem or folder (repeat)")
    ap.add_argument("--label", action="append", default=[], help="overlay label per match, e.g. 'Match 1: main vs main'")
    ap.add_argument("--b-name", action="append", default=[], help="name of team B's brain per match (default: B)")
    ap.add_argument("--kind", action="append", default=[], choices=("baseline", "variant"),
                    help="per match; selection prefers the touchline/lost orbits in a baseline, goal-side ones in a variant")
    ap.add_argument("--a-name", default="main", help="team A's brain (the control)")
    ap.add_argument("--out", required=True, help="output folder (under this repo: the container renders into it)")
    ap.add_argument("--max-shots", type=int, default=3)
    ap.add_argument("--max-orbits", type=int, default=6)
    ap.add_argument("--max-minutes", type=float, default=8.0, help="cap on the highlights reel (drops the weakest orbits)")
    ap.add_argument("--no-full", action="store_true", help="skip the full-match renders")
    ap.add_argument("--orbits-only", action="store_true",
                    help="reel of team B's striker orbits with a clear side only (no goals or shots)")
    ap.add_argument("--crosses", action="store_true",
                    help="reel of the `cross` decisions of any team (plus goals), cross stats cards; works on one match")
    ap.add_argument("--max-crosses", type=int, default=10, help="with --crosses: cap (struck crosses first)")
    ap.add_argument("--no-goals", action="store_true", help="with --crosses: leave the goals out of the reel")
    ap.add_argument("--title", default="Brain comparison in full matches")
    args = ap.parse_args()
    workspaces = ba.workspaces_root()
    out = Path(args.out).resolve()
    ba.container_path(out, workspaces)
    work, cards = out / "work", out / "cards"
    for d in (work, cards):
        d.mkdir(parents=True, exist_ok=True)

    matches = []
    for k, stem in enumerate(args.match):
        n = k + 1
        label = args.label[k] if k < len(args.label) else f"Match {n}"
        b_name = args.b_name[k] if k < len(args.b_name) else "B"
        kind = args.kind[k] if k < len(args.kind) else ("baseline" if k == 0 else "variant")
        matches.append(load_match(n, resolve_prefix(stem), label, args.a_name, b_name, kind, args))
        m = matches[-1]
        log(f"match {n}: {len(m['rows'])} rows, {len(m['orbits'])} orbit moments, {len(m['goals'])} goals, "
            f"{len(m['shots'])} shots, {len(m['crosses'])} crosses")
    for m in matches:
        plan_clips(m)
    budget = args.max_minutes * 60 - 40  # the cards
    while sum(reel_seconds(m["chosen"]) for m in matches) > budget:
        orbs = [(h.get("score", 0), m, h) for m in matches for h in m["chosen"] if h["kind"] in ("orbit", "cross")]
        if not orbs:
            break
        _, m, h = min(orbs, key=lambda x: x[0])
        m["chosen"].remove(h)
        log(f"reel over {args.max_minutes} min: dropped the {h['kind']} at {h['t0']:.0f} s of match {m['n']}")

    with tempfile.TemporaryDirectory() as t:
        tmp = Path(t)
        segs: list[Path] = []
        title = work / "title.mp4"
        card_png([(args.title, 56, "white"), ("", 20, "white")] +
                 [(m["label"], 36, "#9ad1ff") for m in matches] +
                 [("", 20, "white"), ("Team A = control, team B = the brain under test", 30, "#cccccc"),
                  ("Same seed, 2 halves per match; highlights: " +
                   ("cross kicks (magenta line: ball to the cross target), goals" if args.crosses else
                    "orbits, goals, shots"), 30, "#cccccc")],
                 cards / "title.png", tmp)
        card_clip(cards / "title.png", 3.0, title)
        segs.append(title)
        for m in matches:
            segs += render_match(m, work, out, workspaces, tmp, not args.no_full)
        # stats cards
        if args.crosses:
            card_png([("Cross kicks per team", 40, "white"), ("", 10, "white")] +
                     [(ln, 24, "white") for ln in cross_table_lines(matches, args.a_name)] +
                     [("", 12, "white"), ("Percentages over the struck crosses; 'reached' = nearest other robot within "
                                          "0.5 m of the ball in 4 s.", 20, "#f2c14e")],
                     cards / "stats_table.png", tmp, mono=True)
            card_clip(cards / "stats_table.png", 6.0, work / "stats_table.mp4")
            segs.append(work / "stats_table.mp4")
            for m in matches:
                card_png([(f"Match {m['n']}: {m['label']}", 34, "#9ad1ff"), ("", 10, "white")] +
                         [(ln, 28, "white") for ln in match_card_lines(m, args.a_name)], cards / f"match{m['n']}.png", tmp)
                card_clip(cards / f"match{m['n']}.png", 4.0, work / f"match{m['n']}_card.mp4")
                segs.append(work / f"match{m['n']}_card.mp4")
        else:
            card_png([("Stats per match and team", 40, "white"), ("", 10, "white")] +
                     [(ln, 20, "white") for ln in stats_table_lines(matches, args.a_name)], cards / "stats_table.png",
                     tmp, mono=True)
            card_clip(cards / "stats_table.png", 6.0, work / "stats_table.mp4")
            segs.append(work / "stats_table.mp4")
        base = next((m for m in matches if m["kind"] == "baseline"), None)
        var = next((m for m in matches if m["kind"] != "baseline"), None)
        if base and var and not args.crosses:
            card_png([(f"Team B: {base['b_name']} vs {var['b_name']}", 44, "white"),
                      ("team A (same brain both matches) is the control", 26, "#9ad1ff"), ("", 10, "white")] +
                     [(ln, 22, "white") for ln in headline_lines(base, var, args.a_name)] +
                     [("", 12, "white"), ("Matches are not bit-identical: same seed and spawn, but play diverges.", 24, "#f2c14e"),
                      ("A handful of orbit moments per match is a small sample: judge with the highlights.", 24, "#f2c14e")],
                     cards / "headline.png", tmp, mono=True)
            card_clip(cards / "headline.png", 6.0, work / "headline.mp4")
            segs.append(work / "headline.mp4")
        concat(segs, out / "highlights.mp4")
    (out / "summary.md").write_text(summary_md(matches, args.a_name, args))
    (out / "events.json").write_text(json.dumps(events_json(matches), indent=1, default=str))
    log(f"highlights: {out / 'highlights.mp4'} ({sbs.duration(str(out / 'highlights.mp4')):.0f} s)")
    log(f"summary: {out / 'summary.md'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
