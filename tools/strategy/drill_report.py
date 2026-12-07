#!/usr/bin/env python3
"""Grade a keeper drill (ab_match.py --keeper-drill): what happened to each shot at team A's goal.

  python3 tools/strategy/drill_report.py results/<tag>      # reads <tag>.shots.jsonl + <tag>.trace.jsonl

Each shot is found in the trace where the ball leaves its origin at speed (after being rolled there and resting, or
placed there with --approach 0), then followed for up to --window seconds of play:

  goal     the ball crossed team A's goal line between the posts
  saved    team A's keeper touched the ball first (centre within --touch m while the ball's velocity turned by
           more than 25 deg or lost a third of its speed in 0.1 s) and it did not go in
  blocked  another team A robot touched it first
  attacker a team B robot touched it first
  wide     it crossed the goal line outside the posts untouched
  short    it stopped before the line untouched
  open     still rolling when the window closed, play stopped or the trace ended

Also: the keeper's distance to the ball's path when the shot was fired, its closest approach to the ball, and the
brain decisions it reported meanwhile. Coordinates are team A's frame (its goal line at x = -7). Stdlib only.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

GOAL_X, POST_Y = -7.0, 1.3


def load_jsonl(p: Path) -> list[dict]:
    return [json.loads(ln) for ln in p.read_text().splitlines() if ln.strip()]


def robot(row: dict, team: str, pid: int | None = None) -> list[dict]:
    return [r for r in row["robots"] if r["team"] == team and (pid is None or r["id"] == pid)]


def path_dist(px: float, py: float, s: dict) -> float:
    """Distance from (px, py) to the shot's segment, origin -> goal line."""
    ox, oy = s["x"], s["y"]
    d = math.radians(s["direction_deg"])
    ux, uy = math.cos(d), math.sin(d)
    length = (GOAL_X - ox) / ux if ux else 0.0
    t = max(0.0, min(length, (px - ox) * ux + (py - oy) * uy))
    return math.hypot(px - (ox + t * ux), py - (oy + t * uy))


def grade(rows: list[dict], i0: int, s: dict, window: float, touch: float) -> dict:
    t0 = rows[i0]["t"]
    k0 = robot(rows[i0], "home", 1)
    out = {"outcome": "open", "keeper_to_path": round(path_dist(k0[0]["x"], k0[0]["y"], s), 2) if k0 else None,
           "keeper_min_dist": None, "decisions": [], "t_end": None}
    kmin = math.inf
    prev = rows[i0]["ball"]
    away0 = rows[i0]["score"]["away"]
    for row in rows[i0 + 1:]:
        if row["score"]["away"] > away0:  # the referee gave team B a goal (the trace skips the stoppage)
            out["outcome"], out["t_end"] = "goal", out["t_end"] or round(row["t"] - t0, 2)
            break
        if row["t"] - t0 > window or row.get("state") != "PLAYING":
            break
        b = row["ball"]
        v0, v1 = math.hypot(prev["vx"], prev["vy"]), math.hypot(b["vx"], b["vy"])
        turn = (abs(math.atan2(prev["vx"] * b["vy"] - prev["vy"] * b["vx"], prev["vx"] * b["vx"] + prev["vy"] * b["vy"]))
                if v0 > 0.2 and v1 > 0.2 else 0.0)
        deflected = turn > math.radians(25) or (v0 > 0.5 and v1 < 0.67 * v0)
        prev = b
        for r in row["robots"]:
            d = math.hypot(r["x"] - b["x"], r["y"] - b["y"])
            if r["team"] == "home" and r["id"] == 1:
                kmin = min(kmin, d)
                dec = r.get("decision")
                if dec and (not out["decisions"] or out["decisions"][-1] != dec):
                    out["decisions"].append(dec)
            if d < touch and deflected and out["outcome"] == "open":
                out["outcome"] = ("saved" if r["id"] == 1 else "blocked") if r["team"] == "home" else "attacker"
                out["t_end"] = round(row["t"] - t0, 2)
        if b["x"] < GOAL_X:
            if abs(b["y"]) < POST_Y:
                out["outcome"] = "goal"  # even after a touch: it went in
            elif out["outcome"] == "open":
                out["outcome"] = "wide"
            out["t_end"] = out["t_end"] or round(row["t"] - t0, 2)
            break
        if out["outcome"] == "open" and math.hypot(b["vx"], b["vy"]) < 0.05 and row["t"] - t0 > 0.5:
            out["outcome"], out["t_end"] = "short", round(row["t"] - t0, 2)
        # after a touch keep watching to the end of the window: a parried ball can still go in
    out["keeper_min_dist"] = round(kmin, 2) if kmin < math.inf else None
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("tag", help="results/<tag> (without extension)")
    ap.add_argument("--window", type=float, default=5.0, help="seconds of play to follow each shot")
    ap.add_argument("--touch", type=float, default=0.6, help="robot centre to ball, m")
    a = ap.parse_args()
    shots = load_jsonl(Path(a.tag + ".shots.jsonl"))
    rows = load_jsonl(Path(a.tag + ".trace.jsonl"))
    graded, anchor = [], None  # anchor: (trace t, secs_remaining) of the last shot found
    for s in shots:
        near = 0.3 + 0.15 * s["speed"]  # the trace samples at 10 Hz: the ball is already on its way
        cands = []
        for i in range(1, len(rows)):  # the ball leaving the shot's origin at speed (or jumping to it)
            b, p = rows[i]["ball"], rows[i - 1]["ball"]
            if math.hypot(b["x"] - s["x"], b["y"] - s["y"]) >= near:
                continue
            jumped = math.hypot(p["x"] - s["x"], p["y"] - s["y"]) > near + 0.5
            kicked = (math.hypot(b["vx"], b["vy"]) > 0.5 * s["speed"]
                      and math.hypot(p["vx"], p["vy"]) < 0.4 * s["speed"]
                      and math.hypot(p["x"] - s["x"], p["y"] - s["y"]) < 0.4)
            if jumped or kicked:
                cands.append(i)
        if anchor and s.get("secs_remaining") is not None and anchor[1] is not None:
            expect = anchor[0] + (anchor[1] - s["secs_remaining"])  # their clock runs in play, like the trace's t
            cands = [i for i in cands if abs(rows[i]["t"] - expect) < 6.0]
            cands.sort(key=lambda i: abs(rows[i]["t"] - expect))
        elif anchor:
            cands = [i for i in cands if rows[i]["t"] > anchor[0]]
        if not cands:
            graded.append({**s, "outcome": "not in trace"})
            continue
        i = cands[0]
        anchor = (rows[i]["t"], s.get("secs_remaining"))
        graded.append({**s, "t": rows[i]["t"], **grade(rows, i, s, a.window, a.touch)})
    print(f"| # | t (s) | from | target y | speed | keeper off path | keeper closest | outcome | keeper decisions |")
    print("|---|---|---|---|---|---|---|---|---|")
    for g in graded:
        print(f"| {g['n']} | {g.get('t', '')} | {g['side']} ({g['x']:+.1f}, {g['y']:+.1f}) | {g['target_y']:+.2f} | "
              f"{g['speed']} | {g.get('keeper_to_path')} | {g.get('keeper_min_dist')} | {g['outcome']} | "
              f"{' > '.join(g.get('decisions', [])[:6])} |")
    counts: dict[str, int] = {}
    for g in graded:
        counts[g["outcome"]] = counts.get(g["outcome"], 0) + 1
    print("\n" + ", ".join(f"{k} {v}" for k, v in sorted(counts.items(), key=lambda kv: -kv[1])))
    Path(a.tag + ".drill.json").write_text(json.dumps(graded, indent=1))


if __name__ == "__main__":
    main()
