#!/usr/bin/env python3
"""Shot-by-shot comparison of two keepers that faced the same shots (keeper drills run with ab_match.py).

  python3 tools/strategy/compare.py drill_a drill_b --matches 2 [--results-dir results]

Reads results/<tag>_<m>.shots.jsonl and .trace.jsonl for m = 1..matches (grading each with drill_report.py), pairs
the shots by (match, shot number), checks that both keepers faced the same planned shot, and prints the outcome
tallies, an exact McNemar test on the shots graded saved/goal for both, and saved/goal by shot speed.
Both drills must use the same --drill-shots, --shot-speed, --shot-approach and --matches (match m uses seed m).
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
import subprocess
import sys
from pathlib import Path

REPORT = Path(__file__).resolve().parent / "drill_report.py"


def load(results: Path, tag: str, m: int) -> dict[int, dict]:
    stem = results / f"{tag}_{m}"
    p = subprocess.run([sys.executable, str(REPORT), str(stem)], capture_output=True, text=True)
    drill = Path(f"{stem}.drill.json")
    if p.returncode != 0 or not drill.exists():
        raise SystemExit(f"could not grade {stem}: {(p.stderr or p.stdout).strip()[-500:]}")
    return {s["n"]: s for s in json.loads(drill.read_text())}


def mcnemar_p(b: int, c: int) -> float:
    """Exact two-sided McNemar p-value from the discordant counts b and c (1.0 when there are none)."""
    n = b + c
    if not n:
        return 1.0
    return min(1.0, 2 * sum(math.comb(n, i) for i in range(min(b, c) + 1)) / 2 ** n)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("tag_a", help="first keeper's tag (results/<tag>_<m>.*)")
    ap.add_argument("tag_b", help="second keeper's tag")
    ap.add_argument("--matches", type=int, default=1, help="matches per tag to pair (default 1)")
    ap.add_argument("--results-dir", type=Path, default=Path(__file__).resolve().parent.parent.parent / "results")
    a = ap.parse_args()
    A, B = a.tag_a, a.tag_b

    pairs = []
    for m in range(1, a.matches + 1):
        da, db = load(a.results_dir, A, m), load(a.results_dir, B, m)
        for n in sorted(set(da) & set(db)):
            sa, sb = da[n], db[n]
            same = (sa["planned"], sa["target_y"], sa["speed"]) == (sb["planned"], sb["target_y"], sb["speed"])
            if not same:
                print(f"!! match {m} shot {n} differs: {sa['planned']} vs {sb['planned']}")
            pairs.append((m, n, sa, sb))
    if not pairs:
        raise SystemExit("no shots in common")

    def tally(i: int) -> dict[str, int]:
        c: dict[str, int] = {}
        for p in pairs:
            o = p[2 + i]["outcome"]
            c[o] = c.get(o, 0) + 1
        return c

    print(f"{len(pairs)} shots faced by both")
    for i, tag in enumerate((A, B)):
        c = tally(i)
        on = c.get("saved", 0) + c.get("goal", 0)
        kp = [p[2 + i]["keeper_to_path"] for p in pairs if p[2 + i].get("keeper_to_path") is not None]
        med = f"{statistics.median(kp):.2f} m" if kp else "n/a"
        print(f"{tag}: {c}  save% {100 * c.get('saved', 0) / max(1, on):.0f}  keeper off path median {med}")
    # discordant pairs among shots both graded saved/goal
    both = [p for p in pairs if p[2]["outcome"] in ("saved", "goal") and p[3]["outcome"] in ("saved", "goal")]
    a_only = sum(p[2]["outcome"] == "saved" and p[3]["outcome"] == "goal" for p in both)
    b_only = sum(p[2]["outcome"] == "goal" and p[3]["outcome"] == "saved" for p in both)
    both_s = sum(p[2]["outcome"] == "saved" and p[3]["outcome"] == "saved" for p in both)
    both_g = sum(p[2]["outcome"] == "goal" and p[3]["outcome"] == "goal" for p in both)
    pval = mcnemar_p(a_only, b_only)
    print(f"of {len(both)} shots graded for both: both saved {both_s}, both conceded {both_g}, "
          f"only {A} saved {a_only}, only {B} saved {b_only}  (exact McNemar p = {pval:.2f})")
    print("\nby speed (saved/goal):")
    for v in sorted({p[2]["speed"] for p in pairs}):
        row = []
        for i in (0, 1):
            ps = [p[2 + i]["outcome"] for p in pairs if p[2]["speed"] == v]
            row.append(f"{ps.count('saved')}/{ps.count('goal')}")
        print(f"  {v:g} m/s  {A} {row[0]}   {B} {row[1]}")


if __name__ == "__main__":
    main()
