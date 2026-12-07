# Strategy testing: A/B matches and keeper drills

`tools/strategy/` plays recorded matches on this sim with a different brain workspace on each team, so you can
compare a strategy change (a feature branch) against a baseline (main) with numbers instead of impressions. The
tools run in the same environment as `./robocup_sim` (ROS 2 Humble), from the repo root. On a host without ROS
use the container from [Running in Docker](../README.md#running-in-docker-any-linux-host) and prefix each command:
`docker/sim.sh exec "cd /ws/zl_robocup_sim && python3 tools/strategy/ab_match.py ..."`. The examples below omit that
prefix; inside the container, give brain workspaces by their host path (they are mounted at the same path).

| Tool | Purpose |
|---|---|
| `ab_match.py` | Brings the sim up, plays one or more matches or keeper drills, records them, tears down. |
| `recorder.py` | Writes the trace (`.trace.jsonl`) and meta (`.json`) of a match. Started by `ab_match.py`. |
| `keeper_drill.py` | Fires fixed, seeded shots at team A's goal. Started by `ab_match.py --keeper-drill`. |
| `drill_report.py` | Grades each shot of a drill: goal, saved, blocked, wide, short, ... |
| `compare.py` | Shot-by-shot paired comparison of two keepers that faced the same shots (McNemar). |

## Prerequisites

- The sim built in this repo (`./build.sh`, or `docker/sim.sh build`) and `./robocup_sim doctor` clean. In the
  container (`docker/sim.sh image`, `docker/sim.sh start`) the brain workspaces must live under `ZL_WORKSPACES`
  (default: this repo's parent directory) and be built there with `docker/sim.sh build-brain DIR`.
- Two **built** brain workspaces (each has `install/setup.bash`). Typically your feature branch and main, as separate
  checkouts so both can stay built:
  ```bash
  git worktree add ../brain_feature feature-branch      # run in your brain repo; then build it as usual
  ```
- Both workspaces must define the same GameController messages: both teams read the one `/soccer/game_controller`
  topic that workspace A's receiver publishes. `ab_match.py` refuses a pairing that differs.
- Workspace A must provide `brain/game_controller_node` (the brains' GameController receiver). Robot poses reach
  the referee through this repo's own `referee_ui/app/pose_reporter.py`.
- The sim's brain profile (`configs/brain/sim_profile.yaml`, the brains' last parameter layer) sets
  `game.field_type: adult_size`, the sim's pitch, so the field needs no `--brain-config`. For a brain whose sim
  profile is not its last layer but that reads `~/agents/soccer/brain.yaml`, pass
  `--brain-config tools/strategy/examples/brain_field_adult_size.yaml` (the `adult_size` field preset). The file is copied
  to `~/agents/soccer/brain.yaml` before the brains start; an existing, different `brain.yaml` is saved as
  `brain.yaml.bak` and put back when the run ends. Without `--brain-config` that file is not touched.

Only one sim run at a time: `ab_match.py` runs `./robocup_sim down` first and again at the end. The match's line-up
goes to `runtime/ab_match.roster.yaml`, passed to `up` with `--roster`; your own `roster.local.yaml` is left alone.

## Quick A/B match, 3v3

```bash
python3 tools/strategy/ab_match.py --brain-a ../brain_feature --brain-b ../brain_main \
    --players 3 --half-minutes 5 --brain-config tools/strategy/examples/brain_field_adult_size.yaml --tag feat_vs_main
```

Team A runs `--brain-a`, team B runs `--brain-b` (default: the same as A). `--players 1|2|3` picks the default
lineups; `--lineup A=goal_keeper B=striker,striker` sets uneven teams (a team may be left out entirely, then no
workspace is needed for it). The referee in this setup has one period, so a match lasts `2 x --half-minutes`; it is
kicked off automatically (INITIAL, READY, SET, PLAYING). Watch it on http://localhost:8090 (referee panel) and
http://localhost:8092 (match manager), or add `--viewer` for the MuJoCo window. `--manual` leaves every button to you.

`--quick` skips the walk-on: after stand-up every robot is put straight onto its spot (via
`/sim/set_robot_pose_0N`) and the panel goes straight to PLAYING. `--matches N` plays N matches in a row.

## Keeper drill with fixed shots

Tests team A's goalkeeper against diagonal shots from wide, alone on the pitch:

```bash
python3 tools/strategy/ab_match.py --brain-a ../brain_feature --lineup A=goal_keeper \
    --keeper-drill 3 --shot-approach 3 --shot-speed 2,3,4,5 --quick --drill-shots 40 --tag drill_feature \
    --brain-config tools/strategy/examples/brain_field_adult_size.yaml
python3 tools/strategy/drill_report.py results/drill_feature_1
```

- `--keeper-drill SECS`: a shot every SECS seconds of open play, alternating left and right of the goal.
- `--shot-speed`: `5` (fixed), `3-6` (random in range) or `2,3,4,5` (each in turn, once from each side).
- `--shot-approach M_S`: the ball is rolled to each shot's start at this speed so the keeper can track it (0 = placed).
- `--drill-shots N`: end the match after N shots, or when the clock runs out (the clock is stretched with a
  margin; a clear warning says so if fewer than N shots were fired). Shot n of match m is drawn from its own random stream
  (seed m, shot n), so any keeper run with the same options faces the same shots in the same order; a shot dropped
  because play stopped is retried as the same shot. `--matches M` runs seeds 1..M for more distinct shots.
- `--drill-shot-ids 2,4`: fire just those shot numbers of each match's seed (match n uses seed n), e.g. to replay the shots two keepers
  disagreed on.

`drill_report.py` finds each shot in the trace and follows it for up to 5 s of play (`--window`). Outcomes: `goal`,
`saved` (the keeper touched it first and it stayed out), `blocked` (another team A robot), `attacker`, `wide`,
`short`, `open` (still rolling when play stopped), `not in trace`. It also prints how far the keeper stood from the
ball's path at the shot, its closest approach, and the brain decisions it reported meanwhile. It writes
`<tag>.drill.json` next to the inputs.

## Comparing two keepers

Run the same drill once per workspace, with different tags and otherwise identical options:

```bash
python3 tools/strategy/ab_match.py --brain-a ../brain_feature --lineup A=goal_keeper --keeper-drill 3 \
    --shot-approach 3 --shot-speed 2,3,4,5 --quick --drill-shots 40 --tag drill_feature --brain-config ...
python3 tools/strategy/ab_match.py --brain-a ../brain_main    --lineup A=goal_keeper --keeper-drill 3 \
    --shot-approach 3 --shot-speed 2,3,4,5 --quick --drill-shots 40 --tag drill_main    --brain-config ...
python3 tools/strategy/compare.py drill_feature drill_main --matches 1
```

`compare.py TAG_A TAG_B [--matches N] [--results-dir DIR]` grades `results/<tag>_<m>` for m = 1..N and pairs the shots.
It prints a `!!` line if a shot's plan differs between the two (it should not), then:

- outcome tallies and save% (saved / (saved + goal)) per keeper, and the median distance the keeper stood off the
  ball's path when the shot was fired;
- among shots graded `saved` or `goal` for both keepers: both saved, both conceded, only A saved, only B saved, and
  the exact two-sided McNemar p-value. Only the discordant pairs (only A saved vs only B saved) carry information:
  a small p (say below 0.05) means the keepers really differ; a large p means the sample cannot tell them apart;
- saved/goal by shot speed for each keeper.

## Outputs

In `--out-dir` (default `results/`, gitignored). If `<tag>_1.trace.jsonl` already exists, the tag gets a timestamp
suffix so earlier runs are never overwritten.

| File | Contents |
|---|---|
| `<tag>_<n>.trace.jsonl` | one row per 0.1 s of PLAYING |
| `<tag>_<n>.json` | meta: goals, play time, brain labels and git short sha (`*` = dirty), field, team numbers |
| `<tag>_<n>.shots.jsonl` | keeper drill: one planned and fired shot per line |
| `<tag>_<n>.drill.json` | graded shots (from `drill_report.py`) |
| `<tag>_<n>.*.log` | receiver, referee panel, match manager, pose reporters, recorder, shooter |
| `matches.csv` | one row per match: tag, lineup, brains, half minutes, goals, play time, wall time |

Trace row fields (frame: team A's own, so team A defends x = -7 and attacks +x; team B is rotated to match):
`t` (seconds of PLAYING), `ball` (`x`, `y`, `vx`, `vy`), `state`, `half`, `score` (`home` = team A, `away` = team B),
`sim_t`, and `robots`, a list of `robot`, `id`, `team` (`home`/`away`), `x`, `y`, `theta`, `decision` and
`player_role` (from the brain's `/soccer/brain_strategy/<robot>` JSON), `penalized`. A few other fields (brain telemetry the
brain does not publish) are present but empty.

## Timing

Startup (sim, brains, stand-up) takes about 25 to 35 s, then play time. A 3v3 match of `--half-minutes 0.5` took
about 95 s wall. A drill with `--keeper-drill 3 --shot-approach 3` takes about 6 to 8 s per shot (6 shots about
80 s in total, 40 shots about 5 min). Matches in a row repeat the startup.

## Caveats

- The sim is not deterministic: replaying the same shot (or the same match) can change the outcome. Use enough
  shots (tens, over several seeds) before drawing conclusions, and look at the McNemar p-value rather than at the
  save percentages alone.
- Shots are planned identically, but the keeper's starting pose and the exact ball roll still vary slightly.
- The grader works from the 10 Hz trace; a few shots may come out `open` or `not in trace`. Those are left out of the
  paired test.
- Both teams share workspace A's GameController receiver; this is why their GameController messages must match.
