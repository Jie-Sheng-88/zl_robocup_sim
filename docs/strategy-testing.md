# Strategy testing: A/B matches, keeper drills and scenarios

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
| `scenario.py` | Runs a scenario file (YAML): places robots and ball, watches a brain, grades it, optionally records. |
| `before_after.py` | One command: a scenario file on two brain workspaces, side-by-side video and `summary.md`. |
| `side_by_side.py` | Joins the clips of two brains into one video (used by `before_after.py`). |
| `orbit_scenario.py` | `scenario.py` on the built-in goal-side-orbit file (`scenarios/goal_side_orbit.yaml`). |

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

## Placement scenarios (scenario files)

`scenario.py FILE.yaml` teleports one or more robots and the ball to starts given in the robot's own field frame (own
goal at x = -7, attacking +x), lets the brain play, and grades what it does. Everything about a test lives in the
YAML file, so testing a new brain change means writing a file, not code. Run it with the sim up and the robots
standing and playing (e.g. `docker/sim.sh up --robots robot_05 --brain-ws-b <your brain workspace> --no-layout`):

```bash
docker/sim.sh exec "cd /ws/zl_robocup_sim && python3 tools/strategy/scenario.py tools/strategy/scenarios/example_decisions.yaml --list"
docker/sim.sh exec "cd /ws/zl_robocup_sim && python3 tools/strategy/scenario.py FILE.yaml all --repeat 3"
docker/sim.sh exec "cd /ws/zl_robocup_sim && python3 tools/strategy/scenario.py FILE.yaml NAME --timeout 20"
```

Usage: `scenario.py FILE.yaml [NAME|all] [--repeat N] [--brain-ws WS] [--record DIR --label L] [--list]`. More options:
`--robot` and `--timeout` (override the file's for every scenario), `--brain-ws` (default `$BRAIN_WS`, else `brain_ws`
of `inventory.local.yaml`; only for the optional telemetry of the `orbit` check), `--out` (JSONL, one line per run,
default `results/scenario/<file stem>_<timestamp>.jsonl`). Exit status is non-zero if any run fails.

### Scenario file format

```yaml
description: "..."            # what the change does and what to look for (goes into the before/after summary)
robots_needed: [robot_05]     # robots that must be up; the runner waits for /soccer/brain_strategy/<r> or ground truth of each
defaults:                     # applied to every scenario unless it sets the same field
  robot: robot_05             # the robot being graded (its decisions, pose and team frame are used)
  timeout: 15                 # seconds per run
  view: {distance: 4.5, elevation: -65}
scenarios:
  goal-side-right:            # the name used on the command line and in clip names
    desc: "..."
    ball: [1.0, -2.0]         # own field frame of `robot` (own goal at x = -7)
    robot: {r: 0.92, phi: 0.2}   # one of three forms, see below
    others:                   # optional extra robots, each in ITS OWN team's field frame
      - {robot: robot_02, x: 2.0, y: -1.0, th: 3.14}    # (must also be in robots_needed)
    gc: {kick_off: own}       # own | opponent (default own): who kicks off; the GameController is set to PLAYING
    check: {type: orbit, expect: +1}
    view: {center: ball}
```

Robot start poses (all in the robot's own field frame, angles in radians):

| Form | Meaning |
|---|---|
| `{r: 0.92, phi: 0.2}` | polar from the ball: `r` metres away at angle `phi` seen from the ball, facing the ball |
| `{phi_off: 0.7, r: 0.6}` | like polar, but `phi_off` is measured from the spot behind the ball (on the line from the ball to the opponent goal centre) |
| `{x: -1.5, y: 0.0, th: 0.0}` | absolute position and heading |

Checks (`check.type`):

| Type | Fields | Verdict |
|---|---|---|
| `orbit` | `expect: +1 \| -1 \| short` | the striker-orbit grading described below |
| `decisions` | `must_see: [..]`, `must_not_see: [..]`, `end_on: [..]`, `min_time: s` | PASS if every `must_see` decision appeared and no `must_not_see` one did. The run ends early when an `end_on` decision is current after `min_time` seconds, else at the timeout. To require that the run reaches that decision, list it in `must_see` too. |
| `watch` | none | no verdict (result `WATCH`): record and report only |

Every check reports the decision counts (every strategy message of the run, not only the 10 Hz samples), the ball's
largest displacement from its start, the robot's path length and why the run ended (`end`: `timeout`, `behind`,
`decision:<name>`). `view` sets the recording camera: `center: ball` (default) or `lookat: [x, y]` (own frame), with
`distance` (m, default 4.5), `elevation` (deg, negative = looking down, default -65) and `azimuth_own` (deg, 0 = looking
along the robot's attack direction, own goal at the bottom of the image; positive turns counter-clockwise seen from
above). A bad field gives an error naming the file and the field (unknown fields are rejected, so typos do not pass
silently). `scenarios/example_decisions.yaml` is a small `decisions` example to copy.

Placement is verified: the tool re-sends it until the robot is seen within 0.15 m and the ball within 0.1 m of the
placed values (the `others` are placed with it but not verified), and only decisions received after that count. A run
that cannot be set up (GameController not PLAY, teleport not seen within 2 s) is a FAIL with the reason. The robot may
still be moving when it is placed; that is fine. The sim is not deterministic, so use `--repeat`.

Referee: so that a run never depends on how the previous one ended (a goal puts the GameController in READY with the
other team kicking off), the tool turns the match manager's auto referee off (restored at exit) and, before every run,
sets the GameController to PLAYING with the kick-off team given by `gc.kick_off` through the panel (`:8090`), then waits
until the brain reports `gc` PLAY. If that never happens, the run is a FAIL with the reason.

Recording: `--record DIR --label L` (DIR a path the sim can write: in the container the repo is `/ws/zl_robocup_sim`;
needs the sim's window, not `--headless`) writes one clip per run, `<L>__<scenario>__<n>.mp4`, plus a sidecar `.json`
(scenario, n, label, result, end, a one-line `summary`, ...). The clip starts when the placement is verified and ends
1.5 s after the run.

### The built-in orbit scenarios: goal-side orbit

`orbit_scenario.py` is `scenario.py` on `scenarios/goal_side_orbit.yaml` (same options as before:
`orbit_scenario.py all --robot robot_05`, `--repeat`, `--record`, default JSONL `results/orbit/<timestamp>.jsonl`).
It tests how a striker circles the ball. Built for a brain whose `Adjust` (and Chase `circle_back`) orbits on the
own-goal side: with the robot ahead of or beside the ball (|deltaDir| > 90 deg) it latches the arc that passes between
the ball and its own goal (CCW on the right side of the pitch, y < 0; CW on the left), releases below 60 deg, and keeps
the shorter arc for small corrections.

![Goal-side orbit sketch](images/goal-side-orbit.png)

Sketch: own goal at the bottom, robot = square, ball = circle; turquoise = the goal-side arc expected, red = the
touch-line arc (the shorter one, which the old rule took).

| Scenario | Start (own frame) | Expected |
|---|---|---|
| `goal-side-right` | ball (1, -2); robot 0.92 m from the ball at 0.2 rad, facing it | CCW via the own-goal side (shorter arc is CW) |
| `goal-side-left` | mirror: ball (1, +2), angle -0.2 rad | CW |
| `behind-ball` | ball (1, -2); robot 0.6 m away, 0.7 rad (40 deg) off the spot behind the ball | no latch, shorter arc, no wobble |

```bash
docker/sim.sh exec "cd /ws/zl_robocup_sim && python3 tools/strategy/orbit_scenario.py all"
docker/sim.sh exec "cd /ws/zl_robocup_sim && python3 tools/strategy/orbit_scenario.py goal-side-right --repeat 3 --timeout 20"
```

An `orbit` run ends at the timeout, when the decision becomes a kick (`kick`, `auto_visual_kick`, `cross`,
`kickoff_walk`), or when the robot is behind the ball (within 0.35 rad of the kick line, closer than 0.7 m). Per run it
prints:

- observed orbit direction: the net change of the robot's angle around the ball (from ground truth) until it first
  gets within 0.35 rad of the spot behind the ball, next to the shorter-arc direction (what the old rule does);
- goal side: whether the path crossed the ball-to-own-goal ray on the way;
- time to get behind the ball and the decisions seen (with sample counts; a `kickoff_walk` is flagged);
- optional telemetry (`/soccer/telemetry/events`, needs a brain workspace that defines `brain/msg/TelemetryEvent`):
  `orbitSign` values from `adjust5`, `circleBackDir` from `Chase4`, and the number of `adjust5` events received.
  The brain caps each path at 5 Hz and drops repeated text, and `adjust5` logs `enter` every tick, so the
  `deltaDir ... orbitSign` line practically never gets through (none seen in many adjust-heavy runs): `orbitSign -` is
  normal and says nothing. Judge the run by the measured path;
- wobble: sign reversals of the angular velocity (|dphi| > 0.03 rad per 0.2 s) and the largest deviation from the kick
  line after first arriving; and the ball's displacement (flagged above 0.3 m: the robot shoved it).

Verdicts of the `orbit` check:

- PASS, `expect: +1` / `-1`: the robot got behind the ball (arrived), in the expected direction, via the own-goal side.
  Not arriving (timeout, or a kick decision first) is a FAIL, shown with its `end` reason.
- `expect: short` (`behind-ball`): PASS if the net direction is the shorter arc, with at most 2 reversals, and the robot
  arrived, or a kick decision ended the run after it had orbited at least 0.1 rad. If a kick decision ended the run
  before it moved (the brain handed to the vision kick at once, `handed to the kick before Adjust moved`) the result is
  INCONCLUSIVE, not PASS; anything else is FAIL.

## Before/after scenario test for a brain PR

`before_after.py` turns "does this brain PR do what it claims?" into one command: the same scenario file runs on the
baseline brain and on the PR's brain, and you get a side-by-side video and a table to paste into the PR. Run it on the
host (it drives `docker/sim.sh`, needs ffmpeg, and needs a display for the sim's window; `DISPLAY` defaults to `:0`).

1. Build both brain workspaces, each a separate checkout (baseline and PR), under `ZL_WORKSPACES` (default: this repo's
   parent folder):
   ```bash
   docker/sim.sh build-brain ../brain_main --cmake-args -DENABLE_RERUN=OFF
   docker/sim.sh build-brain ../brain_pr   --cmake-args -DENABLE_RERUN=OFF
   ```
   `-DENABLE_RERUN=OFF` because the `build.sh` of some brain workspaces forces an optional Rerun C++ recorder that the
   container image does not have. `--build` on `before_after.py` runs these two builds first. A workspace without
   `install/setup.bash`, or outside `ZL_WORKSPACES`, is refused with an explanation.
2. Write the scenario file for the PR (copy `scenarios/example_decisions.yaml` or `scenarios/goal_side_orbit.yaml`):
   describe in `description` what the PR changes and what to look for, and one scenario per situation, with a `check`.
   Check it with `scenario.py FILE.yaml --list` (no sim needed).
3. Run:
   ```bash
   python3 tools/strategy/before_after.py --scenarios my_pr.yaml --before ../brain_main --after ../brain_pr \
       --before-label main --after-label "PR #9" --repeat 2
   ```
   Options: `--robots "robot_05"` (default: `robots_needed` of the file), `--repeat N`, `--only NAME`, `--out DIR`
   (default `results/before_after/<file stem>_<timestamp>`; must be under this repo), `--build`.

For each side, in turn, it runs `docker/sim.sh down`, then `docker/sim.sh up --robots ... --brain-ws-a WS --brain-ws-b WS
--no-layout`, checks that every `brain_node` process runs from that workspace (otherwise it aborts: you would be
comparing a brain with itself), then runs `scenario.py` with `--record`. It then joins the clips and writes the
summary. The sim is left up on the AFTER brain (`docker/sim.sh down` stops it).

What you get in the output folder:

| File | Contents |
|---|---|
| `side_by_side.mp4` | before on the left, after on the right, one pair per scenario run, each labelled with its verdict, with the scenario name, run number and a timer |
| `summary.md` | markdown to paste into the PR comment: the file's description, both workspaces' last commit, a table (scenario, run, before result, after result, key numbers) and the pass counts |
| `before/`, `after/` | the clips, their sidecars, `runs.jsonl` (one row per run) and `scenario.log` |

Reading the verdicts: PASS / FAIL come from each scenario's check. The sim is not deterministic, so look at all runs
(`--repeat 2` or more), not one; a change shows as FAIL before and PASS after, in most runs. INCONCLUSIVE means the
brain handed over to the kick before the behaviour could be seen. WATCH means the scenario has no verdict: look at the
video. A FAIL with `(error)` is a run that could not be set up (see its reason in the key numbers); it says nothing about
the brain. The key numbers are the decisions seen, the ball's displacement and the robot's path, plus the orbit
direction for `orbit` checks. Placements, order and ball are fixed, so both brains see identical runs.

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

## Highlights from several camera angles (state log + `sim_replay`)

The live viewer has one camera and a headless sim has no GL, so a match is logged and rendered afterwards.

1. Start the sim with a fixed spawn if you want the same starting poses again: `docker/sim.sh up ... --seed N`
   (`spawn_seed` in the sim params; N > 0, default random; `errors.seed` is not touched).
2. Log the state while the match runs: publish `start /ws/zl_robocup_sim/results/<name>` to `/sim/statelog`
   (std_msgs/String, domain 10; same DDS setup as the helpers in `ab_match.py`), and `stop` at the end. Works headless.
   Format: [topics.md](topics.md#state-log-format-simstatelog). Note the sim time of the window you want (the log's first
   and last sim time are printed when `sim_replay` rejects a window).
3. Render: `source /ws/zl_robocup_sim/install/setup.bash` then in the container

   ```
   ros2 run mj_sim sim_replay --dir /ws/zl_robocup_sim/results/<name> --shots shots.json --out clip.mp4 \
       [--width 1280 --height 720 --fps 30]
   ```

   Rendering is offscreen through a hidden GLFW window, which still needs an X display: `docker/sim.sh` forwards the
   host display when `$DISPLAY` is set on the host (run `docker/sim.sh start` with it set). ffmpeg encodes (libx264).

`shots.json` is a list of shots rendered one after the other into one mp4:

```json
[{"t0": 193.0, "t1": 196.0, "speed": 1.0,
  "camera": {"type": "free", "lookat": [0, 0, 0], "distance": 16, "azimuth": 90, "elevation": -90},
  "camera_end": {"type": "free", "lookat": [3, 0, 0], "distance": 8, "azimuth": 90, "elevation": -60},
  "focus_robot": "robot_05", "trail_s": 4.0, "guard": {"own_goal_x": -7.0}, "hold_s": 0.5}]
```

| Key | Meaning |
|---|---|
| `t0`, `t1` | sim-time window (must lie inside the log) |
| `speed` | playback speed, 0.5 = slow motion |
| `camera`, `camera_end` | camera at the start and (optional) end of the shot, interpolated linearly. Angles in degrees, MuJoCo free-camera convention (elevation -90 = straight down) |
| `focus_robot` | `robot_0N`: draws a ring around it and, with `trail_s`, its path over the last `trail_s` seconds |
| `guard` | `{"own_goal_x": X}`: line from the ball to the middle of the goal line at x = X |
| `hold_s` | freeze the last frame for this long |

Cameras: `{"type":"free","lookat":[x,y,z],"distance":d,"azimuth":a,"elevation":e}`,
`{"type":"track","body":"<body or robot_0N>","distance":d,"azimuth":a,"elevation":e}`,
`{"type":"behind","robot":"robot_0N","distance":d,"elevation":e,"height":z}` (azimuth follows the robot's heading;
looks at the robot's x, y at height z). The ball always gets a marker. There is no text in the renderer; add it with
ffmpeg `drawtext`. Bad input makes `sim_replay` exit non-zero with a message.

## Match comparison with highlights

`match_compare.py` answers "does this brain change hold up in real 3v3 play?" with two matches on the same seed:
match 1 is main against main (the baseline), match 2 is main (team A, the unchanged control) against the change (team B).
Run it on the host (docker, ffmpeg, a display for the renderer):

```bash
python3 tools/strategy/match_compare.py --main ../brain_main --pr ../brain_pr --main-label main --pr-label "PR #9" \
    --seed 7 --half-minutes 2.5 --out results/match_compare/pr9
```

Options: `--build` (build both workspaces first), `--skip-matches` (rerun only the highlights on the matches already in
`--out`), `--seed N` (same spawn poses in both matches), any other option goes to `highlights.py` (`--max-orbits`,
`--max-shots`, `--max-minutes`, `--no-full`). Each match runs `ab_match.py --quick --players 3 --seed N --statelog` in the
container (one period of 2 x `--half-minutes`, so 5 minutes of play by default plus about a minute of start-up), and
while it runs the tool checks that the `brain_node` processes come from the two workspaces.

`ab_match.py --seed N` passes the seed to `up` (fixed spawn poses; in a keeper drill it also replaces the match index as
the shot seed) and writes it to the meta file. `--statelog` logs the sim state to `<tag>_<n>.state/` from kick-off to the
end ([state log format](topics.md#state-log-format-simstatelog)); the trace rows carry the unix time `wall` that lines
them up with the log.

`highlights.py` (also usable on its own, see its docstring) does the rest, per match:

- **Orbit moments** (per robot, own frame, own goal at x = -7): the decision is `chase`, `adjust`, `clear_chase` or
  `clear_adjust` (the striker's chase/adjust and the keeper's clearance versions; `assist`, `kick`, `auto_visual_kick`,
  `retreat`, `hold`... are not orbits), the robot is within 1.5 m of the ball, and |deltaDir| > 90 deg, where deltaDir is
  the angle between ball-to-robot and ball-to-the-spot-behind-the-ball (on the line from the opponent goal centre
  through the ball). It ends when |deltaDir| < 45 deg ("got behind"), the decision has left the family for 0.3 s, the
  ball moved more than 1 m, the robot is farther than 2.5 m, or after 12 s; shorter than 0.6 s is dropped.
  Each moment records the side (the sign of the net swept angle around the ball against the direction of the arc
  that passes between the ball and the own goal; `none` if it swept less than 0.35 rad), the time to get behind, and
  whether an opponent came within 0.5 m of the ball ("lost the ball").
- **Goals** (score steps) and **shots** (ball faster than 2 m/s whose straight path crosses a goal line within
  |y| < 1.3 m in under 4 s; deduped within 2 s).
- **Selection**: every goal, up to 3 shots, up to 6 orbits ranked for contrast (team B first; the long, lost-ball,
  touch-line orbits in the baseline match, the goal-side ones that got behind quickly in the change's match). The reel is
  trimmed to `--max-minutes` (8) by dropping the weakest orbits.
- **Cameras** (world frame = team B's own frame; team A's frame is the world rotated by 180 deg): orbit = wide (free
  camera, elevation -70, distance 10, azimuth chosen so the focus robot's own goal is at the bottom of the picture),
  close-up (track the robot, 2.5 m, 0.5x slow motion) and behind the robot; goal or shot = wide plus a view from behind
  the goal. All carry the focus ring, a 5 s trail and the own-goal guard line. One `sim_replay` call per match renders
  every shot (the model is loaded once) and a second one the full match; the clips are cut from the result.
- **Overlays** (ffmpeg drawtext): the match label top left, the match clock (PLAYING time) top right, the event text and
  the camera name at the bottom.
- **Stats** per match and team: goals, shots, orbit moments, % via the goal side, median time to get behind, % that got
  behind, % that lost the ball, a possession proxy (share of the time the team's nearest robot is nearer the ball than
  the other team's), mean ball distance to the own goal. Two cards: the full table, and team B baseline against team B
  with the change, with team A as the control.

Output in `--out`:

| File | Contents |
|---|---|
| `highlights.mp4` | title card, match 1 highlights, match 2 highlights, the two stats cards |
| `match1_full.mp4`, `match2_full.mp4` | the whole match, wide, 1x, team B's own goal at the bottom |
| `summary.md` | the stats tables, the list of highlights with match clock and sim time, the file list |
| `events.json` | every detected orbit moment, goal and shot, with what was selected |
| `cards/`, `work/` | the cards as PNG; shots files, raw renders and clips |
| `match<n>_1.*` | the matches' trace, meta, logs and `match<n>_1.state/` (about 180 MB each) |

Limits: matches are not bit-identical even on one seed (the brains' timing varies), so the control team A and a handful
of orbit moments per match make this a guide, not a verdict; judge the behaviour in the highlights. The state-log time
of a trace row comes from its `wall` stamp (traces made before it existed are assumed to start with the log). The
stats cards are drawn with ffmpeg (no matplotlib needed).

### Cross highlights

`highlights.py --crosses` makes a reel of the `cross` decisions (the striker kicks to a point in front of the
opponent's penalty box instead of shooting) of one recorded match, plus its goals (`--no-goals` drops them,
`--max-crosses N` caps the crosses, default 10, struck ones first):

```bash
python3 tools/strategy/highlights.py --crosses --match results/cross_pr12/cross_1 --label "Red: PR #12 (cross) vs Blue: main" \
    --b-name "PR #12" --a-name main --out results/cross_pr12 --title "Cross kicks: PR #12 (red) vs main (blue)"
```

Each cross gets a wide view (kick spot and target), a 0.5x close-up of the kicker and a ball-follow view; a magenta
line runs from the ball to the cross target (`target` in the `sim_replay` shots file, needs a rebuilt `sim_replay`).
The target is taken as `(length/2 - penalty_dist/2, 0)` in the kicker's frame = (5.95, 0) on the adult-size pitch
(length 14, penalty dist 2.1). The stats card gives per team: crosses, struck, median distance of the ball from the
target 2.5 s after the strike, reached by a teammate / intercepted by an opponent (nearest robot within 0.5 m of the
ball within 4 s), goals within 8 s. `summary.md` lists the crosses with their match clock.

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
`sim_t` (seconds since the recorder started), `wall` (unix time, to line a row up with the state log), and `robots`, a list of `robot`, `id`, `team` (`home`/`away`), `x`, `y`, `theta`, `decision` and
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
