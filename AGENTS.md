# Notes for coding agents

This repo is a public fork. Keep private repository names, personal names, emails and home paths out of everything
you commit, and out of PR text.

## Testing a brain PR: scenario, before/after video

When the user asks to test a PR of the team's brain repo, run this flow every time. That is a ROS 2 workspace with
`src/brain` and `build.sh`, cloned next to this repo. It is not the public `zl_robocup_brain_demo`.

1. Set up the scenario the user describes.
2. Run it on `main` (before) and on the PR branch (after).
3. Compile a side-by-side video, before on the left and after on the right.

"Before" is `main` unless the user names another base. The full reference is `docs/strategy-testing.md`. The sim runs in
Docker (`docker/sim.sh`), so the host needs no ROS. Below, `$BRAIN` is the brain repo's checkout and `$WS` is the
folder both live in (`ZL_WORKSPACES`, which defaults to this repo's parent folder).

### 1. Check out both brains next to this repo

The sim container mounts `$WS`, so both workspaces must sit inside it.

```bash
git -C $BRAIN fetch origin
git -C $BRAIN worktree add --detach $WS/<brain>_main origin/main                     # before
git -C $BRAIN worktree add $WS/<brain>_pr<N> -b pr<N>-test origin/<PR branch>      # after (gh pr view N --json headRefName)
```

If these worktrees already exist, update them to the current `origin/main` and PR head. Never test a stale `main`.
These are local test checkouts: don't commit or push anything to the brain repo.

### 2. Build both in the sim container

```bash
docker/sim.sh build-brain $WS/<brain>_main  --cmake-args -DENABLE_RERUN=OFF
docker/sim.sh build-brain $WS/<brain>_pr<N> --cmake-args -DENABLE_RERUN=OFF
```

`-DENABLE_RERUN=OFF` is needed when the brain's `build.sh` turns on its optional C++ Rerun recorder, because the image
has no `rerun_sdk`. `before_after.py --build` runs the same build.

### 3. Write the scenario file

Write `results/scenarios/pr<N>_<topic>.yaml`. `results/` is not committed, so a PR's description stays out of this
public repo. Only commit a scenario under `tools/strategy/scenarios/` when it is reusable and described in generic
terms. `tools/strategy/scenarios/goal_side_orbit.yaml` is a worked example, and `docs/strategy-testing.md` gives the
full schema.

Turning the user's description, often a sketch, into the file:
- **Coordinates:** positions are in the tested robot's own field frame.
  - The own goal is at x = -7 and the robot attacks +x.
  - The pitch is 14 x 9, with touch lines at y = ±4.5. y < 0 is the right-hand side when attacking.
  - In a sketch with the own goal at the bottom, up is +x and left is +y.
- **Robots:** the default is `robot_05`, team B's striker, whose own frame is the world frame. Start more robots with
  `--robots "robot_05 robot_02"` and place them with `others:`.
- **Robot pose forms:** `{r, phi}` is polar from the ball, facing it. `{phi_off, r}` is relative to the spot behind the
  ball on the kick line. `{x, y, th}` is absolute.
- **Checks:**
  - `orbit`: which way the robot circles the ball.
  - `decisions`: which decisions must and must not appear, and which end the run. Use the names the brain reports;
    for example, the vision kick is `auto_visual_kick`, and the walking kicks are `kick` and `cross`.
  - `watch`: record only.
- **Discriminating cases:** before and after must behave differently in each case, or it proves nothing. Read the
  PR's diff, work out what the old code does from that start, and move the start until the two differ.
- **Ambiguity:** say what you chose. Ask the user when the choice changes what the test shows.

Check the placement and the camera on the after brain before the full run:

```bash
docker/sim.sh up --robots robot_05 --brain-ws-b $WS/<brain>_pr<N> --no-layout
docker/sim.sh exec "cd /ws/zl_robocup_sim && python3 tools/strategy/scenario.py results/scenarios/pr<N>_<topic>.yaml <name> --brain-ws $WS/<brain>_pr<N>"
```

### 4. Run before/after and compile the video

```bash
python3 tools/strategy/before_after.py --scenarios results/scenarios/pr<N>_<topic>.yaml \
  --before $WS/<brain>_main --after $WS/<brain>_pr<N> \
  --before-label main --after-label "PR #<N> (<topic>)" --repeat 2 --out results/before_after/pr<N>
```

For each side the tool:
- brings the sim down, then up with that workspace;
- checks that every `brain_node` runs from that workspace;
- records each run with the sim's own viewer recorder (`/sim/record`; screen capture records black on Wayland).

It then writes `results/before_after/pr<N>/side_by_side.mp4` and `summary.md`. It leaves the sim up on the after
brain; `docker/sim.sh down` stops it.

### 5. Check and report

- **Check the video:** look at 2 or 3 frames (`ffmpeg -ss <t> -i side_by_side.mp4 -frames:v 1 f.png`). Both robots and
  the ball should be in view, the own goal at the bottom, and the labels readable.
- **Report:** send the user the video and `summary.md`, with the number of passing runs on each side. Say plainly
  wherever the after brain doesn't do what the PR claims.
- **PR comments:** post `summary.md` as a comment on the brain PR only when the user asks. `gh` can't attach videos.
- **Variation between runs:** runs vary because the brain's tick timing varies, so judge from all the runs.
  INCONCLUSIVE means the robot handed over to its kick before the behaviour under test happened.

### Gotchas

- **Brain debug logs:** per-tick lines reach `/soccer/telemetry/events` at no more than 5 Hz per path, and the first
  line of each tick usually takes the slot. Judge behaviour by the ground-truth path that the tools measure.
- **Which brain is running:** `docker/sim.sh exec 'readlink /proc/$(pgrep -f lib/brain/brain_node | head -1)/exe'`.
- **Field size:** the sim gives the brains `adult_size` itself, so don't edit the brain's local config for it.
- **Game controller:** brains with the newer GameController messages need their own receiver. `up` runs the brain
  workspace's `game_controller_node` itself.
