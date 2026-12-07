# Contributing

This repository is the team fork of the upstream simulator.

| Remote | Repository |
|---|---|
| `origin` | `Robotedge-UM/zl_robocup_sim` (the fork) |
| `upstream` | `Zvalley-Robotics/zl_robocup_sim` |

## Workflow

- Branch from `origin/main` and open pull requests to the fork (`origin`), not to upstream.
- Keep pull requests focused; describe what you ran to check the change.
- To pick up upstream changes, open a pull request that merges `upstream/main` into the fork's `main`
  (`git fetch upstream`, merge `upstream/main` on a branch, push the branch to `origin`, open the PR).
- Local configuration files (`*.local.yaml`, such as `roster.local.yaml` and `inventory.local.yaml`) and run outputs
  (`results/`, `runtime/`) stay uncommitted; they are listed in `.gitignore`.

## Strategy testing

Tools for comparing brain strategies (A/B matches, keeper drills) live in `tools/strategy/`; see
[docs/strategy-testing.md](docs/strategy-testing.md).

## Environment

The simulator needs ROS 2 Humble (Ubuntu 22.04). On any other Linux host use the container in `docker/`
(`docker/sim.sh help`); see "Running in Docker" in the [README](README.md).
