#!/usr/bin/env bash
# Build and run zl_robocup_sim in a ROS 2 Humble container, on any Linux host (no ROS needed on the host).
#
#   docker/sim.sh up [OPTIONS]        everything in one go: image (if missing), container (if not running), build (if
#                                     never built), ./robocup_sim up, standup, the window layout on the host, and the
#                                     kickoff (robots onto their spots, PLAYING):
#                                       --players N      N robots a side, robot_01.. and robot_04.. (default 3: 3v3;
#                                                        1 = the strikers robot_02 and robot_05)
#                                       --robots "..."   exactly these robots instead
#                                       --no-standup     leave the robots lying down (and don't kick off)
#                                       --no-play        don't kick off: the match waits in INITIAL for the panel
#                                       --no-quick       kick off the slow way: READY -> SET -> PLAYING, robots walk
#                                                        to their spots (default: placed straight on them)
#                                       --no-layout      don't arrange the viewer and the referee panels
#                                     any other option goes to `robocup_sim up` (--headless, --ball-source yolo, ...)
#   docker/sim.sh down [--stop]       ./robocup_sim down and close the panel windows; --stop also removes the container
#   docker/sim.sh image               build the image
#   docker/sim.sh start               start the long-lived container (host network)
#   docker/sim.sh build [ARGS]        write inventory.local.yaml, then ./build.sh ARGS (colcon args) in the container
#   docker/sim.sh build-brain DIR     incremental build of one brain workspace under $ZL_WORKSPACES
#   docker/sim.sh sim ARGS            run ./robocup_sim ARGS in the container (up / down / status / doctor / standup)
#   docker/sim.sh exec CMD            run a bash command in the container (ROS sourced, cwd /ws)
#   docker/sim.sh shell               interactive shell
#   docker/sim.sh stop                close the panel windows and remove the container (built workspaces stay in their repos)
#
# Paths and settings (override with env vars):
#   ZL_WORKSPACES  mounted at the same path inside; brain workspaces must live under it   default: this repo's parent dir
#   ZL_RUNTIME     extracted zl_robot release (mounted read-only at /opt/zl_robot)
#                  default: ~/.cache/zl_robot/1.2.26/x/zl_robot-1.2.26-linux-amd64
#   ZL_BRAIN_WS    default brain workspace, written to inventory.local.yaml   default: $ZL_WORKSPACES/zl_robocup_brain_demo
#   ZL_IMAGE / ZL_CONTAINER / ZL_MEMORY   image tag, container name, memory cap
#                  default: zl-robocup-sim:humble / zl-robocup-sim / 20g
# This repo is mounted at /ws/zl_robocup_sim. The host display is forwarded when $DISPLAY is set (ZL_GUI=0 to skip):
# `sim up` without --headless opens the MuJoCo window. With an NVIDIA GPU it renders on it (the host driver libraries
# matching the loaded kernel module are mounted, no container toolkit needed; ZL_GPU=0 forces software GL), capped at
# ZL_UI_FPS (default 60) frames per second. If the installed driver packages are newer than the loaded kernel module
# (driver upgraded, no reboot yet), point ZL_NVIDIA_LIBDIR at a folder holding the user-space libraries of the loaded
# version (same file names, e.g. libnvidia-glcore.so.<version>; default ~/.cache/zl-robocup-sim/nvidia/<version>);
# it is searched before the system library folder.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/.." && pwd)"
WORKSPACES="${ZL_WORKSPACES:-$(dirname "$REPO")}"
ZL_RUNTIME="${ZL_RUNTIME:-$HOME/.cache/zl_robot/1.2.26/x/zl_robot-1.2.26-linux-amd64}"
BRAIN_WS="${ZL_BRAIN_WS:-$WORKSPACES/zl_robocup_brain_demo}"
IMAGE="${ZL_IMAGE:-zl-robocup-sim:humble}"
NAME="${ZL_CONTAINER:-zl-robocup-sim}"
MEM="${ZL_MEMORY:-20g}"

die() { echo "sim.sh: $*" >&2; exit 1; }
running() { [ "$(docker inspect -f '{{.State.Running}}' "$NAME" 2>/dev/null || true)" = "true" ]; }
in_ctr() {  # run a bash command in the container with ROS sourced
  running || die "container $NAME is not running (docker/sim.sh start)"
  local tty=(); [ -t 0 ] && [ -t 1 ] && tty=(-t)
  docker exec -i "${tty[@]}" -w /ws "$NAME" bash -lc "source /opt/ros/humble/setup.bash; $*"
}

write_inventory() {
  # robocup_sim prefers inventory.local.yaml (gitignored) over inventory.yaml.
  cat > "$REPO/inventory.local.yaml" <<EOT
# Written by docker/sim.sh: container paths for the single-host setup.
version: 1
hosts:
  sim-host:
    address: 127.0.0.1
    dds_iface: auto
    roles: [sim, boundary, match, control, brain]
    zl_root: /opt/zl_robot
    brain_ws: $BRAIN_WS
domains:
  internal: 10
  external: 100
dds:
  mode: local
  multicast: false
EOT
}

# Docker args (NUL-separated on stdout) for NVIDIA GL without the container toolkit: device nodes plus the host
# driver's user-space libraries, picked by glvnd. They must match the LOADED kernel module version (the installed
# packages can be newer). Prints nothing, after a warning, when they are not all there: software GL then.
nvidia_args() {
  local ver lib=/usr/lib/x86_64-linux-gnu f src dst e g gid d path alloc="" args=()
  ver="$(sed -n 's/^NVRM version:.*Kernel Module *\([0-9][0-9.]*\).*/\1/p' /proc/driver/nvidia/version 2>/dev/null | head -1)"
  if [ -z "$ver" ]; then echo "sim.sh: warning: cannot read the NVIDIA kernel module version; using software GL" >&2; return 0; fi
  local files=("libGLX_nvidia.so.$ver:libGLX_nvidia.so.0" "libEGL_nvidia.so.$ver:libEGL_nvidia.so.0"
               "libnvidia-allocator.so.$ver:libnvidia-allocator.so.1"
               "libnvidia-glcore.so.$ver" "libnvidia-tls.so.$ver" "libnvidia-eglcore.so.$ver" "libnvidia-glsi.so.$ver"
               "libnvidia-glvkspirv.so.$ver" "libnvidia-gpucomp.so.$ver")
  for e in "${files[@]}"; do
    src="${e%%:*}"; dst="${e#*:}"
    path=""
    for d in ${ZL_NVIDIA_LIBDIR:+"$ZL_NVIDIA_LIBDIR"} "$HOME/.cache/zl-robocup-sim/nvidia/$ver" "$lib"; do
      [ -f "$d/$src" ] && { path="$(readlink -f "$d/$src")"; break; }
    done
    [ -n "$path" ] || { echo "sim.sh: warning: $src not found (NVIDIA $ver loaded; set ZL_NVIDIA_LIBDIR?); using software GL" >&2; return 0; }
    args+=(-v "$path":/usr/lib/nvidia-host/"$dst":ro)
    case "$src" in libnvidia-allocator.*) alloc="$path" ;; esac
  done
  f=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
  [ -f "$f" ] || { echo "sim.sh: warning: $f missing; using software GL" >&2; return 0; }
  args+=(-v "$f":/usr/lib/nvidia-host/10_nvidia.json:ro)
  # /dev/dri + the GBM allocator: under Xwayland, NVIDIA GLX hands frames to the compositor as dma-bufs allocated
  # through GBM on the render node. Without them glxinfo still says NVIDIA but every window stays black.
  for g in render video; do  # the host groups that own /dev/dri/*, by GID (the image has no such groups)
    gid="$(getent group "$g" | cut -d: -f3)"; [ -n "$gid" ] && args+=(--group-add "$gid")
  done
  args+=(--device /dev/dri
         -v "$alloc":"$lib"/gbm/nvidia-drm_gbm.so:ro
         --device /dev/nvidia0 --device /dev/nvidiactl --device /dev/nvidia-modeset
         -e LD_LIBRARY_PATH=/usr/lib/nvidia-host -e __GLX_VENDOR_LIBRARY_NAME=nvidia
         -e __EGL_VENDOR_LIBRARY_FILENAMES=/usr/lib/nvidia-host/10_nvidia.json
         -e ZL_ROBOT_UI_FPS="${ZL_UI_FPS:-60}")  # the viewer otherwise renders uncapped: 100% GPU
  printf '%s\0' "${args[@]}"
}

# WSL2 has no /dev/nvidia*: the GPU is reached through /dev/dxg and the Windows driver's libraries in /usr/lib/wsl,
# and Mesa's d3d12 driver (in the image) renders on it. Without this the viewer falls back to llvmpipe on the CPU.
wsl_gpu_args() {
  [ -d /usr/lib/wsl/lib ] || { echo "sim.sh: warning: /dev/dxg but no /usr/lib/wsl/lib; using software GL" >&2; return 0; }
  local args=(--device /dev/dxg -v /usr/lib/wsl:/usr/lib/wsl:ro
              -e LD_LIBRARY_PATH=/usr/lib/wsl/lib -e GALLIUM_DRIVER=d3d12
              -e MESA_D3D12_DEFAULT_ADAPTER_NAME="${ZL_WSL_ADAPTER:-NVIDIA}"
              -e ZL_ROBOT_UI_FPS="${ZL_UI_FPS:-60}")
  printf '%s\0' "${args[@]}"
}

cmd="${1:-help}"; shift || true
# The referee panel and match manager windows run on the host (tools/viewer_layout.py opens them with their own
# browser profiles), so stopping the container doesn't close them; the MuJoCo viewer closes with the sim.
close_panels() {
  pkill -f "tools/viewer_[l]ayout.py" 2>/dev/null || true
  if pkill -f "[.]cache/robocup_sim/layout" 2>/dev/null; then echo "sim.sh: closed the referee panel windows"; fi
}

case "$cmd" in
  image)
    docker build --build-arg UID="$(id -u)" --build-arg GID="$(id -g)" -t "$IMAGE" "$HERE" ;;
  start)
    for d in "$REPO" "$WORKSPACES" "$ZL_RUNTIME"; do [ -d "$d" ] || die "missing: $d"; done
    [ -f "$ZL_RUNTIME/install/setup.bash" ] || die "$ZL_RUNTIME is not an extracted zl_robot release (ZL_RUNTIME)"
    running && { echo "sim.sh: $NAME already running"; exit 0; }
    docker rm -f "$NAME" >/dev/null 2>&1 || true
    gui=()
    if [ "${ZL_GUI:-1}" = "1" ] && [ -n "${DISPLAY:-}" ]; then
      # the MuJoCo window (only opened when a run is started without --headless). Xwayland needs its cookie.
      gui=(-e "DISPLAY=$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix:ro)
      if [ -n "${XAUTHORITY:-}" ] && [ -f "$XAUTHORITY" ]; then
        gui+=(-e XAUTHORITY=/tmp/.Xauthority -v "$XAUTHORITY":/tmp/.Xauthority:ro)
      fi
    fi
    if [ "${ZL_GPU:-1}" = "1" ] && [ -e /dev/nvidia0 ]; then
      while IFS= read -r -d '' a; do gui+=("$a"); done < <(nvidia_args)
    elif [ "${ZL_GPU:-1}" = "1" ] && [ -e /dev/dxg ]; then
      while IFS= read -r -d '' a; do gui+=("$a"); done < <(wsl_gpu_args)
    fi
    # The RL policy's ONNX Runtime pool: the walk adapters pin intra_op_num_threads=2 (overriding the launch's 1), and
    # the extra thread busy-waits between the 50 Hz inferences: ~0.5 core per robot for a tiny MLP. With six robots on
    # one host, mount a copy of the adapters with ZL_RL_THREADS (default 1); ZL_RL_THREADS=keep leaves them as shipped.
    rl=()
    rl_ad=install/robot_rl_manager/lib/python3.10/site-packages/robot_rl_manager/policy/adapters
    if [ "${ZL_RL_THREADS:-1}" != keep ] && [ -d "$ZL_RUNTIME/$rl_ad" ]; then
      rm -rf "$REPO/runtime/rl_adapters"; mkdir -p "$REPO/runtime"
      cp -r "$ZL_RUNTIME/$rl_ad" "$REPO/runtime/rl_adapters"
      sed -i -E "s/(\"intra_op_num_threads\": *)[0-9]+/\1${ZL_RL_THREADS:-1}/" "$REPO"/runtime/rl_adapters/*.py
      rl=(-v "$REPO/runtime/rl_adapters":/opt/zl_robot/$rl_ad:ro)
    fi
    # --init: PID 1 must reap. Without it stopped processes stay zombies, robocup_sim's process-group liveness
    # check counts them as alive, and the next `up` "reuses" a dead run instead of starting a fresh one.
    docker run -d --init --name "$NAME" --network host --ipc host --memory "$MEM" --shm-size 2g \
      -v "$REPO":/ws/zl_robocup_sim \
      -v "$WORKSPACES":"$WORKSPACES" \
      -v "$ZL_RUNTIME":/opt/zl_robot:ro \
      "${rl[@]}" "${gui[@]}" "$IMAGE" >/dev/null
    # A fresh container has no live runs, but robocup_sim finds runs via runtime/*/state.json and judges them alive by
    # the PIDs recorded there, which the new container's processes reuse ("several runs alive", or `up` reusing a dead
    # run). Retire every earlier run rather than `down`, which would signal whatever now holds those PIDs.
    for s in "$REPO"/runtime/*/state.json; do
      [ -f "$s" ] && mv "$s" "$s.retired"
    done
    rm -f "$REPO/runtime/active.json"
    echo "sim.sh: started $NAME" ;;
  build)
    write_inventory
    in_ctr "cd /ws/zl_robocup_sim && ./build.sh $*" ;;
  build-brain)
    # Build one brain workspace (incremental; vision skipped: in sim the brain runs on ground truth, no camera model).
    d="$(realpath "${1:?usage: sim.sh build-brain DIR}")"; shift
    case "$d/" in "$WORKSPACES"/*) ;; *) die "$d is not under $WORKSPACES, the folder mounted into the container (ZL_WORKSPACES)" ;; esac
    [ -f "$d/build.sh" ] && [ -d "$d/src/brain" ] || die "$d is not a zl_robocup_brain_demo checkout"
    # A workspace first built under another path has CMake caches pinned there and colcon refuses it: start clean.
    if compgen -G "$d/build/*/CMakeCache.txt" >/dev/null \
       && ! grep -qs "CMAKE_HOME_DIRECTORY:INTERNAL=$d/" "$d"/build/*/CMakeCache.txt; then
      echo "sim.sh: $d was built under another path; rebuilding from scratch"
      rm -rf "$d/build" "$d/install" "$d/log"
    fi
    in_ctr "cd '$d' && NO_CUDA_BUILD=1 ./build.sh --packages-skip vision $*" ;;
  sim)
    write_inventory
    in_ctr "cd /ws/zl_robocup_sim && ./robocup_sim $(printf '%q ' "$@")" ;;
  up)
    players=3 robots="" standup=1 layout=1 play=1 quick=1 pass=()
    while [ $# -gt 0 ]; do
      case "$1" in
        --players) players="${2:?--players N}"; shift 2 ;;
        --robots) robots="${2:?--robots LIST}"; shift 2 ;;
        --no-standup) standup=0; shift ;;
        --no-layout) layout=0; shift ;;
        --no-play) play=0; shift ;;
        --no-quick) quick=0; shift ;;
        *) pass+=("$1"); shift ;;
      esac
    done
    case "$players" in 1|2|3) ;; *) die "--players must be 1, 2 or 3" ;; esac
    if [ -z "$robots" ]; then
      if [ "$players" = 1 ]; then robots="robot_02 robot_05"  # 1v1: the two strikers (01/04 are the keepers)
      else for i in $(seq 1 "$players"); do robots+="robot_0$i robot_0$((i + 3)) "; done; fi
    fi
    headless=0; for a in ${pass[@]+"${pass[@]}"}; do [ "$a" = --headless ] && headless=1; done
    docker image inspect "$IMAGE" >/dev/null 2>&1 || "$0" image
    running || "$0" start
    [ -f "$REPO/install/setup.bash" ] || "$0" build
    [ -f "$BRAIN_WS/install/setup.bash" ] || "$0" build-brain "$BRAIN_WS"
    write_inventory
    extra=""; [ ${#pass[@]} -gt 0 ] && extra="$(printf '%q ' "${pass[@]}")"
    # The container has no browser: the layout helper runs on the host instead (it opens the referee panels there).
    in_ctr "cd /ws/zl_robocup_sim && ./robocup_sim up --role all --robots $(printf '%q' "${robots% }") --no-layout $extra"
    if [ "$layout" = 1 ] && [ "$headless" = 0 ] && [ -n "${DISPLAY:-}" ] && command -v python3 >/dev/null; then
      mkdir -p "$REPO/runtime"
      nohup python3 "$REPO/tools/viewer_layout.py" >"$REPO/runtime/layout.log" 2>&1 &
      echo "sim.sh: arranging the windows (log: runtime/layout.log)"
    fi
    if [ "$standup" = 1 ]; then
      in_ctr "cd /ws/zl_robocup_sim && ./robocup_sim standup"
    fi
    if [ "$standup" = 1 ] && [ "$play" = 1 ]; then
      ko="./robocup_sim kickoff"; [ "$quick" = 0 ] && ko+=" --no-quick"
      # the same roster as `up`, if one was passed
      for ((k = 0; k < ${#pass[@]}; k++)); do
        [ "${pass[$k]}" = --roster ] && ko+=" --roster $(printf '%q' "${pass[$((k + 1))]:-}")"
      done
      in_ctr "cd /ws/zl_robocup_sim && $ko"
    fi
    if [ "$standup" = 1 ] && [ "$play" = 1 ]; then
      echo "sim.sh: up and PLAYING (referee panel http://127.0.0.1:8090); stop with: docker/sim.sh down"
    else
      echo "sim.sh: up. Set PLAYING in the referee panel (http://127.0.0.1:8090); stop with: docker/sim.sh down"
    fi ;;
  down)
    if running; then in_ctr "cd /ws/zl_robocup_sim && ./robocup_sim down"; fi
    close_panels
    [ "${1:-}" = --stop ] && "$0" stop
    true ;;
  exec)  in_ctr "$*" ;;
  shell) running || die "container $NAME is not running"; docker exec -it -w /ws "$NAME" bash ;;
  stop)
    close_panels
    docker rm -f "$NAME" >/dev/null 2>&1 && echo "sim.sh: removed $NAME" || true ;;
  help|-h|--help) sed -n '2,/^set -euo pipefail/p' "$0" | sed '$d' ;;
  *) die "unknown command: $cmd (try help)" ;;
esac
