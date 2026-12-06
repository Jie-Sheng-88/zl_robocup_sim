#!/usr/bin/env python3
"""Standalone referee-machine UI: web panel + HL v12 UDP sending (standard library only, no ROS dependency).

The protocol/state machine comes from referee_core.py in the same directory (ctypes replica of HL v12, pure standard library):
  - sends 688-byte packets at 5 Hz to the UDP port that game_controller_node listens on;
  - this process also serves the HTTP panel (web/index.html + /api/*), for refereeing manually at any time
    during MuJoCo simulation integration. sim_console and the real zl stack cannot coexist in domain 10; this tool
    uses no ROS resources and can run alongside the full stack.

Real-robot online monitoring (on by default, disable with --no-robot-watch):
  - an embedded robot_watch.RobotWatch thread listens for brain keep-alive packets on UDP 3939 (RGrt 8B, 1 Hz);
  - when each real robot's brain has game_control_ip pointing at this machine, the panel's "robot online status" card
    shows each robot's team/player, heartbeat latency and cumulative packet count (offline after 3s without a heartbeat);
  - 3939 can be bound only once: disable this embedded monitor when running referee_ui/app/robot_watch.py standalone.

Real-robot position monitoring (on by default, disable with --no-pose-watch):
  - an embedded pose_watch.PoseWatch thread listens for pose packets on UDP 3940 (each NX runs
    pose_reporter.py reporting /soccer/robot_pose, 10 Hz by default);
  - the panel's "field position" card draws robots/ball by receive time, distinguishing network dropouts from localization dropouts;
  - 3940 can be bound only once: disable this embedded monitor when running referee_ui/app/pose_watch.py standalone.

Typical usage:
    # 1) start game_controller_node separately (domain 100, same domain as Brain)
    ros2 launch game_controller launch.py
    # 2) start this UI (default http://0.0.0.0:8090 -> UDP 127.0.0.1:3838)
    referee_ui/scripts/start_referee_ui.sh

HTTP interface:
    GET  /               panel page
    GET  /api/snapshot   full referee-machine state (JSON; includes the robots online table)
    GET  /api/poses      real-robot position table (JSON; PoseWatch snapshot, polled separately at high frequency)
    POST /api/command    control command (JSON):
        {"cmd":"patch","patch":{...}}                  passed through to RefereeSim.update
        {"cmd":"goal","side":"our"|"opp"}              goal scoring (score + swap kick-off + restart ceremony)
        {"cmd":"freekick","secondary":4..9,"team":"our"|"opp",
         "wait_kicker":bool}                          out-of-bounds call (automatic sub-state timing;
            with wait_kicker=true GET_READY waits, entering SET after the kicking side's in-position signal)
        {"cmd":"kicker_ready"}                      kicking side in position (releases the waiting GET_READY)
        {"cmd":"cancel_freekick"}                     interrupt the free-kick timing
        {"cmd":"goal_ready"}                         goal-restart in-position release (ends the waiting READY)
        {"cmd":"goal_restart","wait_ready":bool}    manually trigger the restart ceremony
            (wait_ready defaults to the panel switch wait_goal_ready)
        {"cmd":"reset_scores"}                        reset the score to zero
"""
from __future__ import annotations

import argparse
import json
import os
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

# This file only depends on the inside of the referee_ui directory: same-directory modules under app/ + the ../web static page.
# The whole directory (referee_ui/) can be copied/packaged on its own and run anywhere, without other directories of this repo.
APP_DIR = os.path.dirname(os.path.abspath(__file__))
UI_ROOT = os.path.dirname(APP_DIR)
if APP_DIR not in sys.path:
    sys.path.insert(0, APP_DIR)          # compatible with `python3 -m` / launching the script from elsewhere

from referee_core import (  # noqa: E402  same-directory module: HL v12 protocol + referee state machine
    GOAL_READY_MIN_HOLD,
    GOAL_READY_TIMEOUT,
    SECONDARY_NAMES,
    STATE2_DIRECT_FREEKICK,
    RefereeSim,
)
from pose_watch import PoseWatch  # noqa: E402  same-directory module: 3940 pose listener
from robot_watch import RobotWatch  # noqa: E402  same-directory module: 3939 keep-alive listener


def apply_command(ref: RefereeSim, payload: dict) -> dict:
    """Execute a panel command and return a result description; invalid input raises ValueError."""
    cmd = str(payload.get("cmd", ""))

    if cmd == "patch":
        patch = payload.get("patch")
        if not isinstance(patch, dict):
            raise ValueError("patch 必须是对象")
        ref.update(patch)
        return {"ok": True, "cmd": cmd, "applied": sorted(patch.keys())}

    if cmd == "goal":
        side = payload.get("side")
        if side == "our":
            ref.apply_goal(1, 0)
        elif side == "opp":
            ref.apply_goal(0, 1)
        else:
            raise ValueError("side 必须是 our/opp")
        return {"ok": True, "cmd": cmd, "side": side}

    if cmd == "freekick":
        try:
            secondary = int(payload.get("secondary", -1))
        except (TypeError, ValueError):
            secondary = -1
        if secondary not in SECONDARY_NAMES or secondary < STATE2_DIRECT_FREEKICK:
            raise ValueError("secondary 必须是 4..9 的出界判罚类型")
        team_key = payload.get("team")
        if team_key == "our":
            team = ref.team_id
        elif team_key == "opp":
            team = ref.opponent_team_id
        else:
            raise ValueError("team 必须是 our/opp")
        ref.begin_freekick(secondary, team,
                           wait_kicker=bool(payload.get("wait_kicker", False)))
        return {"ok": True, "cmd": cmd, "secondary": secondary, "team": team,
                "wait_kicker": bool(payload.get("wait_kicker", False))}

    if cmd == "kicker_ready":
        ref.note_kicker_ready()
        return {"ok": True, "cmd": cmd}

    if cmd == "goal_ready":
        # In-position release for the goal-restart READY (panel button / external judging program)
        ref.note_goal_ready()
        return {"ok": True, "cmd": cmd}

    if cmd == "cancel_freekick":
        ref.cancel_freekick()
        return {"ok": True, "cmd": cmd}

    if cmd == "goal_restart":
        wait = payload.get("wait_ready")
        ref.begin_goal_restart(wait_ready=None if wait is None else bool(wait))
        return {"ok": True, "cmd": cmd}

    if cmd == "reset_scores":
        ref.update({"our_score": 0, "opp_score": 0})
        return {"ok": True, "cmd": cmd}

    raise ValueError(f"未知指令: {cmd!r}")


class RefereeUiHandler(BaseHTTPRequestHandler):
    """Static page + /api/snapshot + /api/command; polling requests are not logged."""

    ref: RefereeSim = None
    watch: "RobotWatch | None" = None
    poses: "PoseWatch | None" = None
    web_dir: str = ""
    server_version = "referee-ui/1.0"
    # The panel double-polls at 500ms (snapshot) + 250ms (poses): the default HTTP/1.0 would make every
    # poll open a new TCP connection (under WSL2 localhost forwarding each handshake has extra overhead), so use
    # HTTP/1.1 persistent connections; every response already carries Content-Length, so reuse is safe.
    protocol_version = "HTTP/1.1"
    timeout = 65            # reclaim idle connections after 65s, so long-lived connection threads don't linger

    def setup(self) -> None:
        """TCP_NODELAY is required with persistent connections.

        send_response / send_header / write are several small writes; on a persistent connection with
        Nagle + delayed ACK, each poll gains ~40ms (measured p50 went from 5ms up to 44ms).
        """
        super().setup()
        try:
            self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass

    # ---- Utilities -----------------------------------------------------------
    def _send_json(self, obj: dict, status: int = 200) -> None:
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            self.close_connection = True

    def _send_file(self, path: str) -> None:
        try:
            with open(path, "rb") as fh:
                data = fh.read()
        except OSError:
            self.send_error(404, "not found")
            return
        ctype = "text/html; charset=utf-8" if path.endswith(".html") else "application/octet-stream"
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError):
            self.close_connection = True

    # ---- Request handling --------------------------------------------------------
    def do_GET(self) -> None:  # noqa: N802 (http.server naming convention)
        path = urlsplit(self.path).path
        if path in ("/", "/index.html"):
            self._send_file(os.path.join(self.web_dir, "index.html"))
        elif path == "/api/snapshot":
            try:
                snap = self.ref.snapshot()
                snap["robots"] = self.watch.snapshot() if self.watch else None
                self._send_json(snap)
            except Exception as exc:  # fallback: a single request must not break the service
                self._send_json({"ok": False, "error": f"internal: {exc}"}, 500)
        elif path == "/api/poses":
            try:
                snap = self.poses.snapshot() if self.poses else None
                self._send_json(snap if snap is not None
                                else {"enabled": False, "list": []})
            except Exception as exc:  # fallback: a single request must not break the service
                self._send_json({"ok": False, "error": f"internal: {exc}"}, 500)
        elif path == "/favicon.ico":
            self.send_response(204)
            self.end_headers()
        else:
            self.send_error(404, "not found")

    def do_POST(self) -> None:  # noqa: N802
        if urlsplit(self.path).path != "/api/command":
            self.send_error(404, "not found")
            return
        try:
            length = int(self.headers.get("Content-Length", 0) or 0)
            raw = self.rfile.read(length) if length > 0 else b"{}"
            payload = json.loads(raw.decode("utf-8") or "{}")
            if not isinstance(payload, dict):
                raise ValueError("请求体必须是 JSON 对象")
            result = apply_command(self.ref, payload)
        except (ValueError, TypeError) as exc:
            self._send_json({"ok": False, "error": str(exc)}, 400)
            return
        except Exception as exc:  # JSON parse failure etc.
            self._send_json({"ok": False, "error": f"bad request: {exc}"}, 400)
            return
        print(f"[cmd] {json.dumps(payload, ensure_ascii=False)} "
              f"-> {json.dumps(result, ensure_ascii=False)}", flush=True)
        self._send_json(result)

    def log_message(self, fmt: str, *args) -> None:  # no log spam for polling/static resources
        msg = fmt % args
        if ("/api/snapshot" in msg or "/api/poses" in msg
                or "GET / " in msg or "/favicon.ico" in msg):
            return
        sys.stderr.write(f"[http] {msg}\n")


class RefereeHttpServer(ThreadingHTTPServer):
    """Panel HTTP server: persistent connections + a larger accept queue.

    ThreadingHTTPServer defaults to request_queue_size=5 (accept backlog). Multiple tabs, or
    a browser's 6 concurrent connections per origin, overflow it, showing up as second-long stalls caused by
    SYN retransmission (a 1.0s long tail was reproduced under load testing); it is raised to 128 here.
    """

    daemon_threads = True
    allow_reuse_address = True
    request_queue_size = 128


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description="独立裁判机 UI（网页面板 + HL v12 UDP 发送，无 ROS 依赖）")
    ap.add_argument("--bind", default="0.0.0.0", help="HTTP 监听地址（默认 0.0.0.0，便于 LAN 访问）")
    ap.add_argument("--http-port", type=int, default=8090, help="HTTP 端口（默认 8090）")
    ap.add_argument("--target", default="127.0.0.1", help="裁判机 UDP 目标 IP（默认 127.0.0.1）")
    ap.add_argument("--port", type=int, default=3838, help="裁判机 UDP 目标端口（默认 3838）")
    ap.add_argument("--team-id", type=int, default=29, help="我方队号（需与 brain config 一致）")
    ap.add_argument("--opponent-team-id", type=int, default=30, help="对手队号")
    ap.add_argument("--player-id", type=int, default=1, help="我方球员号（兼容旧 penalize_our 布尔）")
    ap.add_argument("--players-per-team", type=int, default=3,
                    help="每队上场人数（3v3=3；未用槽位自动填 SUBSTITUTE 保证 brain liveCount 正确）")
    ap.add_argument("--quiet", action="store_true", help="不打印周期状态行")
    ap.add_argument("--watch-port", type=int, default=3939,
                    help="实机保活监听端口（默认 3939，brain game_control_ip 指向本机）")
    ap.add_argument("--watch-timeout", type=float, default=3.0,
                    help="实机离线判定秒数（默认 3.0，约 3 个心跳周期）")
    ap.add_argument("--no-robot-watch", action="store_true",
                    help="关闭内嵌实机在线监视（释放 3939，供独立 robot_watch.py 使用）")
    ap.add_argument("--pose-port", type=int, default=3940,
                    help="实机位姿监听端口（默认 3940，各 NX pose_reporter 上报）")
    ap.add_argument("--pose-stale", type=float, default=0.6,
                    help="位姿陈旧判定秒数（默认 0.6，面板变半透明）")
    ap.add_argument("--pose-timeout", type=float, default=3.0,
                    help="位姿离线判定秒数（默认 3.0，面板灰显）")
    ap.add_argument("--no-pose-watch", action="store_true",
                    help="关闭内嵌位姿监视（释放 3940，供独立 pose_watch.py 使用）")
    ap.add_argument("--no-goal-ready-wait", action="store_true",
                    help="关闭进球重开就位闸门（回到固定 READY 10s 盲推进）")
    ap.add_argument("--goal-ready-min-hold", type=float, default=GOAL_READY_MIN_HOLD,
                    help=f"进球重开最短保持秒数（默认 {GOAL_READY_MIN_HOLD:g}，"
                         "防进球瞬间原地未动就被判就位）")
    ap.add_argument("--goal-ready-timeout", type=float, default=GOAL_READY_TIMEOUT,
                    help=f"进球重开就位兜底放行秒数（默认 {GOAL_READY_TIMEOUT:g}；"
                         "0 = 不兜底，不推荐）")
    args = ap.parse_args(argv)

    web_dir = os.path.join(UI_ROOT, "web")
    if not os.path.isfile(os.path.join(web_dir, "index.html")):
        print(f"[错误] 页面文件缺失: {web_dir}/index.html", file=sys.stderr)
        return 1

    ref = RefereeSim(target=args.target, port=args.port, team_id=args.team_id,
                     opponent_team_id=args.opponent_team_id, player_id=args.player_id,
                     players_per_team=args.players_per_team)
    # In-position gate: on by default for the panel (after a goal, READY waits for the operator to release)
    ref.update({"wait_goal_ready": not args.no_goal_ready_wait,
                "goal_ready_min_hold": args.goal_ready_min_hold,
                "goal_ready_timeout": (args.goal_ready_timeout
                                       if args.goal_ready_timeout > 0 else None)})
    ref.start()

    watch = None
    if not args.no_robot_watch:
        watch = RobotWatch(port=args.watch_port, timeout=args.watch_timeout)
        try:
            watch.start()
        except OSError as exc:
            print(f"[警告] 3939 实机监视未启用（{exc}）；面板将不显示机器人在线状态"
                  f"（如为有意让位独立监视，请加 --no-robot-watch 静默关闭）", flush=True)
            watch = None

    RefereeUiHandler.ref = ref

    poses = None
    if not args.no_pose_watch:
        poses = PoseWatch(port=args.pose_port, stale=args.pose_stale,
                          timeout=args.pose_timeout, our_team=args.team_id)
        try:
            poses.start()
        except OSError as exc:
            print(f"[警告] {args.pose_port} 位置监视未启用（{exc}）；"
                  f"面板将不显示场地位置"
                  f"（如为有意让位独立监视，请加 --no-pose-watch 静默关闭）", flush=True)
            poses = None

    RefereeUiHandler.watch = watch
    RefereeUiHandler.poses = poses
    RefereeUiHandler.web_dir = web_dir
    httpd = RefereeHttpServer((args.bind, args.http_port), RefereeUiHandler)

    shown = "localhost" if args.bind in ("0.0.0.0", "::") else args.bind
    print("=" * 64, flush=True)
    print("裁判机独立面板（无 ROS 依赖）", flush=True)
    print(f"  面板:     http://{shown}:{args.http_port}", flush=True)
    print(f"  UDP:      5 Hz 688B HL v12 -> {args.target}:{args.port}", flush=True)
    print(f"  球队:     team_id={args.team_id} opp={args.opponent_team_id} "
          f"players_per_team={args.players_per_team}", flush=True)
    print("  实机:     " + (f"UDP {args.watch_port} 保活监听中（离线阈值 {args.watch_timeout}s）"
          if watch else "在线监视关闭（--no-robot-watch 或 3939 被占）"), flush=True)
    print("  位置:     " + (f"UDP {args.pose_port} 位姿监听中（陈旧 {args.pose_stale}s / "
          f"离线 {args.pose_timeout}s）"
          if poses else "位置监视关闭（--no-pose-watch 或 3940 被占）"), flush=True)
    print("  就位闸门: " + (f"进球重开 READY 挂起等放行（最短 "
          f"{args.goal_ready_min_hold:g}s / 兜底 {args.goal_ready_timeout:g}s，"
          f"面板可关）"
          if not args.no_goal_ready_wait else "关闭（固定 READY 10s 盲推进）"), flush=True)
    print("  配合:     ros2 launch game_controller launch.py（域 100）", flush=True)
    print("  说明:     发送开关/自动时间线/手动执法均在面板操作；Ctrl+C 退出", flush=True)
    print("=" * 64, flush=True)

    if not args.quiet:
        def status_loop() -> None:
            while True:
                time.sleep(10)
                snap = ref.snapshot()
                robots = ""
                if watch is not None:
                    ws = watch.snapshot()
                    robots = f" 实机 {ws['online']}/{ws['total']}"
                if poses is not None:
                    ps = poses.snapshot()
                    robots += f" 位置 {ps['fresh']}/{ps['total']}"
                print(f"[状态] {snap['state_name']:>8} 剩余 {snap['secs_remaining']:>3}s "
                      f"二级 {snap['secondary_name']:<16} 比分 {snap['our_score']}:{snap['opp_score']} "
                      f"发送 {snap['sent_count']} "
                      f"启用={'on' if snap['enabled'] else 'off'} "
                      f"auto={'on' if snap['auto'] else 'off'}{robots}", flush=True)

        threading.Thread(target=status_loop, name="status", daemon=True).start()

    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()
        ref.stop()
        if watch is not None:
            watch.stop()
        if poses is not None:
            poses.stop()
        print("\n已停止", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
