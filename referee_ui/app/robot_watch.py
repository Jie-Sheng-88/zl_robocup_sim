#!/usr/bin/env python3
"""Real-robot online monitor: listens for UDP 3939 keep-alive heartbeats (brain -> referee machine, 1 Hz).

Protocol (robocup_demo/src/brain/include/RoboCupGameControlData.h
     + brain-side unicastToGameController()):

    struct HlRoboCupGameControlReturnData {   // fixed 8 bytes
        char    header[4];    // "RGrt"
        uint8_t version;      // 2
        uint8_t team;         // team number (29=A / 30=B)
        uint8_t player;       // player number, starting at 1
        uint8_t message;      // 0=MAN_PENALISE 1=MAN_UNPENALISE 2=ALIVE
    };

Each brain sends one per second to `game_control_ip:3939`; point each robot's
`game_control_ip` at the referee machine's own IP, and the referee machine can use this table to tell whether each real robot is
"online / offline" (offline threshold defaults to 3 s ≈ 3 heartbeat periods).

Two ways to use it:
  1) Standalone terminal tool (this file's __main__):
       python3 robot_watch.py [--bind 0.0.0.0] [--port 3939] [--timeout 3]
     prints the online table periodically; for scripted checks use --wait 2 (wait for the first heartbeat, 0 = success / 1 = timeout).
     Start/stop wrapper: referee_ui/scripts/start_robot_watch.sh run|fg|stop|status
  2) Reused by gc_ui.py (same-directory import): RobotWatch thread + snapshot(),
     the online table is delivered to the web panel via the robots field of /api/snapshot.

Mutual exclusion note: UDP 3939 can be bound only once -- only one of gc_ui.py's embedded monitor (on by default) and
a standalone monitor process can be alive; use the embedded one with the panel, and this tool without the panel.
"""
from __future__ import annotations

import argparse
import socket
import sys
import threading
import time

HEADER = b"RGrt"
STRUCT_SIZE = 8                      # char[4] + 4 × uint8, no alignment padding
MSG_NAMES = {0: "MAN_PENALISE", 1: "MAN_UNPENALISE", 2: "ALIVE"}
DEFAULT_PORT = 3939
DEFAULT_TIMEOUT = 3.0                # seconds; > 3 heartbeat periods means offline


class RobotWatch(threading.Thread):
    """UDP 3939 keep-alive listener thread; maintains the online table per (team, player).

    The thread itself prints nothing (so gc_ui.py can reuse it silently);
    terminal display is handled by the CLI wrapper in __main__.
    """

    def __init__(self, bind: str = "0.0.0.0", port: int = DEFAULT_PORT,
                 timeout: float = DEFAULT_TIMEOUT) -> None:
        super().__init__(name="robot-watch", daemon=True)
        self.bind = bind
        self.port = port
        self.timeout = float(timeout)
        self._lock = threading.Lock()
        self._robots: dict = {}      # (team, player) -> {last_seen, count, ...}
        self._recv_total = 0
        self._bad_total = 0
        self._stop_flag = threading.Event()
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # No SO_REUSEADDR: when the port is taken (e.g. another monitor instance) EADDRINUSE is reported immediately,
        # so configuration errors like "two instances listening at once" are exposed explicitly.

    # ---- Lifecycle --------------------------------------------------------
    def start(self) -> None:  # noqa: A003 (keeps the threading.Thread interface)
        """Bind the port and start the thread; raises OSError if the port is in use (thread not started)."""
        self._sock.bind((self.bind, self.port))
        self._sock.settimeout(0.5)
        super().start()

    def stop(self) -> None:
        self._stop_flag.set()
        try:
            self._sock.close()
        except OSError:
            pass
        if self.is_alive():
            self.join(timeout=2.0)

    # ---- Thread body --------------------------------------------------------
    def run(self) -> None:
        while not self._stop_flag.is_set():
            try:
                data, addr = self._sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break                # stop() closed the socket
            if len(data) < STRUCT_SIZE or data[:4] != HEADER:
                with self._lock:
                    self._bad_total += 1
                continue
            version, team, player, message = data[4], data[5], data[6], data[7]
            now = time.time()
            with self._lock:
                self._recv_total += 1
                entry = self._robots.get((team, player))
                if entry is None:
                    entry = {"team": team, "player": player, "first_seen": now}
                    self._robots[(team, player)] = entry
                entry["last_seen"] = now
                entry["count"] = entry.get("count", 0) + 1
                entry["message"] = message
                entry["version"] = version
                entry["addr"] = addr[0]

    # ---- Snapshot ------------------------------------------------------------
    def snapshot(self, now: float | None = None) -> dict:
        """Return the online table (JSON serializable); online = time since the last heartbeat ≤ timeout."""
        now = time.time() if now is None else now
        with self._lock:
            bad = self._bad_total
            total_recv = self._recv_total
            rows = []
            for entry in self._robots.values():
                age = now - entry["last_seen"]
                rows.append({
                    "team": entry["team"],
                    "player": entry["player"],
                    "online": age <= self.timeout,
                    "age_sec": round(age, 2),
                    "count": entry["count"],
                    "message": entry.get("message", -1),
                    "message_name": MSG_NAMES.get(entry.get("message", -1),
                                                  f"?({entry.get('message', -1)})"),
                    "version": entry.get("version", -1),
                    "addr": entry.get("addr", ""),
                })
        rows.sort(key=lambda r: (r["team"], r["player"]))
        return {
            "timeout_sec": self.timeout,
            "listening": f"{self.bind}:{self.port}",
            "total": len(rows),
            "online": sum(1 for r in rows if r["online"]),
            "received_total": total_recv,
            "bad_total": bad,
            "list": rows,
        }


# ---- Terminal display ------------------------------------------------------------
def _print_table(snap: dict) -> None:
    stamp = time.strftime("%H:%M:%S")
    head = (f"[{stamp}] 在线 {snap['online']}/{snap['total']} "
            f"(累计 {snap['received_total']} 包，坏包 {snap['bad_total']})")
    if not snap["list"]:
        print(head + "  —— 暂无 RGrt 心跳（检查各 brain 的 game_control_ip）",
              flush=True)
        return
    print(head, flush=True)
    for r in snap["list"]:
        mark = "●" if r["online"] else "○"
        print(f"  {mark} team={r['team']:>3} player={r['player']:<2} "
              f"{r['message_name']:<14} {r['age_sec']:>6.1f}s前 "
              f"{r['count']:>5}包  {r['addr']}", flush=True)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description="实机在线监视（brain 3939 保活包，1 Hz，无 ROS 依赖）")
    ap.add_argument("--bind", default="0.0.0.0", help="监听地址（默认 0.0.0.0）")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT, help="监听端口（默认 3939）")
    ap.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT,
                    help="离线判定秒数（默认 3.0 ≈ 3 个心跳周期）")
    ap.add_argument("--interval", type=float, default=1.0, help="刷新间隔秒数（默认 1.0）")
    ap.add_argument("--quiet", action="store_true", help="仅打印上下线事件，不周期刷表")
    ap.add_argument("--wait", type=float, default=0.0, metavar="SECS",
                    help="等待首个心跳至多 SECS 秒，打印一次后退出（0=成功 1=超时）")
    args = ap.parse_args(argv)

    watch = RobotWatch(bind=args.bind, port=args.port, timeout=args.timeout)
    try:
        watch.start()
    except OSError as exc:
        print(f"[错误] 绑定 UDP {args.bind}:{args.port} 失败: {exc}", file=sys.stderr)
        print("       （3939 可能已被 gc_ui.py 内嵌监视或另一实例占用）", file=sys.stderr)
        return 1

    print("=" * 64, flush=True)
    print("实机在线监视（brain 3939 保活包，1 Hz）", flush=True)
    print(f"  监听:     UDP {args.bind}:{args.port}（离线阈值 {args.timeout}s）", flush=True)
    print("  前提:     每台 brain 的 game_control_ip 指向本机（裁判机）IP", flush=True)
    print("  互斥:     gc_ui.py 默认内嵌同一监听；两者只可运行一个", flush=True)
    print("=" * 64, flush=True)

    # --wait: scripted check mode (does not enter periodic refresh).
    if args.wait > 0:
        deadline = time.time() + args.wait
        seen = False
        while time.time() < deadline:
            snap = watch.snapshot()
            if snap["online"] > 0:
                _print_table(snap)
                seen = True
                break
            time.sleep(0.2)
        if not seen:
            print(f"[超时] {args.wait}s 内未收到任何 RGrt 保活包", file=sys.stderr)
        watch.stop()
        return 0 if seen else 1

    # Periodic refresh mode: always print online/offline events; with --quiet skip printing the full table.
    prev_online: set = set()
    try:
        while True:
            time.sleep(args.interval)
            snap = watch.snapshot()
            cur_online = {(r["team"], r["player"]) for r in snap["list"] if r["online"]}
            for team, player in sorted(cur_online - prev_online):
                print(f"[上线] team={team} player={player}", flush=True)
            for team, player in sorted(prev_online - cur_online):
                print(f"[离线] team={team} player={player}", flush=True)
            prev_online = cur_online
            if not args.quiet:
                _print_table(snap)
    except KeyboardInterrupt:
        pass
    finally:
        watch.stop()
        print("\n已停止", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
