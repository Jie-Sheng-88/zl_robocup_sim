#!/usr/bin/env python3
"""Record the YOLO detection image into a rerun .rrd, the way the robot's recorder does.

Subscribes /<robot>/soccer/debug/detection_img (CompressedImage, jpeg; start the sim with
``robocup_sim up --yolo``) and logs the JPEG bytes unchanged as ``rerun::EncodedImage`` at the
entity ``image/img``, at ``--hz`` (default 5), on a receipt-time timeline, plus a static ``metadata``
text document (robot, model, config).  Open the result next to an on-robot recording with the same
rerun version (0.20.3)::

    rerun robot_part_0001.rrd results/robot_01_camera_<timestamp>.rrd

    python3 tools/rerun_camera.py --robot robot_01 --seconds 60               # -> results/<robot>_camera_<ts>.rrd
    python3 tools/rerun_camera.py --robot robot_01 --connect 127.0.0.1:9876   # to a running viewer
    python3 tools/rerun_camera.py --blueprint camera.rbl --blueprint-only     # only write the blueprint
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from yolo_common import RateGate  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
APP_ID = "zl_robocup_sim_camera"
ENTITY = "image/img"
TIMELINE = "receipt_time"


def join_active_run() -> None:
    """Re-exec on the active run's DDS setup (internal domain 10) unless the ROS environment is already set."""
    if os.environ.get("CYCLONEDDS_URI") or os.environ.get("ZL_RERUN_CAMERA_ENV"):
        return
    try:
        run_id = json.loads((ROOT / "runtime/active.json").read_text())["run_id"]
    except (OSError, ValueError, KeyError):
        return  # no active run: use the environment as it is
    run = ROOT / "runtime" / run_id
    os.environ.update({
        "ZL_RERUN_CAMERA_ENV": "1", "ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID", "10"),
        "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp", "CYCLONEDDS_URI": f"file://{run}/dds/dds.xml",
        "ROS_HOME": str(run / "ros_home"), "ROS_LOG_DIR": str(run / "ros_log")})
    os.environ.pop("ROS_LOCALHOST_ONLY", None)
    os.execv(sys.executable, [sys.executable] + sys.argv)


def import_rerun():
    try:
        import rerun as rr
    except ImportError:
        sys.exit("rerun_camera.py needs the rerun SDK: pip install rerun-sdk==0.20.3 "
                 "(it is in docker/Dockerfile; rebuild with docker/sim.sh image)")
    return rr


def write_blueprint(rr, path: str) -> None:
    import rerun.blueprint as rrb
    bp = rrb.Blueprint(rrb.Spatial2DView(origin="/image", name="Camera + detections"),
                       collapse_panels=True)
    bp.save(APP_ID, path)
    print(f"[rerun_camera] blueprint -> {path}", flush=True)


def metadata_text(args) -> str:
    cfg_path = Path(args.config)
    try:
        cfg_text = cfg_path.read_text()
    except OSError:
        cfg_text = "(unreadable)"
    return (f"robot: {args.robot}\nmodel: {args.model or '(model_path of the config)'}\n"
            f"config: {cfg_path}\nrecorded: {datetime.now().isoformat(timespec='seconds')}\n"
            f"source: /{args.robot}/soccer/debug/detection_img\nhz: {args.hz}\n\n{cfg_text}")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--robot", default="robot_01")
    ap.add_argument("--hz", type=float, default=5.0, help="log rate (the robot's image_hz; default 5)")
    ap.add_argument("--seconds", type=float, default=0.0, help="stop after N seconds (0 = until Ctrl-C)")
    ap.add_argument("--save", default=None, metavar="FILE.rrd",
                    help="output (default results/<robot>_camera_<timestamp>.rrd)")
    ap.add_argument("--connect", default=None, metavar="HOST:PORT", help="stream to a running rerun viewer instead")
    ap.add_argument("--blueprint", default=None, metavar="FILE.rbl",
                    help="also write a blueprint: Spatial2DView origin /image, 'Camera + detections'")
    ap.add_argument("--blueprint-only", action="store_true", help="with --blueprint: write it and exit, record nothing")
    ap.add_argument("--config", default=str(ROOT / "configs/perception/yolo.yaml"),
                    help="the YOLO config the sim runs with (stored in the metadata; pass your --yolo-config)")
    ap.add_argument("--model", default="", help="model path/name for the metadata")
    args = ap.parse_args()
    if args.hz <= 0:
        ap.error("--hz must be > 0")

    rr = import_rerun()
    if not args.blueprint_only:
        join_active_run()
    if args.blueprint:
        write_blueprint(rr, args.blueprint)
        if args.blueprint_only:
            return 0

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage

    rr.init(APP_ID, spawn=False)
    out = None
    if args.connect:
        rr.connect(args.connect)
        print(f"[rerun_camera] streaming to {args.connect}", flush=True)
    else:
        out = Path(args.save) if args.save else (
            ROOT / "results" / f"{args.robot}_camera_{datetime.now():%Y%m%d_%H%M%S}.rrd")
        out.parent.mkdir(parents=True, exist_ok=True)
        rr.save(str(out))
    rr.log("metadata", rr.TextDocument(metadata_text(args)), static=True)

    rclpy.init()
    node = Node(f"{args.robot}_rerun_camera")
    state = {"n": 0, "seen": 0}
    gate = RateGate(1.0 / args.hz)

    def on_image(msg):
        state["seen"] += 1
        now = time.time()
        if not gate.due(now):
            return
        gate.fire(now)
        rr.set_time_seconds(TIMELINE, now)
        rr.log(ENTITY, rr.EncodedImage(contents=bytes(msg.data), media_type="image/jpeg"))
        state["n"] += 1

    node.create_subscription(CompressedImage, f"/{args.robot}/soccer/debug/detection_img", on_image,
                             QoSProfile(depth=2, history=HistoryPolicy.KEEP_LAST,
                                        reliability=ReliabilityPolicy.RELIABLE))
    print(f"[rerun_camera] {args.robot}: logging {ENTITY} at {args.hz:g} Hz"
          f"{' for %gs' % args.seconds if args.seconds > 0 else ' until Ctrl-C'}", flush=True)
    t0 = time.time()
    try:
        while rclpy.ok() and (args.seconds <= 0 or time.time() - t0 < args.seconds):
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        try:
            rr.disconnect()
        except Exception:
            pass
    print(f"[rerun_camera] logged {state['n']} frames ({state['seen']} received)"
          f"{' -> ' + str(out) if out else ''}", flush=True)
    if state["seen"] == 0:
        print("[rerun_camera] no detection image arrived: start the sim with --yolo", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
