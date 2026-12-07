#!/usr/bin/env python3
"""YOLO ball/opponent perception for the robocup_sim head camera.

Started by ``robocup_sim up --ball-source yolo`` for each robot. It replaces the
relay's GT ``perception/ball`` and ``perception/target_point`` (the relay skips
them when ``perception_source:=yolo``) and optionally publishes the detected
opponents on ``/<robot>/perception/obstacles`` in the camera optical frame.

The default weights ship with the repo
(``configs/perception/sim_data_det_0126.onnx``); ``model_path`` in
``configs/perception/yolo.yaml`` or ``--model`` can point at another ONNX
detector.  The vendor sim detector has Ball/Goalpost/Person/Opponent/...
classes, so the same model can serve the ball and the opponent slots.

Ball output contract (same as the relay):
  /<robot>/perception/target_point   Point, base frame
  /<robot>/perception/ball           robot_interfaces/Ball, base frame
Obstacles (optional):
  /<robot>/perception/obstacles      PoseArray, camera optical frame

``--observe`` only looks: it detects but publishes nothing that drives the robot.  The debug image
(``--debug-image`` or ``debug_image.enabled`` in the config) is the robot vision node's annotated
frame, ``/<robot>/soccer/debug/detection_img`` (CompressedImage, jpeg), for comparing boxes with an
on-robot recording; see README "Viewing detections and comparing with the robot".

The camera optical -> base pose comes from /robot/head_to_base/<robot>
(PoseStamped) when something publishes it (zl head_pose node); otherwise it is
computed from /<robot>/driver/joint_states (head_yaw/head_pitch) with the same
Z01 chain as zl head_pose.py, so `--role sim` works without the control stack.
"""
from __future__ import annotations

import argparse
import math
import time
from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort
import rclpy
import yaml
from geometry_msgs.msg import Point, Pose, PoseArray, PoseStamped
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from robot_interfaces.msg import Ball
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from yolo_common import (RateGate, draw_detections, filter_class_floors, letterbox_params,
                         unletterbox_box)

try:  # optional: the sim always publishes joint_states, so this is the normal path
    from robot_interfaces.msg import JointStates
except ImportError:  # pragma: no cover - only outside the ROS runtime
    JointStates = None


class Yolo:
    """Ultralytics YOLOv8 ONNX export: output (1, 4 + n_cls, anchors), boxes cx cy w h."""

    def __init__(self, path: str, threads: int = 4, letterbox: str = "center",
                 channel_order: str = "rgb", class_floors: dict | None = None, names=()):
        so = ort.SessionOptions()
        so.intra_op_num_threads = threads
        so.inter_op_num_threads = 1
        self.sess = ort.InferenceSession(path, so, providers=["CPUExecutionProvider"])
        inp = self.sess.get_inputs()[0]
        self.name, self.size = inp.name, int(inp.shape[2])
        letterbox_params(1, 1, 1, letterbox)  # validates the mode
        self.letterbox = letterbox
        if channel_order not in ("bgr", "rgb"):
            raise ValueError(f"channel_order must be bgr or rgb, got {channel_order!r}")
        self.channel_order = channel_order
        self.class_floors = dict(class_floors or {})
        self.names = list(names)

    def _input(self, bgr: np.ndarray):
        """Letterboxed network input and the (scale, pad_x, pad_y) to map boxes back."""
        h, w = bgr.shape[:2]
        s, ox, oy, nw, nh = letterbox_params(w, h, self.size, self.letterbox)
        if self.letterbox == "center":
            # gray 114 padding, nearest-neighbour resize (the sim's original preprocessing)
            ys = (np.arange(nh) / s).astype(np.int32).clip(0, h - 1)
            xs = (np.arange(nw) / s).astype(np.int32).clip(0, w - 1)
            canvas = np.full((self.size, self.size, 3), 114, np.uint8)
            canvas[oy:oy + nh, ox:ox + nw] = bgr[ys][:, xs]
        else:
            # the robot's: gray 114 padding right and bottom to a square at full size, then a bilinear resize
            side = max(w, h)
            square = np.full((side, side, 3), 114, np.uint8)
            square[:h, :w] = bgr
            canvas = cv2.resize(square, (self.size, self.size), interpolation=cv2.INTER_LINEAR)
        if self.channel_order == "rgb":
            canvas = canvas[:, :, ::-1]
        x = np.ascontiguousarray(canvas.transpose(2, 0, 1))[None].astype(np.float32) / 255.0
        return x, s, ox, oy

    def __call__(self, bgr: np.ndarray, conf: float, nms: float):
        x, s, ox, oy = self._input(bgr)
        out = self.sess.run(None, {self.name: x})[0][0]  # (4+nc, anchors)
        boxes, scores, classes = [], [], []
        for c in np.unique(np.argmax(out[4:], axis=0)):
            cls_scores = out[4 + int(c)]
            keep = cls_scores >= conf
            if not keep.any():
                continue
            xywh = out[:4, keep].T
            sc = cls_scores[keep]
            x0 = xywh[:, 0] - xywh[:, 2] / 2
            y0 = xywh[:, 1] - xywh[:, 3] / 2
            x1 = xywh[:, 0] + xywh[:, 2] / 2
            y1 = xywh[:, 1] + xywh[:, 3] / 2
            xywh = np.stack([x0, y0, x1 - x0, y1 - y0], axis=1)
            idx = cv2.dnn.NMSBoxes(xywh.tolist(), sc.tolist(), conf, nms)
            for i in np.array(idx).flatten():
                boxes.append((x0[i], y0[i], x1[i], y1[i]))
                scores.append(float(sc[i]))
                classes.append(int(c))
        result = []
        for box, sc, c in zip(boxes, scores, classes):
            result.append((*unletterbox_box(box, s, ox, oy), sc, c))
        return filter_class_floors(result, self.names, self.class_floors)


def quat_mat(w, x, y, z):
    n = w * w + x * x + y * y + z * z
    if n < 1e-12:
        return np.eye(3)
    w, x, y, z = w / n ** 0.5, x / n ** 0.5, y / n ** 0.5, z / n ** 0.5
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


# head_pitch_link -> ROS optical frame (x right / y down / z forward), from zl head_pose.py.
R_OPTICAL_IN_HEAD = quat_mat(-0.5, 0.5, -0.5, 0.5)


class PerceptionNode(Node):
    def __init__(self, args):
        super().__init__(f"{args.robot}_yolo_perception")
        cfg = yaml.safe_load(Path(args.config).read_text())
        self.robot = args.robot
        model_path = args.model or cfg.get("model_path") or ""
        if model_path and not Path(model_path).is_absolute():
            # Relative model_path (the bundled default) is resolved next to the config.
            model_path = str((Path(args.config).resolve().parent / model_path).resolve())
        if not model_path:
            raise RuntimeError("yolo model path is empty: set model_path in the config or pass --model")
        self.names = list(cfg.get("classnames") or [])
        self.ball_class = cfg.get("ball_class", "Ball")
        self.opp_classes = set(cfg.get("opponent_classes") or [])
        self.publish_obstacles = bool(cfg.get("publish_obstacles", True))
        self.conf = float(cfg.get("confidence", 0.3))
        self.nms = float(cfg.get("nms", 0.45))
        self.observe = bool(args.observe)
        dbg = cfg.get("debug_image") or {}
        self.debug_on = bool(args.debug_image or dbg.get("enabled", False))
        self.debug_period = 1.0 / max(float(dbg.get("hz", 15.0)), 0.1)
        self.debug_quality = int(dbg.get("quality", 70))
        self.debug_scale = float(dbg.get("scale", 1.0))
        self.gate = RateGate(self.debug_period)  # a 30 fps camera gives 15 fps, not every 3rd frame
        floors = {str(k): float(v) for k, v in (cfg.get("class_confidence") or {}).items()}
        self.model = Yolo(model_path, int(cfg.get("threads", 4)),
                          letterbox=str(cfg.get("letterbox", "center")),
                          channel_order=str(cfg.get("channel_order", "rgb")),
                          class_floors=floors, names=self.names)
        self.depth = None
        self.k = None
        self.head_ext = None  # optional /robot/head_to_base override: (R, t)
        self.head_yaw = 0.0
        self.head_pitch = 0.0

        head_cfg = cfg.get("head") or {}
        self.head_yaw_offset = np.array(head_cfg.get("head_yaw_offset", [0.0005, 0.0, 0.325]), float)
        self.head_pitch_offset = np.array(head_cfg.get("head_pitch_offset", [0.0, 0.0, 0.054]), float)
        self.camera_offset = np.array(head_cfg.get("camera_offset", [0.065162, 0.0, 0.0934945]), float)
        self.camera_tilt = float(head_cfg.get("camera_tilt", 0.628319))
        self.yaw_joint = str(head_cfg.get("yaw_joint", "head_yaw"))
        self.pitch_joint = str(head_cfg.get("pitch_joint", "head_pitch"))

        cam = cfg.get("camera") or {}
        color_topic = cam.get("color", "/{robot}/camera/color/image_raw").format(robot=self.robot)
        depth_topic = cam.get("depth", "/{robot}/camera/depth/image_rect_raw").format(robot=self.robot)
        info_topic = cam.get("info", "/{robot}/camera/color/camera_info").format(robot=self.robot)
        states_topic = (head_cfg.get("joint_states") or "/{robot}/driver/joint_states").format(
            robot=self.robot)
        head_topic = (cfg.get("head_to_base_topic") or head_cfg.get("head_to_base_topic") or "")
        head_topic = head_topic.format(robot=self.robot) if head_topic else ""

        qos = QoSProfile(depth=2, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, color_topic, self.on_color, qos)
        self.create_subscription(Image, depth_topic, self.on_depth, qos)
        self.create_subscription(CameraInfo, info_topic, self.on_info, qos)
        if head_topic:
            self.create_subscription(PoseStamped, head_topic, self.on_head, 10)
        if JointStates is not None:
            states_qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                                    reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(JointStates, states_topic, self.on_joint_states, states_qos)

        if not self.observe:
            self.pub_ball = self.create_publisher(Ball, f"/{self.robot}/perception/ball", 10)
            self.pub_target = self.create_publisher(Point, f"/{self.robot}/perception/target_point", 10)
            self.pub_obs = self.create_publisher(PoseArray, f"/{self.robot}/perception/obstacles", 10)
        self.pub_debug = None
        debug_desc = "off"
        if self.debug_on:
            # reliable, so `ros2 topic hz` / rqt subscribers match; one frame deep like a live view
            self.pub_debug = self.create_publisher(
                CompressedImage, f"/{self.robot}/soccer/debug/detection_img",
                QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE))
            debug_desc = f"{1 / self.debug_period:g}Hz q{self.debug_quality} scale {self.debug_scale:g}"
        self.get_logger().info(
            f"YOLO perception {self.robot}: model={model_path} input={self.model.size} "
            f"letterbox={self.model.letterbox} channels={self.model.channel_order} "
            f"conf={self.conf} nms={self.nms} class_floors={floors or '-'} "
            f"mode={'observe' if self.observe else 'drive'} debug_image={debug_desc} "
            f"ball={self.ball_class} opponents={sorted(self.opp_classes)} "
            f"head={'topic:' + head_topic if head_topic else 'joint_states:' + states_topic}")

    def on_head(self, msg: PoseStamped):
        q = msg.pose.orientation
        self.head_ext = (
            quat_mat(q.w, q.x, q.y, q.z),
            np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z], float),
        )

    def on_joint_states(self, msg):
        for s in msg.states:
            if s.joint_name == self.yaw_joint:
                self.head_yaw = float(s.position)
            elif s.joint_name == self.pitch_joint:
                self.head_pitch = float(s.position)

    def on_depth(self, msg: Image):
        if msg.encoding == "32FC1":
            self.depth = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)

    def on_info(self, msg: CameraInfo):
        self.k = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def _camera_in_base(self):
        """Camera optical frame in the torso/base frame (same chain as zl head_pose)."""
        if self.head_ext is not None:
            return self.head_ext
        yaw, pitch = self.head_yaw, self.head_pitch
        rz = rot_z(yaw)
        r_head = rz @ rot_y(pitch)
        t = self.head_yaw_offset + rz @ self.head_pitch_offset + r_head @ self.camera_offset
        return r_head @ rot_y(self.camera_tilt) @ R_OPTICAL_IN_HEAD, t

    def _base_point(self, p_cam):
        if p_cam is None:
            return None
        r, t = self._camera_in_base()
        return r @ p_cam + t

    def publish_debug(self, msg: Image, bgr: np.ndarray, dets):
        """The robot's annotated debug frame: jpeg, header copied from the camera image."""
        img = draw_detections(bgr.copy(), dets, self.names)
        if self.debug_scale != 1.0:
            img = cv2.resize(img, None, fx=self.debug_scale, fy=self.debug_scale)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, self.debug_quality])
        if not ok:
            return
        out = CompressedImage()
        out.header = msg.header
        out.format = "jpeg"
        out.data = buf.tobytes()
        self.pub_debug.publish(out)

    def on_color(self, msg: Image):
        if msg.encoding not in ("rgb8", "bgr8"):
            return
        now = time.monotonic()
        debug_due = self.pub_debug is not None and self.gate.due(now)
        drive = (not self.observe and self.k is not None and self.depth is not None
                 and self.depth.shape == (msg.height, msg.width))
        if not (debug_due or drive):
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else img
        dets = self.model(bgr, self.conf, self.nms)
        if debug_due:
            self.gate.fire(now)
            self.publish_debug(msg, bgr, dets)
        if not drive or not dets:
            return

        def box_point(det):
            x0, y0, x1, y1 = (int(round(v)) for v in det[:4])
            a0, b0 = max(x0, 0), max(y0, 0)
            a1, b1 = min(x1, msg.width - 1), min(y1, msg.height - 1)
            if a1 <= a0 or b1 <= b0:
                return None
            d = self.depth[b0:b1 + 1, a0:a1 + 1]
            d = d[np.isfinite(d) & (d > 0.05) & (d < 30.0)]
            if d.size < 6:
                return None
            z = float(np.median(d))
            u, v = 0.5 * (a0 + a1), 0.5 * (b0 + b1)
            fx, fy, cx, cy = self.k
            return np.array([(u - cx) / fx * z, (v - cy) / fy * z, z])

        balls = [d for d in dets if self.names[d[5]] == self.ball_class]
        if balls:
            best = max(balls, key=lambda d: d[4])
            p_cam = box_point(best)
            p_base = self._base_point(p_cam) if p_cam is not None else None
            if p_base is not None:
                ball = Ball()
                ball.header.stamp = msg.header.stamp
                ball.header.frame_id = self.robot + "/base"
                ball.x = float(p_base[0])
                ball.y = float(p_base[1])
                ball.confidence = float(best[4] * 100.0)
                self.pub_ball.publish(ball)
                pt = Point()
                pt.x = float(p_base[0])
                pt.y = float(p_base[1])
                pt.z = float(p_base[2])
                self.pub_target.publish(pt)

        if self.publish_obstacles:
            obs = PoseArray()
            obs.header = msg.header
            obs.header.frame_id = "camera_optical"
            for det in dets:
                if self.names[det[5]] not in self.opp_classes:
                    continue
                p_cam = box_point(det)
                if p_cam is None:
                    continue
                pose = Pose()
                pose.position.x, pose.position.y, pose.position.z = (float(v) for v in p_cam)
                obs.poses.append(pose)
            self.pub_obs.publish(obs)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot", required=True)
    ap.add_argument("--config", default=str(Path(__file__).resolve().parents[1] / "configs/perception/yolo.yaml"))
    ap.add_argument("--model", default="", help="override config model_path")
    ap.add_argument("--observe", action="store_true",
                    help="detect only: publish nothing that drives the robot (no perception/ball, "
                         "target_point, obstacles)")
    ap.add_argument("--debug-image", action="store_true",
                    help="publish the annotated /<robot>/soccer/debug/detection_img "
                         "(or set debug_image.enabled in the config)")
    args = ap.parse_args()
    rclpy.init()
    try:
        rclpy.spin(PerceptionNode(args))
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
