#!/usr/bin/env python3
"""YOLO ball/opponent perception for the robocup_sim head camera.

Started by ``robocup_sim up --ball-source yolo`` for each robot. It replaces the
relay's GT ``perception/ball`` and ``perception/target_point`` (the relay skips
them when ``perception_source:=yolo``) and optionally publishes the detected
opponents on ``/<robot>/perception/obstacles`` in the camera optical frame.

The model is referenced by path in ``configs/perception/yolo.yaml`` (or
``--model``); it is not committed.  The default vendor sim detector
``sim_data_det_0126.onnx`` has Ball/Goalpost/Person/Opponent/... classes, so the
same model can serve the ball and the opponent slots.

Ball output contract (same as the relay):
  /<robot>/perception/target_point   Point, base frame
  /<robot>/perception/ball           robot_interfaces/Ball, base frame
Obstacles (optional):
  /<robot>/perception/obstacles      PoseArray, camera optical frame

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
from sensor_msgs.msg import CameraInfo, Image

try:  # optional: the sim always publishes joint_states, so this is the normal path
    from robot_interfaces.msg import JointStates
except ImportError:  # pragma: no cover - only outside the ROS runtime
    JointStates = None


class Yolo:
    """Ultralytics YOLOv8 ONNX export: output (1, 4 + n_cls, anchors), boxes cx cy w h."""

    def __init__(self, path: str, threads: int = 4):
        so = ort.SessionOptions()
        so.intra_op_num_threads = threads
        so.inter_op_num_threads = 1
        self.sess = ort.InferenceSession(path, so, providers=["CPUExecutionProvider"])
        inp = self.sess.get_inputs()[0]
        self.name, self.size = inp.name, int(inp.shape[2])

    def __call__(self, bgr: np.ndarray, conf: float, nms: float):
        h, w = bgr.shape[:2]
        s = self.size / max(w, h)
        nw, nh = int(round(w * s)), int(round(h * s))
        ox, oy = (self.size - nw) // 2, (self.size - nh) // 2
        ys = (np.arange(nh) / s).astype(np.int32).clip(0, h - 1)
        xs = (np.arange(nw) / s).astype(np.int32).clip(0, w - 1)
        canvas = np.full((self.size, self.size, 3), 114, np.uint8)
        canvas[oy:oy + nh, ox:ox + nw] = bgr[ys][:, xs]
        x = canvas.transpose(2, 0, 1)[None].astype(np.float32) / 255.0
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
        for (x0, y0, x1, y1), sc, c in zip(boxes, scores, classes):
            result.append(((x0 - ox) / s, (y0 - oy) / s, (x1 - ox) / s, (y1 - oy) / s, sc, c))
        return result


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
        if not model_path:
            raise RuntimeError("yolo model path is empty: set model_path in the config or pass --model")
        self.names = list(cfg.get("classnames") or [])
        self.ball_class = cfg.get("ball_class", "Ball")
        self.opp_classes = set(cfg.get("opponent_classes") or [])
        self.publish_obstacles = bool(cfg.get("publish_obstacles", True))
        self.conf = float(cfg.get("confidence", 0.3))
        self.nms = float(cfg.get("nms", 0.45))
        self.model = Yolo(model_path, int(cfg.get("threads", 4)))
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

        self.pub_ball = self.create_publisher(Ball, f"/{self.robot}/perception/ball", 10)
        self.pub_target = self.create_publisher(Point, f"/{self.robot}/perception/target_point", 10)
        self.pub_obs = self.create_publisher(PoseArray, f"/{self.robot}/perception/obstacles", 10)
        self.get_logger().info(
            f"YOLO perception {self.robot}: model={model_path} input={self.model.size} "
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

    def on_color(self, msg: Image):
        if msg.encoding not in ("rgb8", "bgr8") or self.k is None or self.depth is None:
            return
        if self.depth.shape != (msg.height, msg.width):
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else img
        dets = self.model(bgr, self.conf, self.nms)
        if not dets:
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
                now = time.monotonic()
                if now - getattr(self, "_last_ball_log", 0.0) > 2.0:
                    self._last_ball_log = now
                    self.get_logger().info(
                        f"ball base=({pt.x:.2f}, {pt.y:.2f}, {pt.z:.2f}) "
                        f"conf={ball.confidence:.0f}")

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
