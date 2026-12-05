#!/usr/bin/env python3
"""
MediaPipe → Gazebo 桥接节点。

用摄像头识别你的手，算出每根手指两个关节（掌指关节 MCP、近端指间关节 PIP）
的弯曲角度，转换成 Gazebo 里机械手的关节角度，发布到
/hand_controller/commands（Float64MultiArray，10 个值，单位弧度）。

运行（先 source ROS 和 workspace）：
    ros2 run hand_teleop bridge
"""
import math
import os

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

import cv2
import numpy as np
import mediapipe as mp
from mediapipe.tasks import python
from mediapipe.tasks.python import vision

from ament_index_python.packages import get_package_share_directory

# 每根手指的 4 个关键点索引（MCP, PIP, DIP, TIP）
FINGERS = {
    "thumb":  [1, 2, 3, 4],
    "index":  [5, 6, 7, 8],
    "middle": [9, 10, 11, 12],
    "ring":   [13, 14, 15, 16],
    "pinky":  [17, 18, 19, 20],
}

# 手部骨骼连线（用于画骨架）
HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12),
    (9, 13), (13, 14), (14, 15), (15, 16),
    (13, 17), (17, 18), (18, 19), (19, 20),
    (0, 17),
]
FINGERTIPS = [4, 8, 12, 16, 20]

# 发布顺序必须和 hand_controllers.yaml 里的 joints 顺序一致
JOINT_ORDER = [
    "thumb_mcp", "thumb_pip",
    "index_mcp", "index_pip",
    "middle_mcp", "middle_pip",
    "ring_mcp", "ring_pip",
    "pinky_mcp", "pinky_pip",
]

MAX_CURL = math.pi / 2.0   # 关节最大弯曲角（弧度），对应手指完全弯曲


def angle_at(a, b, c):
    """以 b 为顶点、a 和 c 为两端的夹角（度）。180=伸直，越小越弯。"""
    ba = (a[0] - b[0], a[1] - b[1])
    bc = (c[0] - b[0], c[1] - b[1])
    dot = ba[0] * bc[0] + ba[1] * bc[1]
    l1 = math.hypot(*ba)
    l2 = math.hypot(*bc)
    if l1 == 0 or l2 == 0:
        return 180.0
    cosv = max(-1.0, min(1.0, dot / (l1 * l2)))
    return math.degrees(math.acos(cosv))


def curl_to_rad(flexion_deg):
    """手指弯曲角(180=伸直) -> 机械手关节角(弧度，负值=弯曲)。"""
    t = (180.0 - flexion_deg) / 180.0
    return -MAX_CURL * t


def draw_hand(frame, landmarks, w, h):
    """在画面上画出手部骨骼（绿色连线 + 关节点）。"""
    pts = [(int(lm.x * w), int(lm.y * h)) for lm in landmarks]
    for a, b in HAND_CONNECTIONS:
        cv2.line(frame, pts[a], pts[b], (0, 255, 0), 2)
    for i, p in enumerate(pts):
        if i in FINGERTIPS:
            cv2.circle(frame, p, 6, (0, 0, 255), -1)
        else:
            cv2.circle(frame, p, 3, (255, 255, 255), -1)


class HandBridge(Node):
    def __init__(self):
        super().__init__('hand_bridge')
        self.pub = self.create_publisher(
            Float64MultiArray, '/hand_controller/commands', 10)

        # 加载手部识别模型
        model_path = os.path.join(
            get_package_share_directory('hand_teleop'),
            'models', 'hand_landmarker.task')
        options = vision.HandLandmarkerOptions(
            base_options=python.BaseOptions(model_asset_path=model_path),
            running_mode=vision.RunningMode.IMAGE,
            num_hands=1,
            min_hand_detection_confidence=0.5,
            min_hand_presence_confidence=0.5,
            min_tracking_confidence=0.5,
        )
        self.landmarker = vision.HandLandmarker.create_from_options(options)

        # 打开摄像头。
        # 关键：这台是 Orbbec 相机，OpenCV 默认会走 obsensor 后端而失败，
        # 必须强制 V4L2 后端 + YUYV 格式。
        self.cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'YUYV'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cap.set(cv2.CAP_PROP_FPS, 30)
        if not self.cap.isOpened():
            self.get_logger().error("打不开摄像头 /dev/video0")

        # 关节角度平滑（指数移动平均）
        self.ema = None
        self.alpha = 0.35

        # 每 30ms 处理一帧（约 30Hz）
        self.timer = self.create_timer(0.03, self.tick)
        self.get_logger().info("hand_bridge 已启动，正在跟随你的手...")

    def tick(self):
        ok, frame = self.cap.read()
        if not ok:
            return

        frame = cv2.flip(frame, 1)
        h, w = frame.shape[:2]

        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
        result = self.landmarker.detect(mp_image)

        if result.hand_landmarks:
            hand = result.hand_landmarks[0]
            pts = [(lm.x * w, lm.y * h) for lm in hand]
            draw_hand(frame, hand, w, h)

            joints = {}
            for name, idx in FINGERS.items():
                mcp, pip, dip, tip = idx
                # 掌指关节角度：手腕(0) - MCP - PIP
                mcp_flex = angle_at(pts[0], pts[mcp], pts[pip])
                # 近端指间关节角度：MCP - PIP - DIP
                pip_flex = angle_at(pts[mcp], pts[pip], pts[dip])
                joints[name + "_mcp"] = curl_to_rad(mcp_flex)
                joints[name + "_pip"] = curl_to_rad(pip_flex)
        else:
            # 没检测到手 -> 伸直（全 0）
            joints = {j: 0.0 for j in JOINT_ORDER}
            cv2.putText(frame, "未检测到手", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)

        cmd = np.array([joints[j] for j in JOINT_ORDER], dtype=np.float64)

        # 平滑，减少抖动
        if self.ema is None:
            self.ema = cmd
        else:
            self.ema = self.alpha * cmd + (1 - self.alpha) * self.ema

        msg = Float64MultiArray()
        msg.data = self.ema.tolist()
        self.pub.publish(msg)

        # 显示相机画面 + 手部骨架
        cv2.imshow("相机画面 Camera Feed", frame)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = HandBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cap.release()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
