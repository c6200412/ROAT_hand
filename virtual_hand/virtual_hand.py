"""
虚拟手 v3 —— 摄像头 + MediaPipe(Tasks) 识别手部，画出骨骼骨架，
算出每根手指的弯曲角度，并映射成"将来要发给舵机"的舵机角度。

流程：你的手 → 关键点 → 手指弯曲角 → 舵机角度（0~180）
以后接真机械手时，只要把这个舵机角度通过串口发给控制板即可。

运行：
    python3 virtual_hand.py
退出：
    按键盘 q 键
"""

import math
import os
import cv2
import numpy as np
import mediapipe as mp
from mediapipe.tasks import python
from mediapipe.tasks.python import vision

# 串口（实体手用，可选）：没装 pyserial 或没插板子时自动跳过
try:
    import serial
    _HAS_SERIAL = True
except ImportError:
    serial = None
    _HAS_SERIAL = False

# ---- 模型文件：跟脚本放在同一个目录 ----
MODEL_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                          "hand_landmarker.task")

# ---- 手部骨骼连线（MediaPipe 21 个关键点之间的连接关系）----
HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),           # 拇指
    (0, 5), (5, 6), (6, 7), (7, 8),           # 食指
    (5, 9), (9, 10), (10, 11), (11, 12),      # 中指
    (9, 13), (13, 14), (14, 15), (15, 16),    # 无名指
    (13, 17), (17, 18), (18, 19), (19, 20),   # 小指
    (0, 17),                                   # 手掌（手腕到小指根）
]

# 指尖关键点索引（高亮显示）
FINGERTIPS = [4, 8, 12, 16, 20]

# 手指关键点索引：每根手指 [掌指关节, 近端指间关节, 远端指间关节, 指尖]
FINGERS = {
    "拇指":  [1, 2, 3, 4],
    "食指":  [5, 6, 7, 8],
    "中指":  [9, 10, 11, 12],
    "无名指": [13, 14, 15, 16],
    "小指":  [17, 18, 19, 20],
}

# ---- 舵机映射配置（一根手指一个舵机，SG90 范围 0~180）----
# 假设：手指伸直(弯曲角=180) → 舵机"松开"位置；手指弯曲(弯曲角=0) → 舵机"拉紧"位置
# 如果将来你的机械结构方向相反，把下面两个值对调即可。
SERVO_STRAIGHT = 0     # 手指伸直时舵机应转到的角度
SERVO_BENT = 180       # 手指完全弯曲时舵机应转到的角度

# ---- 串口发送配置（实体手用，可选）----
# 端口可用环境变量 HAND_SERIAL_PORT 覆盖；默认按常见顺序自动探测
SERIAL_BAUD = 115200
SERIAL_PORTS = ["/dev/ttyACM0", "/dev/ttyUSB0"]
# 发送顺序必须和单片机固件里的解析顺序一致
FINGER_ORDER = ["拇指", "食指", "中指", "无名指", "小指"]


def open_serial():
    """尝试打开串口，找不到就返回 None（只画图、不发数据）。"""
    if not _HAS_SERIAL:
        print("未安装 pyserial，跳过串口。安装：pip3 install pyserial")
        return None
    ports = [os.environ.get("HAND_SERIAL_PORT", "")] + SERIAL_PORTS
    for port in ports:
        if not port:
            continue
        try:
            ser = serial.Serial(port, SERIAL_BAUD, timeout=1)
            print(f"串口已连接: {port}，正在发送舵机角度")
            return ser
        except (serial.SerialException, OSError):
            continue
    print("未找到串口，本次只画图不发数据（接实体手时插上 ESP32-S3 再试）")
    return None


def angle_at(a, b, c):
    """
    计算以 b 为顶点、a 和 c 为两端的夹角（度）。
    返回 0~180：180 表示伸直，数值越小越弯曲。
    """
    ba = (a[0] - b[0], a[1] - b[1])
    bc = (c[0] - b[0], c[1] - b[1])
    dot = ba[0] * bc[0] + ba[1] * bc[1]
    len_ba = math.hypot(*ba)
    len_bc = math.hypot(*bc)
    if len_ba == 0 or len_bc == 0:
        return 180.0
    cos_val = max(-1.0, min(1.0, dot / (len_ba * len_bc)))
    return math.degrees(math.acos(cos_val))


def finger_angles(landmarks, w, h):
    """
    根据关键点算出每根手指的弯曲角度（度）。
    返回 {手指名: 角度}，180=伸直，越小越弯。
    """
    pts = [(lm.x * w, lm.y * h) for lm in landmarks]
    result = {}
    for name, idx in FINGERS.items():
        a, b, c = pts[idx[0]], pts[idx[1]], pts[idx[2]]
        result[name] = angle_at(a, b, c)
    return result


def servo_angle(flexion):
    """
    把手指弯曲角(0~180, 180=伸直)线性映射成舵机角度(0~180)。
    flexion=180 → SERVO_STRAIGHT；flexion=0 → SERVO_BENT。
    """
    t = (180.0 - flexion) / 180.0   # 0=伸直, 1=完全弯曲
    s = SERVO_STRAIGHT + (SERVO_BENT - SERVO_STRAIGHT) * t
    return int(round(max(0, min(180, s))))


def draw_hand(frame, landmarks, w, h):
    """在画面上画出关键点和骨骼连线（"虚拟手"本体）。"""
    pts = [(int(lm.x * w), int(lm.y * h)) for lm in landmarks]

    for a, b in HAND_CONNECTIONS:
        cv2.line(frame, pts[a], pts[b], (0, 255, 0), 2)

    for i, p in enumerate(pts):
        if i in FINGERTIPS:
            cv2.circle(frame, p, 8, (0, 0, 255), -1)
        else:
            cv2.circle(frame, p, 4, (255, 255, 255), -1)


def draw_servo_bars(frame, servo_map):
    """在画面下方画出每根手指对应的舵机角度条（0~180 的进度条）。"""
    h = frame.shape[0]
    bar_x = 20
    bar_w = 200
    bar_h = 12
    gap = 30
    y = h - len(servo_map) * gap

    for name, s in servo_map.items():
        cv2.putText(frame, name, (bar_x, y - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        # 外框
        cv2.rectangle(frame, (bar_x + 60, y),
                      (bar_x + 60 + bar_w, y + bar_h), (80, 80, 80), 1)
        # 填充（橙色 = 当前舵机角度）
        fill = int(bar_w * s / 180.0)
        cv2.rectangle(frame, (bar_x + 60, y),
                      (bar_x + 60 + fill, y + bar_h), (0, 200, 255), -1)
        # 数值
        cv2.putText(frame, f"{s}°", (bar_x + 60 + bar_w + 8, y + bar_h),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
        y += gap


# ---- 人手仿真：几何模型 ----
# 每根手指: 名称, 指根相对(px, wrist_y)的偏移, 伸直方向角(0=竖直向上, 正=向右),
#           各节长度(近→远), 各关键点半径, 弯曲方向(朝掌心)
SKIN = (206, 184, 178)         # 肤色 (BGR)
SKIN_SHADOW = (168, 140, 128)  # 阴影 / 褶皱
NAIL = (240, 226, 214)         # 指甲

FINGER_MODEL = [
    ("食指",  (-31, -130),  -8, [56, 44, 30], [14, 12, 10,  8],  1),
    ("中指",  (  0, -136),   0, [66, 52, 34], [15, 13, 11,  9],  1),
    ("无名指", ( 31, -130),   7, [60, 47, 31], [14, 12, 10,  8], -1),
    ("小指",  ( 52, -118),  18, [38, 28, 20], [11,  9,  8,  7], -1),
]
# 拇指只有 2 节（人手拇指没有中节指骨）
THUMB = ("拇指", (-62, -66), -50, [48, 36], [16, 13, 10], 1)


def _dir(angle_deg):
    """方向角(0=上, 正=右) -> 单位向量 (x, y)。屏幕坐标 y 向下。"""
    a = math.radians(angle_deg)
    return math.sin(a), -math.cos(a)


def finger_polygon(pts, radii):
    """由中心折线和各点半径，生成带圆润指尖的闭合手指轮廓。"""
    n = len(pts)
    if n < 2:
        return [(int(x), int(y)) for x, y in pts]
    left, right = [], []
    for i, p in enumerate(pts):
        if i == 0:
            d = (pts[1][0] - p[0], pts[1][1] - p[1])
        elif i == n - 1:
            d = (p[0] - pts[i - 1][0], p[1] - pts[i - 1][1])
        else:
            d = (pts[i + 1][0] - pts[i - 1][0], pts[i + 1][1] - pts[i - 1][1])
        length = math.hypot(*d) or 1.0
        nx, ny = -d[1] / length, d[0] / length   # 左缘法向量
        r = radii[i]
        left.append((p[0] + nx * r, p[1] + ny * r))
        right.append((p[0] - nx * r, p[1] - ny * r))

    poly = list(left)
    # 圆润指尖：从左缘沿法向量扫过 180° 到右缘，经过指尖正前方
    tip = pts[-1]
    d = (pts[-1][0] - pts[-2][0], pts[-1][1] - pts[-2][1])
    n_ang = math.atan2(d[0], -d[1])
    r = radii[-1]
    for k in range(1, 17):
        a = n_ang - math.pi * k / 16
        poly.append((tip[0] + r * math.cos(a), tip[1] + r * math.sin(a)))
    poly += right[::-1]
    return [(int(x), int(y)) for x, y in poly]


def draw_finger(canvas, pts, radii):
    """画一根手指：填色、关节褶皱、指甲。pts 从指根到指尖。"""
    poly = finger_polygon(pts, radii)
    cv2.fillPoly(canvas, [np.array(poly, np.int32)], SKIN)
    cv2.polylines(canvas, [np.array(poly, np.int32)], True, SKIN_SHADOW, 1)

    # 关节褶皱：中间关节处垂直于该节方向画一条细线
    for i in range(1, len(pts) - 1):
        d = (pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
        length = math.hypot(*d) or 1.0
        nx, ny = -d[1] / length, d[0] / length
        r = radii[i] * 0.85
        x, y = pts[i]
        cv2.line(canvas, (int(x + nx * r), int(y + ny * r)),
                 (int(x - nx * r), int(y - ny * r)), SKIN_SHADOW, 1)

    # 指甲：指尖附近一小块亮色椭圆
    d = (pts[-1][0] - pts[-2][0], pts[-1][1] - pts[-2][1])
    length = math.hypot(*d) or 1.0
    ang = math.degrees(math.atan2(d[1], d[0]))
    cx = pts[-1][0] - d[0] / length * radii[-1] * 0.4
    cy = pts[-1][1] - d[1] / length * radii[-1] * 0.4
    cv2.ellipse(canvas, (int(cx), int(cy)),
                (max(2, int(length * 0.22)), max(2, int(radii[-1] * 0.6))),
                ang, 0, 360, NAIL, -1)


def draw_curve(canvas, p0, p1, ctrl, color, thickness=1, n=40):
    """二次贝塞尔曲线，用来画掌纹。"""
    pts = []
    for k in range(n + 1):
        t = k / n
        x = (1 - t) ** 2 * p0[0] + 2 * (1 - t) * t * ctrl[0] + t ** 2 * p1[0]
        y = (1 - t) ** 2 * p0[1] + 2 * (1 - t) * t * ctrl[1] + t ** 2 * p1[1]
        pts.append((int(x), int(y)))
    cv2.polylines(canvas, [np.array(pts, np.int32)], False, color, thickness)


def draw_human_hand(canvas, flexion_map):
    """
    在 canvas 上画一只接近人手的手：手掌(含虎口/大小鱼际) + 4 根三节手指
    + 拇指(两节)，手指弯曲跟随 flexion_map（手指名 -> 弯曲角，180=伸直）。
    """
    H, W = canvas.shape[:2]
    px = W // 2
    wrist_y = int(H * 0.87)     # 腕上沿

    # ---- 前臂 ----
    fw = int(W * 0.11)
    cv2.fillPoly(canvas, [np.array([
        (px - fw, H), (px + fw, H),
        (px + fw - 4, wrist_y + 8), (px - fw + 4, wrist_y + 8)
    ], np.int32)], SKIN_SHADOW)

    # ---- 手掌轮廓（含小指侧小鱼际、拇指侧大鱼际/虎口）----
    palm = np.array([
        (px - 24, wrist_y + 18), (px + 24, wrist_y + 18),   # 腕底
        (px + 60, wrist_y - 28), (px + 64, wrist_y - 78),   # 小指侧
        (px + 58, wrist_y - 108), (px + 52, wrist_y - 118), # 小指根
        (px + 31, wrist_y - 130), (px,      wrist_y - 136), # 无名指/中指根
        (px - 31, wrist_y - 130), (px - 50, wrist_y - 104), # 食指根/虎口上
        (px - 62, wrist_y - 66),  (px - 54, wrist_y - 14),  # 虎口/大鱼际
        (px - 40, wrist_y + 6),                             # 腕左内
    ], np.int32)
    cv2.fillPoly(canvas, [palm], SKIN)
    cv2.polylines(canvas, [palm], True, SKIN_SHADOW, 1)

    # ---- 掌纹（几条贝塞尔曲线）----
    draw_curve(canvas, (px - 44, wrist_y - 90), (px + 56, wrist_y - 96),
               (px + 6, wrist_y - 112), SKIN_SHADOW, 1)
    draw_curve(canvas, (px - 44, wrist_y - 92), (px - 60, wrist_y - 42),
               (px - 40, wrist_y - 58), SKIN_SHADOW, 1)
    cv2.line(canvas, (px - 22, wrist_y + 2), (px + 22, wrist_y + 2),
             SKIN_SHADOW, 1)

    # ---- 手指 ----
    def finger_points(name, dx, dy, base_angle, lengths, radii, curl_sign):
        flexion = flexion_map.get(name, 180.0)   # 没检测到手时默认伸直
        total_curl = 180.0 - flexion             # 0~180，越大越弯
        if len(lengths) == 3:
            bends = [total_curl * 0.40, total_curl * 0.35, total_curl * 0.25]
        else:
            bends = [total_curl * 0.60, total_curl * 0.40]
        pts = [(px + dx, wrist_y + dy)]
        ang = base_angle
        for L, bend in zip(lengths, bends):
            ang += curl_sign * bend
            ux, uy = _dir(ang)
            pts.append((pts[-1][0] + L * ux, pts[-1][1] + L * uy))
        return pts

    # 先画小指侧（后面），再画食指侧，让重叠关系自然
    for name, (dx, dy), ang, L, radii, sign in reversed(FINGER_MODEL):
        pts = finger_points(name, dx, dy, ang, L, radii, sign)
        draw_finger(canvas, pts, radii)
        tip = pts[-1]
        cv2.putText(canvas, f"{name} {flexion_map.get(name, 180.0):.0f}°",
                    (int(tip[0]) - 38, int(tip[1]) - 16),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    # 拇指（最后画，叠在手掌上）
    name, (dx, dy), ang, L, radii, sign = THUMB
    pts = finger_points(name, dx, dy, ang, L, radii, sign)
    draw_finger(canvas, pts, radii)
    tip = pts[-1]
    cv2.putText(canvas, f"{name} {flexion_map.get(name, 180.0):.0f}°",
                (int(tip[0]) - 38, int(tip[1]) - 16),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)


def main():
    # 1. 初始化手部识别器
    options = vision.HandLandmarkerOptions(
        base_options=python.BaseOptions(model_asset_path=MODEL_PATH),
        running_mode=vision.RunningMode.IMAGE,   # 每帧当一张图处理，简单够用
        num_hands=1,
        min_hand_detection_confidence=0.5,
        min_hand_presence_confidence=0.5,
        min_tracking_confidence=0.5,
    )
    landmarker = vision.HandLandmarker.create_from_options(options)

    # 2. 打开摄像头
    cap = cv2.VideoCapture(0)   # 0 = 第一个摄像头；打不开就试 1
    if not cap.isOpened():
        print("打不开摄像头，试试把 VideoCapture(0) 改成 VideoCapture(1)")
        return

    print("虚拟手已启动。按 q 退出。")

    # 3. 打开串口（实体手用；没有则跳过）
    ser = open_serial()

    # 人手仿真画布（独立窗口）
    hand_canvas = np.zeros((560, 360, 3), dtype=np.uint8)

    while True:
        ok, frame = cap.read()
        if not ok:
            break

        frame = cv2.flip(frame, 1)   # 镜像，像照镜子
        h, w = frame.shape[:2]

        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
        result = landmarker.detect(mp_image)

        lines = ["手指弯曲角(180=伸直):"]
        flexion_map = {}
        servo_map = {}

        for hand in result.hand_landmarks:
            draw_hand(frame, hand, w, h)
            flexion_map = finger_angles(hand, w, h)
            for name, flexion in flexion_map.items():
                lines.append(f"{name}:{flexion:.0f}°")
                servo_map[name] = servo_angle(flexion)

        # 发串口（实体手）：没检测到手时发伸直位置
        if ser is not None:
            try:
                if servo_map:
                    line = ",".join(str(servo_map.get(k, SERVO_STRAIGHT))
                                    for k in FINGER_ORDER)
                else:
                    line = ",".join(str(SERVO_STRAIGHT) for _ in FINGER_ORDER)
                ser.write((line + "\n").encode()) //发送串口数据
            except (serial.SerialException, OSError):
                print("串口断开")
                ser.close()
                ser = None

        # 左上角打印手指弯曲角度
        y = 30
        for line in lines:
            cv2.putText(frame, line, (10, y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            y += 28

        # 下方画舵机角度条
        if servo_map:
            draw_servo_bars(frame, servo_map)

        # 人手仿真窗口（独立画布）
        hand_canvas[:] = (25, 25, 30)
        draw_human_hand(hand_canvas, flexion_map)
        cv2.imshow("人手仿真 Human Hand", hand_canvas)

        cv2.imshow("虚拟手 Virtual Hand", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

    if ser is not None:
        ser.close()
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
