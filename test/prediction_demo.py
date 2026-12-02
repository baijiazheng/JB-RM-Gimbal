#!/usr/bin/env python3
# encoding: utf-8
"""预测算法验证（不需要 STM32/电池）

用法：
  1. 拿一个红色物体（杯子/笔/手机屏幕显示红色）
  2. 左右匀速移动
  3. 观察：
     · 白色框 = 当前检测
     · 黄色框 = EMA 滤波后
     · 红色框 = 预测位置（★ 应该领先于白色框）
     · 顶部显示 omega（角速度估计）

按键：
  q = 退出
  a/z = 调 alpha（EMA 系数）
  t/g = 调预测时间（飞行时间）
"""
import cv2
import numpy as np

# ── 参数 ──
ALPHA = 0.7            # EMA 系数
T_FLIGHT = 0.04        # 预测飞行时间（秒）
OMEGA_ALPHA = 0.3      # omega 的滤波系数（防抖）
threshold = 200
exposure = 50

# # ── HSV 红色范围 ──
# LOW1, HIGH1 = np.array([0, 120, 130]),   np.array([10, 255, 255])
# LOW2, HIGH2 = np.array([170, 120, 130]), np.array([180, 255, 255])

# =========启动摄像头==========
cap = cv2.VideoCapture(2, cv2.CAP_V4L2)
if not cap.isOpened():
    raise SystemExit("打不开摄像头")
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_AUTO_EXPOSURE,1)
cap.set(cv2.CAP_PROP_EXPOSURE,exposure)

# ── 状态 ──
cx_f = None         # EMA 后的 cx
last_cx = None
omega_f = 0.0
last_t = cv2.getTickCount()

print("=" * 50)
print("预测验证工具")
print("  白框 = 当前检测")
print("  黄框 = EMA 滤波")
print("  红框 = 预测位置（应该领先）")
print("  q = 退出 | a/z 调 alpha | t/g 调预测时间")
print("=" * 50)

while True:
    ok, frame = cap.read()
    if not ok:
        break

    # hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    # mask = cv2.inRange(hsv, LOW1, HIGH1)
    # mask |= cv2.inRange(hsv, LOW2, HIGH2)
    # k = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
    # mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    # mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)

    #获取指定图格式并降噪得轮廓
    gray = cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
    _, binary = cv2.threshold(gray, threshold, 255, cv2.THRESH_BINARY)
    # 形态学去噪
    k = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, k)
    binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, k)

    cnts, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if cnts:
        c = max(cnts, key=cv2.contourArea)
        if cv2.contourArea(c) > 800:
            x, y, w, h = cv2.boundingRect(c)
            cx = x + w // 2

            # ── 时间差 ──
            now = cv2.getTickCount()
            dt = (now - last_t) / cv2.getTickFrequency()
            if dt <= 0 or dt > 0.5:
                dt = 0.033
            last_t = now

            # ── EMA 滤波 ──
            if cx_f is None:
                cx_f = float(cx)
            else:
                cx_f = ALPHA * cx + (1 - ALPHA) * cx_f

            # ── 角速度估计（像素/秒）──
            if last_cx is not None:
                omega_raw = (cx_f - last_cx) / dt
                omega_f = OMEGA_ALPHA * omega_raw + (1 - OMEGA_ALPHA) * omega_f   #滤波omega
            last_cx = cx_f

            # ── 预测位置 ──
            cx_pred = cx_f + omega_f * T_FLIGHT  #下一状态位置

            # ── 画框 ──
            # 白框：当前检测
            cv2.rectangle(frame, (x, y), (x + w, y + h), (255, 255, 255), 1)
            # 黄框：EMA
            cv2.line(frame, (int(cx_f), y), (int(cx_f), y + h), (0, 255, 255), 2)
            # 红框：预测
            cv2.line(frame, (int(cx_pred), y - 20), (int(cx_pred), y + h + 20), (0, 0, 255), 3)
            # 厘米/秒 → 度/秒（粗略：假设 fx≈500，640 宽）
            omega_dps = omega_f / 500.0 * 57.3
            cv2.putText(frame, f"alpha={ALPHA:.2f}  T={T_FLIGHT*1000:.0f}ms",
                        (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
            cv2.putText(frame, f"omega={omega_dps:+.1f} deg/s  lead={cx_pred-cx_f:+.1f}px",
                        (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1)
            cv2.putText(frame, f"lead_time={T_FLIGHT*1000:.0f}ms",
                        (10, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 1)

    cv2.imshow("prediction test", frame)
    cv2.imshow("binary", binary)

    key = cv2.waitKey(1) & 0xFF
    if key == ord('q'):
        break
    elif key == ord('a'):
        ALPHA = min(0.95, ALPHA + 0.05)
    elif key == ord('z'):
        ALPHA = max(0.1, ALPHA - 0.05)
    elif key == ord('t'):
        T_FLIGHT = min(0.2, T_FLIGHT + 0.01)
    elif key == ord('g'):
        T_FLIGHT = max(0.0, T_FLIGHT - 0.01)

cap.release()
cv2.destroyAllWindows()
