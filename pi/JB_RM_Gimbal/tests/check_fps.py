#!/usr/bin/env python3
# encoding: utf-8
"""相机帧率 / 延迟测量

用途：判断"卡"是不是帧率不足导致的
  正常：30fps（33ms/帧）
  掉帧：<20fps  → 延迟直接翻倍

用法：
  python3 check_fps.py          # 跑 5 秒
  python3 check_fps.py 10       # 跑 10 秒

输出：
  · 实际帧率（fps）
  · 每帧耗时（ms）
  · 最长卡顿（ms）
  · 曝光/增益当前值
"""
import cv2
import time
import sys
import numpy as np

DURATION = int(sys.argv[1]) if len(sys.argv) > 1 else 5

# ★ 必须用 CAP_V4L2（否则 cap.set 静默失败）
cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
if not cap.isOpened():
    raise SystemExit("❌ 打不开摄像头")

# 和 Tracker.py 一致的配置
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 360)
cap.set(cv2.CAP_PROP_EXPOSURE, 50)

print("=" * 60)
print("相机帧率测量")
print("=" * 60)
print(f"  分辨率: {int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))}")
print(f"  报告帧率: {cap.get(cv2.CAP_PROP_FPS):.1f} fps")
print(f"  曝光: {cap.get(cv2.CAP_PROP_EXPOSURE):.1f}")
print(f"  增益: {cap.get(cv2.CAP_PROP_GAIN):.1f}")
print()

# 预热（丢掉前几帧）
for _ in range(10):
    cap.read()

print(f"  测量 {DURATION} 秒...")
print()

times = []
prev = time.perf_counter()
t_start = prev
n = 0

while (time.perf_counter() - t_start) < DURATION:
    ok, frame = cap.read()
    if not ok:
        print("  ⚠️ 读帧失败")
        break
    now = time.perf_counter()
    times.append((now - prev) * 1000)
    prev = now
    n += 1

cap.release()

if not times:
    raise SystemExit("没有采集到帧")

times = times[1:]   # 去掉第一帧（包含预热残留）
arr = np.array(times)

elapsed = sum(times) / 1000.0
fps = len(times) / elapsed

print("=" * 60)
print("结果")
print("=" * 60)
print(f"  采集帧数   : {len(times)}")
print(f"  总耗时     : {elapsed:.2f} s")
print(f"  ★ 实际帧率 : {fps:.1f} fps   → 每帧 {1000/fps:.1f} ms")
print()
print(f"  帧间隔 平均 : {arr.mean():.1f} ms")
print(f"  帧间隔 中位 : {np.median(arr):.1f} ms")
print(f"  帧间隔 最大 : {arr.max():.1f} ms    ← 卡顿")
print(f"  帧间隔 最小 : {arr.min():.1f} ms")
print(f"  标准差      : {arr.std():.1f} ms")
print()

# 判定
print("=" * 60)
print("判定")
print("=" * 60)
if fps >= 28:
    print("  ✅ 帧率正常（~30fps）")
    print("     → 延迟不来自相机")
elif fps >= 20:
    print(f"  ⚠️ 帧率偏低（{fps:.1f}fps，理想 30）")
    print(f"     → 每帧多花 {1000/fps - 33:.0f}ms")
    print("     → 可能原因：曝光太长 / USB 带宽不足 / CPU 负载高")
elif fps >= 10:
    print(f"  🔴 帧率明显偏低（{fps:.1f}fps）")
    print(f"     → 每帧 {1000/fps:.0f}ms，比 30fps 慢 {(1000/fps)/33:.1f} 倍")
    print("     → ★ 这就是'卡'的主因")
else:
    print(f"  🔴🔴 帧率严重不足（{fps:.1f}fps）")
    print("     → 先解决这个问题，调参没意义")

if arr.max() > 100:
    print(f"\n  ⚠️ 有 {int((arr > 100).sum())} 次卡顿超过 100ms（最长 {arr.max():.0f}ms）")

print()
print("=" * 60)
print("参考：如果帧率正常，延迟链条是")
print("=" * 60)
print("  相机曝光+读出  33 ms")
print("  视觉处理       ~10 ms")
print("  串口传输       1.5 ms")
print("  EMA(ALPHA)     ~2 帧 ≈ 66 ms")
print("  ─────────────────────")
print("  总计           ~110 ms")
