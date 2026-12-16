#!/usr/bin/env python3
"""颜色跟随：每次抓当前快照帧，跟踪指定颜色目标，每 150ms 输出一条车载指令。

由 drive_web.py 以子进程方式启动，stdout 每行一条 ON* 指令（ONA/ONB/ONC/OND/ONE）。
依赖系统 python3 的 Pillow + numpy（/usr/bin/python3）。
用法: follow.py [--color red]
"""
import argparse
import io
import sys
import time
import urllib.request

import numpy as np
from PIL import Image

# PIL HSV: H 0-255 对应 0-360°
RANGES = {
    "red": [(0, 12), (243, 255)],
    "green": [(70, 110)],
    "blue": [(130, 175)],
    "yellow": [(25, 45)],
}

SIZE = (160, 120)
MIN_PIXELS = 30


def snapshot(url):
    """每次只取“当前这一帧”：MJPG 流是队列式的，处理慢了会越积越多（动作滞后）。"""
    data = urllib.request.urlopen(url, timeout=3).read()
    return Image.open(io.BytesIO(data))


def detect_color(img, color):
    img = img.convert("RGB").resize(SIZE)
    hsv = np.asarray(img.convert("HSV"), dtype=np.uint8)
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    mask = (s > 90) & (v > 60)
    hue = np.zeros_like(h, dtype=bool)
    for lo, hi in RANGES[color]:
        hue |= (h >= lo) & (h <= hi)
    mask &= hue
    xs = np.nonzero(mask)[1]
    if xs.size < MIN_PIXELS:
        return None
    return {"cx": xs.mean() / SIZE[0] - 0.5, "area": xs.size / (SIZE[0] * SIZE[1])}


def decide(info):
    if info is None:
        return "ONE"
    cx, area = info["cx"], info["area"]
    if cx < -0.16:
        return "ONC"          # 目标在左 → 左转
    if cx > 0.16:
        return "OND"          # 目标在右 → 右转
    if area < 0.025:
        return "ONA"          # 目标远 → 前进
    if area > 0.18:
        return "ONB"          # 目标太近 → 后退
    return "ONE"              # 距离合适 → 停车


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--url", default="http://127.0.0.1:8080/?action=snapshot")
    parser.add_argument("--color", default="red", choices=sorted(RANGES))
    parser.add_argument("--step", type=float, default=0.15)
    args = parser.parse_args()

    detect = lambda frame: detect_color(frame, args.color)

    while True:
        try:
            frame = snapshot(args.url)
            print(decide(detect(frame)), flush=True)
        except Exception as error:  # 摄像头未启动 / 取帧失败 → 停车并重试
            print("ONE", flush=True)
            print(f"follow: {type(error).__name__}: {error}", file=sys.stderr, flush=True)
            time.sleep(0.25)
        time.sleep(args.step)


if __name__ == "__main__":
    main()
