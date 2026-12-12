"""
2D 평면도로 빠르게 확인 (노트북) — "제대로 찍혔나?" 현장 점검용

  python laptop/view2d.py data/pos01.csv            # 기울기 0° 한 장
  python laptop/view2d.py data/pos01.csv --tilt 30  # 기울기 30°에 가장 가까운 한 장
  python laptop/view2d.py scan.txt                  # ultra_simple 출력 저장 파일도 가능

ultra_simple 출력을 파일로 남기는 법 (라즈베리파이):
  ./output/Linux/Release/ultra_simple --channel --serial /dev/ttyUSB0 115200 | tee scan.txt
"""
import argparse
import os
import re
import sys

import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from chungmi import csvio  # noqa: E402

# ultra_simple 한 줄 예: "S  theta: 322.31 Dist: 00167.00 Q: 47"
ULTRA = re.compile(r"^\s*S?\s*theta:\s*([\d.]+)\s+Dist:\s*([\d.]+)\s+Q:\s*(\d+)")


def load_ultra_simple(path):
    th, d, q = [], [], []
    with open(path, encoding="utf-8", errors="ignore") as f:
        for line in f:
            m = ULTRA.match(line)
            if m and float(m.group(2)) > 0 and int(m.group(3)) > 0:
                th.append(float(m.group(1)))
                d.append(float(m.group(2)))
                q.append(int(m.group(3)))
    return np.array(th), np.array(d), np.array(q)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("file")
    ap.add_argument("--tilt", type=float, default=0.0, help="볼 기울기 각도 (CSV일 때)")
    a = ap.parse_args()

    with open(a.file, encoding="utf-8", errors="ignore") as f:
        is_csv = f.readline().startswith("position,")

    if is_csv:
        c = csvio.read(a.file)
        tilts = np.unique(c["tilt_deg"])
        tilt = tilts[np.argmin(np.abs(tilts - a.tilt))]
        sel = c["tilt_deg"] == tilt
        th, d, q = c["theta_deg"][sel], c["dist_mm"][sel], c["quality"][sel]
        title = f"{os.path.basename(a.file)} | tilt {tilt:.1f}°"
    else:
        th, d, q = load_ultra_simple(a.file)
        title = f"{os.path.basename(a.file)} | ultra_simple"
    if len(d) == 0:
        sys.exit("유효한 점이 없음 — 파일 내용을 확인하세요")

    # 위에서 내려다본 모습 (라이다는 시계방향 각도 → 왼쪽이 +y 가 되도록 부호 반전)
    t = np.radians(th)
    x, y = d * np.cos(t), -d * np.sin(t)

    fig, ax = plt.subplots(figsize=(7, 7))
    sc = ax.scatter(x, y, c=q, s=3, cmap="viridis")
    ax.plot(0, 0, "r^", ms=10, label="LiDAR (0° = +x)")
    ax.set_aspect("equal")
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")
    ax.set_title(f"{title} | {len(d)} points")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper right")
    fig.colorbar(sc, ax=ax, label="quality")
    plt.show()


if __name__ == "__main__":
    main()
