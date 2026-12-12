"""팀 공용 CSV 형식 읽기/쓰기. 형식 설명은 docs/CSV_FORMAT.md 참고."""
import csv

import numpy as np

COLUMNS = ["position", "tilt_deg", "theta_deg", "dist_mm", "quality", "x_mm", "y_mm", "z_mm"]


def write_rows(path, rows):
    """rows: COLUMNS 순서의 리스트들"""
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(COLUMNS)
        for r in rows:
            w.writerow([r[0], f"{r[1]:.2f}", f"{r[2]:.2f}", f"{r[3]:.1f}", int(r[4]),
                        f"{r[5]:.1f}", f"{r[6]:.1f}", f"{r[7]:.1f}"])


def read(path):
    """CSV → {열 이름: numpy 배열}"""
    data = np.genfromtxt(path, delimiter=",", names=True, dtype=float, encoding="utf-8")
    data = np.atleast_1d(data)
    missing = [c for c in COLUMNS if c not in data.dtype.names]
    if missing:
        raise ValueError(f"{path}: 없는 열 {missing} — 팀 공용 CSV 형식이 맞는지 확인")
    return {c: data[c] for c in COLUMNS}


def xyz(cols):
    return np.column_stack([cols["x_mm"], cols["y_mm"], cols["z_mm"]])
