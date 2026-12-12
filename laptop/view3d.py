"""
3D 포인트클라우드 보기 (노트북, Open3D)

  python laptop/view3d.py data/pos01.csv                 # 한 위치
  python laptop/view3d.py data/pos01.csv data/pos02.csv  # 여러 개 (합치기 전 상태 그대로)
  python laptop/view3d.py merged.ply                     # merge_icp.py 결과
  python laptop/view3d.py data/pos01.csv --save pos01.ply

창 조작: 왼쪽 드래그 회전 / 휠 확대 / Shift+드래그 이동 / Q 종료
색: 기본은 높이(z), --color file 이면 파일마다 다른 색
좌표축: 빨강 x(틸트 회전축), 초록 y, 파랑 z(위)  — 1칸 = 0.5m
"""
import argparse
import os
import sys

import numpy as np
import open3d as o3d

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from chungmi import csvio  # noqa: E402

FILE_COLORS = [(0.90, 0.30, 0.25), (0.20, 0.55, 0.90), (0.30, 0.75, 0.35),
               (0.95, 0.65, 0.15), (0.60, 0.40, 0.85), (0.20, 0.75, 0.75)]


def load_cloud(path):
    """CSV 또는 PLY → Open3D 포인트클라우드 (단위: m)"""
    if path.lower().endswith(".csv"):
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(csvio.xyz(csvio.read(path)) / 1000.0)
        return pcd
    return o3d.io.read_point_cloud(path)


def color_by_height(pcd):
    z = np.asarray(pcd.points)[:, 2]
    if len(z) == 0:
        return
    lo, hi = np.percentile(z, [2, 98])
    t = np.clip((z - lo) / max(hi - lo, 1e-6), 0, 1)
    rgb = np.column_stack([t, 0.25 + 0.5 * (1 - abs(2 * t - 1)), 1 - t])  # 파랑(낮음) → 빨강(높음)
    pcd.colors = o3d.utility.Vector3dVector(rgb)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    ap.add_argument("--color", choices=["height", "file"], default="height")
    ap.add_argument("--voxel", type=float, default=0.0, help="다운샘플 간격(m), 예: 0.01")
    ap.add_argument("--save", help="합친 결과를 .ply 로 저장")
    a = ap.parse_args()

    clouds = []
    for i, f in enumerate(a.files):
        pcd = load_cloud(f)
        if a.voxel > 0:
            pcd = pcd.voxel_down_sample(a.voxel)
        if a.color == "file":
            pcd.paint_uniform_color(FILE_COLORS[i % len(FILE_COLORS)])
        print(f"{f}: 점 {len(pcd.points)}개")
        clouds.append(pcd)

    total = o3d.geometry.PointCloud()
    for c in clouds:
        total += c
    if a.color == "height" and not total.has_colors():
        color_by_height(total)

    if a.save:
        o3d.io.write_point_cloud(a.save, total)
        print("저장:", a.save)

    axes = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.5)
    o3d.visualization.draw_geometries([total, axes], window_name="청미프 3D", width=1200, height=800)


if __name__ == "__main__":
    main()
