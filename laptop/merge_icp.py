"""
여러 위치에서 찍은 스캔을 ICP로 이어 붙이기 (노트북, Open3D)

  python laptop/merge_icp.py data/pos01.csv data/pos02.csv data/pos03.csv
  python laptop/merge_icp.py data/pos0*.csv --init init_pose.yaml

- 첫 번째 파일(pos01)이 기준. 나머지를 차례로 "지금까지 합친 것"에 맞춰 붙임
- ICP는 처음 위치가 대충이라도 맞아야 잘 붙음 → 장치를 옮길 때
  줄자로 이동 거리, 대략 돌린 각도를 재서 init_pose.yaml 에 적어두면 성공률이 확 올라감
  (형식은 docs/init_pose_example.yaml 참고)

결과: merged.ply (합친 3D), merged_transforms.yaml (각 위치를 얼마나 옮겼는지)
"""
import argparse
import os
import sys

import numpy as np
import open3d as o3d
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from view3d import load_cloud  # noqa: E402

# 거칠게 → 정밀하게 (다운샘플 간격 m, 짝 찾는 최대 거리 m)
STAGES = [(0.10, 0.50), (0.05, 0.20), (0.03, 0.08)]


def pose_matrix(dx=0.0, dy=0.0, dz=0.0, yaw=0.0):
    """줄자로 잰 이동(m)과 회전(도, 위에서 볼 때 반시계 +) → 4x4 변환행렬"""
    c, s = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
    T = np.eye(4)
    T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    T[:3, 3] = [dx, dy, dz]
    return T


def prep(pcd, voxel):
    p = pcd.voxel_down_sample(voxel)
    p.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=voxel * 3, max_nn=30))
    return p


def icp(source, target, init):
    T = init
    for voxel, max_dist in STAGES:
        s, t = prep(source, voxel), prep(target, voxel)
        r = o3d.pipelines.registration.registration_icp(
            s, t, max_dist, T,
            o3d.pipelines.registration.TransformationEstimationPointToPlane(),
            o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=60))
        T = r.transformation
    return T, r.fitness, r.inlier_rmse


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+", help="위치 순서대로 (첫 번째가 기준)")
    ap.add_argument("--init", help="위치별 대략 이동량 yaml")
    ap.add_argument("--out", default="merged.ply")
    ap.add_argument("--voxel", type=float, default=0.01, help="결과 저장 시 점 간격(m)")
    a = ap.parse_args()

    init = {}
    if a.init:
        with open(a.init, encoding="utf-8") as f:
            init = yaml.safe_load(f) or {}

    clouds = []
    for f in a.files:
        pcd = load_cloud(f)
        pcd, _ = pcd.remove_statistical_outlier(nb_neighbors=12, std_ratio=2.0)  # 튀는 점 제거
        clouds.append(pcd)
        print(f"{f}: 점 {len(pcd.points)}개")

    merged = o3d.geometry.PointCloud(clouds[0])
    transforms = {os.path.splitext(os.path.basename(a.files[0]))[0]: np.eye(4).tolist()}

    for f, pcd in zip(a.files[1:], clouds[1:]):
        name = os.path.splitext(os.path.basename(f))[0]
        T0 = pose_matrix(**init.get(name, {}))
        T, fitness, rmse = icp(pcd, merged, T0)
        moved = np.linalg.norm(T[:3, 3])
        yaw = np.degrees(np.arctan2(T[1, 0], T[0, 0]))
        flag = "" if fitness >= 0.3 else "  ⚠ 겹치는 부분이 적음 — init_pose를 넣거나 위치 간격을 줄여보기"
        print(f"{name}: 일치율 {fitness * 100:.0f}% | 오차 {rmse * 1000:.0f}mm | "
              f"이동 {moved:.2f}m, 회전 {yaw:.0f}°{flag}")
        merged += o3d.geometry.PointCloud(pcd).transform(T)
        merged = merged.voxel_down_sample(a.voxel)
        transforms[name] = T.tolist()

    o3d.io.write_point_cloud(a.out, merged)
    tf_path = os.path.splitext(a.out)[0] + "_transforms.yaml"
    with open(tf_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(transforms, f)
    print(f"저장: {a.out} (점 {len(merged.points)}개), {tf_path}")
    print(f"보기: python laptop/view3d.py {a.out}")


if __name__ == "__main__":
    main()
