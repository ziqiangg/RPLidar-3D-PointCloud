"""
측정값(기울기, 각도, 거리) → 3D 좌표(x, y, z) 변환

좌표계 (장치 기준, 단위 mm)
  x : 틸트 회전축 방향 (라이다 0° 방향)
  y : 기울기 0°일 때 라이다 평면에서 x에 수직인 방향 (왼쪽)
  z : 위쪽

기울기 0° = 라이다가 평평하게 누운 상태 (보통 2D 라이다처럼 수평면을 찍음)
기울기가 커질수록 스캔 평면이 x축을 중심으로 세워짐 (90° = 수직면)

참고: 원본 저장소(ziqiangg/RPLidar-3D-PointCloud)의 robust_3d_scan_module.py도
같은 방식(평면 좌표를 만든 뒤 회전축 기준으로 회전)을 씀.
"""
import numpy as np


def to_xyz(tilt_deg, theta_deg, dist_mm, geo, clockwise=True):
    """스칼라 또는 numpy 배열 모두 받음. (x, y, z) 반환."""
    tilt = np.radians(np.asarray(tilt_deg, dtype=float))
    th = np.radians(np.asarray(theta_deg, dtype=float) - geo.get("axis_yaw_deg", 0.0))
    d = np.asarray(dist_mm, dtype=float)
    sign = -1.0 if clockwise else 1.0

    # 1) 라이다 평면 안의 좌표 (+ 회전축에서 라이다 중심까지 높이)
    px = d * np.cos(th)
    py = sign * d * np.sin(th)
    pz = geo.get("lidar_height_mm", 0.0)

    # 2) x축 기준으로 기울기만큼 회전
    x = px
    y = py * np.cos(tilt) - pz * np.sin(tilt)
    z = py * np.sin(tilt) + pz * np.cos(tilt)

    # 3) 바닥 기준 높이로 올리기
    z = z + geo.get("tripod_height_mm", 0.0)
    return x, y, z


def ray_direction(tilt_deg, theta_deg, geo, clockwise=True):
    """시뮬레이션/검증용: 해당 측정 방향의 단위벡터."""
    x, y, z = to_xyz(tilt_deg, theta_deg, 1.0, {**geo, "lidar_height_mm": 0, "tripod_height_mm": 0},
                     clockwise)
    return np.array([x, y, z], dtype=float)


if __name__ == "__main__":
    # 간단 확인: 기울기 0°, 각도 0°, 거리 1000mm → (1000, 0, 0)
    print(to_xyz(0, 0, 1000, {}))
    # 기울기 90°, 시계방향 270°(=왼쪽) → 위쪽 (0, 0, 1000)
    print([round(float(v), 3) for v in to_xyz(90, 270, 1000, {})])
