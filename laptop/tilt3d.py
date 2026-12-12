"""
2D 지도(경로) + 높이 + 기울기 → 3D 포인트클라우드와 돌려 보는 3D 뷰어 (노트북)

  # 기본: 기울인 녹화 + 같은 코스를 수평으로 걸은 녹화의 경로
  python laptop/tilt3d.py data/walk11.csv --poses data/walk10_traj.csv --height 2.0 --tilt 34

  # 기울기를 모르면: 높이만 주면 "앞쪽 빔이 닿은 곳 = 바닥"으로 기울기를 계산
  python laptop/tilt3d.py data/walk11.csv --poses data/walk10_traj.csv --height 2.0

  # 나중에 핸드폰을 같이 붙여서 찍었다면: 바퀴마다 기울기를 핸드폰 값으로 (실험용)
  python laptop/tilt3d.py data/walk12.csv --poses data/walk12h_traj.csv --height 2.0 --phone data/phone12.csv

결과 (기울인 녹화 이름 기준)
  walk11_3d.html  브라우저에서 손가락/마우스로 돌려 보는 3D (파일 하나, 그대로 보내거나 저장소 docs/3d/에 올리면 됨)
  walk11_3d.ply   3D 점 파일 (Open3D, MeshLab, CloudCompare 등에서 열림)
  walk11_3d.png   위·옆에서 본 그림

원리
  기울인 라이다 한 바퀴 = 공간을 비스듬히 자른 단면 한 장.
  그 순간의 위치(2D 지도의 경로)와 높이·기울기를 알면 단면을 제자리에 세울 수 있고, 쌓으면 3D가 됨.

위치 맞추기 (--align)
  stretch : 위치를 "다른" 녹화에서 빌려올 때. 두 녹화가 같은 코스를 같은 속도로 걸었다고 보고 전체 시간을 비율로 맞춤
  time    : 위치가 "같은 순간" 기록일 때 (나중에 수평 라이다를 하나 더 달았을 때). 녹화 시각 그대로 맞춤

좌표 약속
  --down : 아래로 숙인 쪽의 라이다 각도. 0 = 라이다 0° 방향(본체 삼각형 표시)을 숙임
  지도 +x = 수평 녹화를 시작할 때 라이다 0° 방향
"""
import argparse
import base64
import os
import sys

import matplotlib
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from slam2d import load_walk  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))


# ---------------------------------------------------------------- 기울기 정하기
def median_range(scans, center, min_r):
    th = np.concatenate([s[1] for s in scans]) % 360
    d = np.concatenate([s[2] for s in scans]) / 1000.0
    m = (np.abs(((th - center + 180) % 360) - 180) < 5) & (d >= min_r)
    return float(np.median(d[m])) if m.any() else np.nan


def load_phone_tilt(path, col, offset, zero):
    """phyphox 등에서 내보낸 CSV → (시간, 기울기°). 첫 열 = 시간(초), col = 기울기 열 이름 일부"""
    import csv
    with open(path, encoding="utf-8-sig") as f:
        rows = list(csv.reader(f))
    head = [h.strip() for h in rows[0]]
    if col:
        j = next((i for i, h in enumerate(head) if col.lower() in h.lower()), None)
    else:
        j = next((i for i, h in enumerate(head) if any(k in h.lower() for k in ("tilt", "incl", "pitch", "기울"))), None)
    if j is None:
        sys.exit(f"핸드폰 파일에서 기울기 열을 못 찾음. 열 목록: {head} → --phone-col 로 지정하세요")
    data = np.array([[float(r[0]), float(r[j])] for r in rows[1:] if len(r) > j and r[0] and r[j]])
    print(f"핸드폰 기울기: '{head[j]}' 열, {len(data)}개 값, {data[:, 1].min():.0f}~{data[:, 1].max():.0f}°")
    return data[:, 0] + offset, np.abs(data[:, 1] - zero)


def floor_distance(scans, down, min_r, half=40):
    """숙인 쪽 빔이 닿은 평면(바닥)까지의 수직 거리 (스캔 평면 안에서).
    바닥은 스캔 평면에서 직선으로 보이니까, ±half° 안의 점들로 r·cos(각도)의 중앙값을 씀 (정면 한 방향만 보는 것보다 안정적)"""
    vals = []
    for _, th, d in scans:
        a = ((th - down + 180) % 360) - 180
        m = (np.abs(a) < half) & (d / 1000.0 >= min_r)
        if m.sum() >= 10:
            vals.append(np.median(d[m] / 1000.0 * np.cos(np.radians(a[m]))))
    return float(np.median(vals)) if vals else np.nan


# ---------------------------------------------------------------- 3D 만들기
def build_cloud(scans, poses, a, tilt_of):
    tp, px, py = poses[:, 1], poses[:, 2], poses[:, 3]
    pyaw = np.unwrap(np.radians(poses[:, 4]))
    t0, t1 = scans[0][0], scans[-1][0]
    out = []
    for t, th, d in scans:
        if a.align == "stretch":
            tq = tp[0] + (t - t0) / max(t1 - t0, 1e-6) * (tp[-1] - tp[0])
        else:
            tq = t
            if tq < tp[0] or tq > tp[-1]:
                continue
        x0, y0, yaw = np.interp(tq, tp, px), np.interp(tq, tp, py), np.interp(tq, tp, pyaw)
        phi = np.radians(tilt_of(t))

        r = d / 1000.0
        k = (r >= a.min_range) & (r <= a.max_range)
        ang = -np.radians(th[k] - a.down)          # 숙인 방향 기준, 반시계 (A1은 시계방향 각도)
        xl, yl = r[k] * np.cos(ang), r[k] * np.sin(ang)
        X, Y, Z = xl * np.cos(phi), yl, -xl * np.sin(phi)   # 숙인 방향이 아래로 phi만큼
        h = yaw - np.radians(a.down)
        c, s = np.cos(h), np.sin(h)
        out.append(np.column_stack([x0 + c * X - s * Y, y0 + s * X + c * Y, a.height + Z]))
    P = np.vstack(out)
    _, idx = np.unique(np.floor(P / a.voxel).astype(np.int64), axis=0, return_index=True)
    return P[np.sort(idx)]


# ---------------------------------------------------------------- 결과물
def b64_int16(arr_m):
    return base64.b64encode(np.round(arr_m * 100).astype(np.int16).tobytes()).decode()


def write_viewer(path, P, path_xy, map_xy, title, desc, note, max_points=40000):
    rng = np.random.default_rng(0)
    if len(P) > max_points:
        P = P[rng.choice(len(P), max_points, replace=False)]
        note += f" 화면에는 점 {max_points:,}개만 골라서 보여줘요."
    top = max(1.0, round(float(np.percentile(P[:, 2], 99)), 1))
    with open(os.path.join(HERE, "viewer_template.html"), encoding="utf-8") as f:
        html = f.read()
    rep = {"{{PTS}}": b64_int16(P), "{{PATH}}": b64_int16(path_xy[::4]),
           "{{MAP}}": b64_int16(map_xy) if map_xy is not None else "",
           "{{TOPZ}}": str(top), "{{CUTMAX}}": f"{top + 0.7:.2f}",
           "{{TITLE}}": title, "{{DESC}}": desc, "{{NOTE}}": note}
    for k, v in rep.items():
        html = html.replace(k, v)
    with open(path, "w", encoding="utf-8") as f:
        f.write(html)


def write_ply(path, P):
    with open(path, "w") as f:
        f.write(f"ply\nformat ascii 1.0\nelement vertex {len(P)}\n"
                "property float x\nproperty float y\nproperty float z\nend_header\n")
        np.savetxt(f, P, fmt="%.3f")


def write_png(path, P, poses, title):
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    top = float(np.percentile(P[:, 2], 99))
    fig, ax = plt.subplots(1, 2, figsize=(14, 6))
    m = (P[:, 2] > 0.3) & (P[:, 2] < min(1.8, top - 0.3))
    ax[0].scatter(P[m, 0], P[m, 1], s=0.5, c=P[m, 2], cmap="turbo", vmin=0, vmax=top)
    ax[0].plot(poses[:, 2], poses[:, 3], "k-", lw=1)
    ax[0].set_aspect("equal")
    ax[0].set_title("top view, height 0.3-1.8 m (walls, desks)")
    ax[1].scatter(P[:, 0], P[:, 2], s=0.3, c=P[:, 2], cmap="turbo", vmin=0, vmax=top)
    ax[1].set_aspect("equal")
    ax[1].set_title("side view (x vs height)")
    for x in ax:
        x.grid(alpha=0.3)
    fig.suptitle(title)
    fig.savefig(path, dpi=120, bbox_inches="tight")


def build_parser():
    """명령어 옵션 목록. GUI(laptop/gui.py)도 이 함수로 입력칸을 만든다."""
    ap = argparse.ArgumentParser(description="2D 지도 + 높이 + 기울기 → 3D")
    ap.add_argument("file", help="기울여서 녹화한 walk CSV")
    ap.add_argument("--poses", required=True, help="위치(경로) 파일: slam2d.py가 만든 *_traj.csv")
    ap.add_argument("--map", help="바닥에 깔 2D 지도 (기본: --poses 옆의 *_map.csv)")
    ap.add_argument("--height", type=float, default=2.0, help="바닥에서 라이다까지 높이(m)")
    ap.add_argument("--tilt", default="auto", help="숙인 각도(°). auto = 앞쪽 빔이 바닥에 닿았다고 보고 계산")
    ap.add_argument("--ceiling", type=float,
                    help="천장 높이(m)를 알면: 바닥·천장 거리로 높이와 기울기를 둘 다 계산 (--height, --tilt 무시)")
    ap.add_argument("--down", type=float, default=0.0, help="아래로 숙인 쪽의 라이다 각도(°), 기본 0")
    ap.add_argument("--align", choices=["stretch", "time"], default="stretch",
                    help="stretch = 다른 녹화의 경로를 시간 비율로 빌려옴, time = 같은 순간 기록")
    ap.add_argument("--phone", help="(선택) 핸드폰 센서 CSV — 바퀴마다 기울기를 이 값으로 (첫 열 = 시간)")
    ap.add_argument("--phone-col", help="핸드폰 CSV에서 기울기 열 이름 (일부만 써도 됨)")
    ap.add_argument("--phone-offset", type=float, default=0.0, help="핸드폰 시간 + 이 값(초) = 녹화 시간")
    ap.add_argument("--phone-zero", type=float, default=0.0, help="라이다가 수평일 때 핸드폰 기울기 값(°)")
    ap.add_argument("--min-range", type=float, default=0.3)
    ap.add_argument("--max-range", type=float, default=8.0)
    ap.add_argument("--voxel", type=float, default=0.04, help="3D 점 간격(m)")
    ap.add_argument("--show", action="store_true", help="Open3D 창으로도 띄우기")
    return ap


def main(argv=None):
    a = build_parser().parse_args(argv)

    scans = load_walk(a.file)
    poses = np.loadtxt(a.poses, delimiter=",", skiprows=1, ndmin=2)
    map_path = a.map or a.poses.replace("_traj.csv", "_map.csv")
    map_xy = np.loadtxt(map_path, delimiter=",", skiprows=1, ndmin=2) if os.path.exists(map_path) else None

    # 기울기
    r_down = floor_distance(scans, a.down, a.min_range)
    r_up = median_range(scans, a.down + 180, a.min_range)
    if a.ceiling and not a.phone:
        # 숙인 쪽 빔은 바닥, 반대쪽 빔은 천장에 닿음: (바닥 거리 + 천장 거리) × sin(기울기) = 천장 높이
        r_up_line = floor_distance(scans, a.down + 180, a.min_range)
        sphi = np.clip(a.ceiling / (r_down + r_up_line), 0.05, 1.0)
        a.tilt = str(float(np.degrees(np.arcsin(sphi))))
        a.height = round(float(r_down * sphi), 2)
        print(f"천장 {a.ceiling}m 기준: 바닥 {r_down:.2f}m + 천장 {r_up_line:.2f}m → 기울기 {float(a.tilt):.0f}°, 높이 {a.height}m")
    if a.phone:
        pt, pv = load_phone_tilt(a.phone, a.phone_col, a.phone_offset, a.phone_zero)
        tilt_of = lambda t: float(np.interp(t, pt, pv))  # noqa: E731
        tilt_txt = "핸드폰 기울기"
        tilt_mid = float(np.median(pv))
    else:
        if a.tilt == "auto":
            tilt_mid = float(np.degrees(np.arcsin(np.clip(a.height / r_down, 0.05, 1.0))))
            print(f"기울기 계산: 숙인 쪽 평면(바닥)까지 거리 {r_down:.2f}m, 높이 {a.height}m → {tilt_mid:.0f}°")
        else:
            tilt_mid = float(a.tilt)
        tilt_of = lambda t: tilt_mid  # noqa: E731
        tilt_txt = f"기울기 {tilt_mid:.0f}°"
    print(f"높이 {a.height}m, {tilt_txt}, 숙인 쪽 라이다 각도 {a.down:.0f}°, 위치 맞추기: {a.align}")
    if np.isfinite(r_up):
        print(f"확인용: 반대쪽 빔 {r_up:.2f}m → 천장 높이 약 {a.height + r_up * np.sin(np.radians(tilt_mid)):.2f}m"
              " (실제 천장과 비슷하면 높이·기울기가 맞는 것)")
    if np.isfinite(r_down) and abs(a.height / np.sin(np.radians(tilt_mid)) - r_down) > 0.5:
        print(f"  ⚠ 이 높이·기울기라면 숙인 쪽 빔이 바닥까지 {a.height / np.sin(np.radians(tilt_mid)):.1f}m여야 하는데"
              f" 실제는 {r_down:.1f}m — 값이나 --down 방향을 확인하세요")

    P = build_cloud(scans, poses, a, tilt_of)
    print(f"3D 점 {len(P):,}개 | 높이 {np.percentile(P[:, 2], 2):.2f} ~ {np.percentile(P[:, 2], 98):.2f} m")

    name = os.path.splitext(os.path.basename(a.file))[0]
    base = os.path.splitext(a.file)[0] + "_3d"
    src = os.path.basename(a.poses)
    write_ply(base + ".ply", P)
    write_png(base + ".png", P, poses, f"{name} | height {a.height} m, tilt {tilt_mid:.0f}° | poses: {src}")
    write_viewer(base + ".html", P, poses[:, 2:4], map_xy,
                 title=f"{name} 3D 스캔",
                 desc=f"높이 {a.height}m에서 {tilt_txt}로 숙여 찍은 단면을 {src}의 경로에 맞춰 쌓았어요. 색은 높이예요.",
                 note=("\"위에서 자르기\"를 내리면 천장이 사라지고 안쪽이 보여요. "
                       + ("위치를 다른 녹화에서 시간 비율로 빌려 와서 벽이 조금 번져 보일 수 있어요."
                          if a.align == "stretch" else "")))
    print(f"저장: {base}.html (브라우저로 열기), {base}.ply, {base}.png")

    if a.show:
        import open3d as o3d
        import matplotlib.pyplot as plt
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(P)
        pcd.colors = o3d.utility.Vector3dVector(plt.get_cmap("turbo")(np.clip(P[:, 2] / 2.8, 0, 1))[:, :3])
        o3d.visualization.draw_geometries([pcd, o3d.geometry.TriangleMesh.create_coordinate_frame(0.5)])


if __name__ == "__main__":
    main()
