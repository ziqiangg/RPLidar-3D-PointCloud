"""
걸으면서 녹화한 2D 측정값 → 2D 지도 + 걸어간 경로 (노트북)

  python laptop/slam2d.py data/walk01.csv
  python laptop/slam2d.py data/walk01.csv --blind 135 225   # 뒤쪽(사람 몸) 각도 범위 무시
  python laptop/slam2d.py data/walk01.csv --start 4.5        # 녹화 시작 후 4.5초부터만 사용

결과 (같은 폴더)
  walk01_map.png   지도 그림 (검은 점 = 벽, 색깔 선 = 걸어간 길)
  walk01_map.csv   지도 점 (x_m, y_m)
  walk01_traj.csv  바퀴마다 위치 (scan, t_s, x_m, y_m, yaw_deg, score)

원리 (스캔 매칭 SLAM)
  1. 새 바퀴의 점들을 "지금까지 만든 지도"에 가장 잘 겹치도록 돌리고 옮겨 봄 (ICP)
  2. 제일 잘 겹친 위치 = 지금 내 위치
  3. 충분히 움직였으면 이 바퀴의 점들을 지도에 추가
  -> 지도가 위치를 알려주고, 위치가 지도를 키우는 구조
  처음 출발한 곳이 (0, 0), 처음 라이다 0° 방향이 +x

한계 (알아둘 것)
  - 특징 없이 똑같이 생긴 긴 복도에서는 앞뒤 이동을 놓치기 쉬움 (문, 기둥이 있으면 괜찮음)
  - 오래 걸으면 오차가 조금씩 쌓임 → 출발점으로 돌아오면 "시작-끝 거리"로 오차 확인 가능
  - 사람이 많이 지나가면 그 사람들도 벽처럼 찍힘
"""
import argparse
import os
import sys

import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial import cKDTree


# ---------------------------------------------------------------- 데이터
def load_walk(path):
    """walk CSV → [(t_s, theta_deg 배열, dist_mm 배열), ...] (바퀴 순서대로)"""
    data = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    if len(data) == 0:
        sys.exit("측정값이 없음 — 파일을 확인하세요")
    cut = np.flatnonzero(np.diff(data[:, 0])) + 1
    return [(s[0, 1], s[:, 2], s[:, 3]) for s in np.split(data, cut)]


def voxel(pts, size):
    """size(m) 칸마다 점 1개 (평균)로 줄이기"""
    if len(pts) == 0:
        return pts
    _, inv, cnt = np.unique(np.floor(pts / size).astype(np.int64), axis=0,
                            return_inverse=True, return_counts=True)
    inv = inv.ravel()
    out = np.zeros((len(cnt), 2))
    np.add.at(out, inv, pts)
    return out / cnt[:, None]


def add_to_map(map_pts, new, size):
    """새 점은 지도에서 아직 빈 칸에만 추가 (이미 있는 지도 점은 움직이지 않게)"""
    both = np.vstack([map_pts, new])
    _, first = np.unique(np.floor(both / size).astype(np.int64), axis=0, return_index=True)
    first = np.sort(first)
    return both[first]


def scan_to_points(th_deg, d_mm, a, v_local=(0.0, 0.0), omega=0.0, T=0.0):
    """라이다 기준 좌표 (m). A1은 시계방향 각도라 y 부호를 뒤집어 반시계(수학 좌표)로 맞춤

    움직임 보정: 한 바퀴(약 0.18초) 도는 동안에도 사람은 걷고 몸을 돌림.
    점마다 찍힌 시각이 다르니까, 모든 점을 "바퀴가 끝난 순간" 기준으로 옮겨줌.
    (v_local: 라이다 기준 이동 속도 m/s, omega: 회전 속도 rad/s, T: 한 바퀴 시간 s)
    """
    d = d_mm / 1000.0
    tau = np.arange(len(d)) / max(len(d), 1)  # 바퀴 안에서 측정 순서 (0=처음, 1=끝)
    keep = (d >= a.min_range) & (d <= a.max_range)
    if a.blind:
        lo, hi = a.blind
        th = th_deg % 360
        in_blind = (th >= lo) & (th <= hi) if lo <= hi else (th >= lo) | (th <= hi)
        keep &= ~in_blind
    if a.edge_filter and keep.sum() > 10:
        # 물체 가장자리에서 빔이 반쯤 걸리면 앞 물체와 뒤 벽 "사이"의 엉뚱한 거리가 나옴 (꼬리처럼 찍힘)
        # 양옆 각도의 거리와 둘 다 크게 다른 외톨이 점은 버림
        idx = np.flatnonzero(keep)
        o = idx[np.argsort(th_deg[idx] % 360)]
        dd = d[o]
        prev, nxt = np.roll(dd, 1), np.roll(dd, -1)
        tol = np.maximum(0.10, 0.05 * dd)
        lonely = (np.abs(dd - prev) > tol) & (np.abs(dd - nxt) > tol)
        keep[o[lonely]] = False
    t = np.radians(th_deg[keep])
    pts = np.column_stack([d[keep] * np.cos(t), -d[keep] * np.sin(t)])
    if T > 0:
        s = (1.0 - tau[keep]) * T                   # 이 점을 찍은 뒤 바퀴 끝까지 남은 시간
        pts = pts - np.outer(s, v_local)            # 그동안 앞으로 간 만큼 빼고
        ang = -omega * s                            # 그동안 돈 만큼 반대로 돌림
        c, sn = np.cos(ang), np.sin(ang)
        pts = np.column_stack([c * pts[:, 0] - sn * pts[:, 1], sn * pts[:, 0] + c * pts[:, 1]])
    return voxel(pts, a.voxel)


# ---------------------------------------------------------------- 기하
def transform(pts, pose):
    x, y, yaw = pose
    c, s = np.cos(yaw), np.sin(yaw)
    return pts @ np.array([[c, s], [-s, c]]) + (x, y)


def best_rigid(A, B):
    """A를 B에 가장 잘 겹치게 하는 회전 R, 이동 t (최소제곱, 2D)"""
    ca, cb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[1] *= -1
        R = Vt.T @ U.T
    return R, cb - R @ ca


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def map_normals(map_pts, tree, k=8):
    """지도 점마다 벽 방향에 수직인 방향(법선). 주변 k개 점의 퍼진 방향으로 계산"""
    _, nn = tree.query(map_pts, k=min(k, len(map_pts)))
    nb = map_pts[nn] - map_pts[nn].mean(1, keepdims=True)
    cov = np.einsum("nki,nkj->nij", nb, nb)
    _, vec = np.linalg.eigh(cov)
    return vec[:, :, 0]  # 가장 덜 퍼진 방향 = 벽에 수직


def icp(src, m, init, iters=25, thr0=0.6, thr1=0.12):
    """src(라이다 기준 점)를 지도에 맞추는 위치(x, y, yaw) 찾기. 반환: (위치, 일치율)

    점-선 ICP: 점을 "지도 점"이 아니라 "벽 면"에 붙임. 그래서 긴 벽을 따라 움직일 때
    벽 방향으로 끌려가지 않고, 그 방향은 예측(직전 속도)을 그대로 따름.
    """
    tree, map_pts, normals = m
    pose = np.array(init, dtype=float)
    for k in range(iters):
        thr = thr0 * (thr1 / thr0) ** (k / (iters - 1))  # 짝 찾는 거리를 점점 좁힘
        P = transform(src, pose)
        dist, idx = tree.query(P, distance_upper_bound=thr)
        ok = np.isfinite(dist)
        if ok.sum() < 15:
            break
        p, q, n = P[ok], map_pts[idx[ok]], normals[idx[ok]]
        r = np.einsum("ij,ij->i", n, p - q)  # 벽 면까지 거리
        J = np.column_stack([n[:, 0], n[:, 1], n[:, 0] * -(p[:, 1] - pose[1]) + n[:, 1] * (p[:, 0] - pose[0])])
        H = J.T @ J + 0.01 * len(r) * np.eye(3)  # 정보가 없는 방향은 예측값 유지
        dx, dy, dth = np.linalg.solve(H, -J.T @ r)
        pose = np.array([pose[0] + dx, pose[1] + dy, wrap(pose[2] + dth)])
        if k > iters // 2 and np.hypot(dx, dy) < 1e-4 and abs(dth) < 1e-4:
            break
    dist, _ = tree.query(transform(src, pose), distance_upper_bound=0.10)
    return pose, float(np.isfinite(dist).mean())


# ---------------------------------------------------------------- SLAM
def run_slam(scans, a, info=None):
    """info에 리스트를 넘기면 바퀴마다 {'retry': 다시 시도했는지}를 추가 (laptop/quality.py가 씀)"""
    poses, scores, times = [], [], []
    map_pts, m = None, None
    last_key = None
    n_lost = 0

    vel = np.zeros(3)  # 최근 1초당 움직임 (x, y, yaw)
    last_t = None

    for i, (t, th, d) in enumerate(scans):
        retry = False
        if map_pts is None:  # 첫 바퀴 = 지도의 시작
            pts = scan_to_points(th, d, a)
            t_start = t
            if len(pts) < 30:
                continue  # 점이 너무 적은 바퀴는 건너뜀
            pose, score = np.zeros(3), 1.0
        else:
            dt = float(np.clip(t - last_t, 0.05, 1.0))
            c, sn = np.cos(poses[-1][2]), np.sin(poses[-1][2])
            v_local = (c * vel[0] + sn * vel[1], -sn * vel[0] + c * vel[1])
            pts = scan_to_points(th, d, a, v_local, vel[2], dt)
            if len(pts) < 30:
                continue
            max_step = a.max_speed * dt * 1.5          # 사람이 이 시간 동안 움직일 수 있는 최대 거리
            max_turn = np.radians(a.max_turn) * dt * 1.5

            def plausible(p):
                return (np.hypot(*(p[:2] - poses[-1][:2])) <= max_step
                        and abs(wrap(p[2] - poses[-1][2])) <= max_turn)

            # 예측: 최근처럼 계속 움직였다고 가정
            guess = poses[-1] + vel * dt
            pose, score = icp(pts, m, guess)

            # 잘 안 맞았거나, 사람이 못 낼 속도로 튀었으면 방향을 바꿔 가며 다시 시도
            # (출발점은 항상 "예측 위치" — 직전 위치에서 다시 하면 제자리에 멈춘 답으로 빠지기 쉬움)
            if score < a.min_score or not plausible(pose):
                retry = True
                best, best_val = None, -np.inf
                for dy in np.radians([0, -10, 10, -20, 20, -35, 35]):
                    p2, s2 = (pose, score) if dy == 0 else icp(pts, m, guess + (0, 0, dy))
                    if not plausible(p2):
                        continue
                    val = s2 - 0.2 * np.hypot(*(p2[:2] - guess[:2]))  # 비슷하면 예측에 가까운 쪽
                    if val > best_val:
                        best, best_val = (p2, s2), val
                    if s2 >= a.min_score:
                        break
                pose, score = best if best else (guess, 0.0)  # 다 이상하면 예측 위치 사용 (지도에는 안 넣음)
            if score < a.lost_score:
                n_lost += 1

            # 속도 갱신 (튀는 값에 휘둘리지 않게 천천히 반영)
            step = pose - poses[-1]
            step[2] = wrap(step[2])
            vel = 0.5 * vel + 0.5 * step / dt
            if score < a.lost_score:
                vel *= 0.5  # 위치를 놓쳤으면 "계속 같은 속도로 간다"는 예측을 줄여서 엉뚱하게 멀리 미끄러지지 않게
        last_t = t

        poses.append(pose)
        scores.append(score)
        times.append((i, t))
        if info is not None:
            info.append({"retry": retry})

        # 충분히 움직였고 잘 맞은 바퀴만 지도에 추가
        # 처음 몇 초(가만히 서 있는 동안)는 잘 맞은 바퀴를 모두 지도에 넣어 촘촘하게 시작
        moved = last_key is None or t - t_start <= a.init_sec or (np.hypot(*(pose[:2] - last_key[:2])) > a.key_dist
                                     or abs(wrap(pose[2] - last_key[2])) > np.radians(a.key_deg))
        turning = abs(vel[2]) > np.radians(a.map_turn)  # 빨리 도는 중인 바퀴는 잔상이 생겨서 지도에 안 넣음
        if moved and score >= a.key_score and not turning:
            new = transform(pts, pose)
            map_pts = voxel(new, a.voxel) if map_pts is None else add_to_map(map_pts, new, a.voxel)
            tree = cKDTree(map_pts)
            m = (tree, map_pts, map_normals(map_pts, tree))
            last_key = pose

        if (i + 1) % 200 == 0:
            print(f"  {i + 1}/{len(scans)}바퀴 | 위치 ({pose[0]:.2f}, {pose[1]:.2f}) m | 일치율 {score * 100:.0f}%")

    return np.array(poses), np.array(scores), times, map_pts, n_lost


# ---------------------------------------------------------------- 지도 청소
def clean_map(scans, poses, times, a, cell=0.05):
    """빔이 "지나간" 칸과 "닿은" 칸을 셈. 여러 번 빔이 뚫고 지나간 칸에 찍힌 점은 잔상(가짜)으로 보고 지움.
    (물체 가장자리, 가는 다리, 지나간 사람 등이 남긴 꼬리 제거)"""
    hits, miss = {}, {}
    for (i, _), pose in zip(times, poses):
        _, th, d = scans[i]
        dm = d / 1000.0
        k = (dm >= a.min_range) & (dm <= a.max_range)
        tt = np.radians(th[k])
        dirs = np.column_stack([np.cos(tt), -np.sin(tt)])
        c, sn = np.cos(pose[2]), np.sin(pose[2])
        dirs = dirs @ np.array([[c, sn], [-sn, c]])
        ends = pose[:2] + dirs * dm[k][:, None]
        for key in map(tuple, np.floor(ends / cell).astype(np.int64)):
            hits[key] = hits.get(key, 0) + 1
        # 빔이 지나간 칸들 (끝에서 15cm 앞까지만)
        steps = np.arange(a.min_range, a.max_range, cell)
        for r, dv in zip(dm[k], dirs):
            sr = steps[steps < r - 0.15]
            if len(sr) == 0:
                continue
            for key in map(tuple, np.floor((pose[:2] + np.outer(sr, dv)) / cell).astype(np.int64)):
                miss[key] = miss.get(key, 0) + 1
    good = [kk for kk, h in hits.items() if h >= 2 and h >= 0.5 * miss.get(kk, 0)]
    return (np.array(good, dtype=float) + 0.5) * cell


# ---------------------------------------------------------------- 결과
def build_parser():
    """명령어 옵션 목록. GUI(laptop/gui.py)도 이 함수로 입력칸을 만든다."""
    ap = argparse.ArgumentParser(description="걸으면서 녹화한 측정값으로 2D 지도 만들기")
    ap.add_argument("file")
    ap.add_argument("--start", type=float, help="이 시각(초) 이전 측정은 버림 — 녹화 초반을 빼고 싶을 때")
    ap.add_argument("--end", type=float, help="이 시각(초) 이후 측정은 버림")
    ap.add_argument("--min-range", type=float, default=0.30, help="이보다 가까운 점 무시(m) — 들고 있는 사람 몸")
    ap.add_argument("--max-range", type=float, default=12.0, help="A1 최대 측정 거리(m)")
    ap.add_argument("--blind", type=float, nargs=2, metavar=("FROM", "TO"),
                    help="무시할 라이다 각도 범위(°), 예: 135 225")
    ap.add_argument("--init-sec", type=float, default=2.5, help="처음 가만히 서 있는 시간(초) — 이 동안은 모든 바퀴를 지도에 추가")
    ap.add_argument("--edge-filter", action="store_true",
                    help="물체 가장자리의 외톨이 점을 위치 계산 전에 버림 (실험용)")
    ap.add_argument("--voxel", type=float, default=0.05, help="지도 점 간격(m)")
    ap.add_argument("--key-dist", type=float, default=0.15, help="지도에 추가하는 이동 간격(m)")
    ap.add_argument("--key-deg", type=float, default=8.0, help="지도에 추가하는 회전 간격(°)")
    ap.add_argument("--min-score", type=float, default=0.55, help="이보다 낮게 맞으면 다시 시도")
    ap.add_argument("--key-score", type=float, default=0.8, help="이 이상 잘 맞은 바퀴만 지도에 추가")
    ap.add_argument("--map-turn", type=float, default=25.0, help="이보다 빨리(°/s) 도는 동안의 바퀴는 지도에 안 넣음 (회전 잔상 방지)")
    ap.add_argument("--lost-score", type=float, default=0.35, help="이보다 낮으면 '위치 놓침'으로 셈")
    ap.add_argument("--max-speed", type=float, default=1.2, help="걷는 최대 속도(m/s)")
    ap.add_argument("--max-turn", type=float, default=120.0, help="몸을 돌리는 최대 속도(°/s)")
    ap.add_argument("--no-clean", dest="clean", action="store_false",
                    help="잔상 지우기(지도 청소) 안 함")
    ap.add_argument("--no-show", action="store_true", help="그림 창 띄우지 않기")
    return ap


def main(argv=None):
    a = build_parser().parse_args(argv)

    scans = load_walk(a.file)
    if a.start is not None or a.end is not None:  # 원하는 시간 구간만 사용
        lo = a.start if a.start is not None else -np.inf
        hi = a.end if a.end is not None else np.inf
        scans = [s for s in scans if lo <= s[0] <= hi]
        print(f"  {lo}~{hi}초 구간만 사용")
    dur = scans[-1][0] - scans[0][0]
    print(f"{a.file}: {len(scans)}바퀴, {dur:.0f}초")

    all_d = np.concatenate([d for _, _, d in scans]) / 1000.0
    near = float((all_d < a.min_range).mean())
    if near > 0.25:
        print(f"  ⚠ 측정값의 {near * 100:.0f}%가 {a.min_range}m보다 가까워서 버려짐 — 라이다 바로 옆에 물체나 몸이 있음")

    poses, scores, times, map_pts, n_lost = run_slam(scans, a)
    if map_pts is None:
        sys.exit("지도를 만들지 못함 — 점이 너무 적음")

    # 걸은 거리: 바퀴마다의 작은 떨림까지 더하지 않게 1초 간격으로 계산
    tt = np.array([t for _, t in times])
    idx = np.searchsorted(tt, np.arange(tt[0], tt[-1], 1.0))
    walked = np.hypot(*np.diff(poses[np.r_[idx, len(poses) - 1], :2], axis=0).T).sum()
    gap = np.hypot(*(poses[-1, :2] - poses[0, :2]))
    print(f"걸은 거리 {walked:.1f} m | 시작-끝 거리 {gap:.2f} m | 평균 일치율 {scores.mean() * 100:.0f}%"
          f" | 위치 놓친 바퀴 {n_lost}개")
    if n_lost > 0.05 * len(poses):
        print("  ⚠ 위치를 놓친 바퀴가 많음 — 더 천천히 걷거나, --blind 로 몸에 가린 방향을 빼보기")

    if a.clean:
        print("  지도 청소 중 (잔상 지우기)...")
        n0 = len(map_pts)
        map_pts = clean_map(scans, poses, times, a)
        print(f"  지도 점 {n0}개 → {len(map_pts)}개")

    base = os.path.splitext(a.file)[0]
    np.savetxt(base + "_map.csv", map_pts, delimiter=",", header="x_m,y_m", comments="", fmt="%.3f")
    traj = np.column_stack([[s for s, _ in times], [t for _, t in times],
                            poses[:, 0], poses[:, 1], np.degrees(poses[:, 2]), scores])
    np.savetxt(base + "_traj.csv", traj, delimiter=",", header="scan,t_s,x_m,y_m,yaw_deg,score",
               comments="", fmt=["%d", "%.3f", "%.3f", "%.3f", "%.2f", "%.3f"])

    fig, ax = plt.subplots(figsize=(9, 9))
    ax.scatter(map_pts[:, 0], map_pts[:, 1], s=1, c="black", label="map (walls)")
    sc = ax.scatter(poses[:, 0], poses[:, 1], s=3, c=[t for _, t in times], cmap="viridis")
    ax.plot(*poses[0, :2], "go", ms=10, label="start")
    ax.plot(*poses[-1, :2], "rs", ms=9, label="end")
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title(f"{os.path.basename(base)} | walked {walked:.1f} m | start-end gap {gap:.2f} m")
    ax.legend(loc="upper right")
    fig.colorbar(sc, ax=ax, label="time (s)", shrink=0.7)
    fig.savefig(base + "_map.png", dpi=150, bbox_inches="tight")
    print(f"저장: {base}_map.png, {base}_map.csv, {base}_traj.csv")
    if not a.no_show:
        plt.show()


if __name__ == "__main__":
    main()
