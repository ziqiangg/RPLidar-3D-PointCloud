"""
한 위치(스테이션)에서 3D 스캔 1회 — 라즈베리파이에서 실행

  python rpi/scan_station.py --position 1

순서: 기울기 start_deg → end_deg 까지 step_deg 씩 모터를 돌리면서
      각 기울기에서 라이다 여러 바퀴를 찍어 한 장(slice)으로 합치고,
      3D 좌표로 바꿔서 data/pos01.csv 로 저장. 끝나면 시작 각도로 복귀.

스캔 전 확인
  1) 장치를 시작 각도(보통 수평)에 맞춰두기 (리밋 스위치가 없어서 켤 때 위치가 기준)
  2) 측정 중에는 장치 주변에서 비켜 있기 (사람도 점으로 찍힘)

원본: ziqiangg/RPLidar-3D-PointCloud 의 robust_3d_scan_module.py
      (서보·MQTT·카메라·AI 부분을 빼고, 스테퍼 + CSV 저장으로 바꿈)
"""
import argparse
import os
import statistics
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from chungmi import load_config  # noqa: E402
from chungmi.csvio import write_rows  # noqa: E402
from chungmi.geometry import to_xyz  # noqa: E402


def capture_slice(lidar, cfg):
    """현재 기울기에서 여러 바퀴 측정 → 각도 구간(bin)마다 거리 중앙값 1개.
    반환: [(quality, theta_deg, dist_mm), ...]"""
    n_scans = int(cfg["scans_per_slice"])
    skip = int(cfg.get("skip_first", 1))
    bin_deg = float(cfg["bin_deg"])
    lo, hi = cfg["min_dist_mm"], cfg["max_dist_mm"]

    bins_d, bins_q = {}, {}
    for i, scan in enumerate(lidar.iter_scans(max_buf_meas=3000)):
        if i < skip:
            continue  # 측정 시작 직후 바퀴는 중간부터 잘려 있음
        for q, ang, dist in scan:
            if q == 0 or dist < lo or dist > hi:
                continue
            k = int((ang % 360.0) / bin_deg)
            bins_d.setdefault(k, []).append(dist)
            bins_q[k] = max(bins_q.get(k, 0), q)
        if i + 1 - skip >= n_scans:
            break

    # 다음 기울기로 모터를 돌리는 동안 측정을 멈춤 (움직이는 중 데이터가 섞이지 않게)
    lidar.stop()
    return [(bins_q[k], (k + 0.5) * bin_deg, statistics.median(d)) for k, d in sorted(bins_d.items())]


def sweep_angles(sw):
    start, end, step = float(sw["start_deg"]), float(sw["end_deg"]), float(sw["step_deg"])
    n = int(round((end - start) / step)) + 1
    return [round(start + i * step, 3) for i in range(n)]


def out_path(out_dir, position, partial=False):
    os.makedirs(out_dir, exist_ok=True)
    base = f"pos{position:02d}" + ("_partial" if partial else "")
    path = os.path.join(out_dir, base + ".csv")
    if os.path.exists(path):  # 이전 측정 덮어쓰지 않기
        path = os.path.join(out_dir, f"{base}_{time.strftime('%H%M%S')}.csv")
    return path


def main():
    ap = argparse.ArgumentParser(description="한 위치에서 3D 스캔")
    ap.add_argument("--position", type=int, required=True, help="측정 위치 번호 (1, 2, 3 ...)")
    ap.add_argument("--config", default=None)
    ap.add_argument("--sweep", type=float, nargs=3, metavar=("START", "END", "STEP"),
                    help="config의 기울기 범위 대신 사용. 예: --sweep 0 0 1 (기울기 0°에서 한 장만)")
    a = ap.parse_args()

    cfg = load_config(a.config)
    if a.sweep:
        cfg["sweep"].update(start_deg=a.sweep[0], end_deg=a.sweep[1], step_deg=a.sweep[2] or 1)
    sw, geo, lid = cfg["sweep"], cfg["geometry"], cfg["lidar"]
    angles = sweep_angles(sw)

    from rplidar import RPLidar  # 라즈베리파이에서만 필요
    from stepper import Stepper

    print(f"[위치 {a.position}] 기울기 {angles[0]}° → {angles[-1]}° ({len(angles)}장)")
    lidar = RPLidar(lid["port"], baudrate=lid["baudrate"])
    print("라이다:", lidar.get_info(), "| 상태:", lidar.get_health())
    motor = Stepper(start_deg=float(sw["start_deg"]), backlash_deg=sw.get("backlash_deg", 0),
                    **cfg["stepper"])

    rows, done = [], False
    t0 = time.time()
    try:
        lidar.start_motor()
        time.sleep(2.0)  # 라이다 회전 속도 안정화
        for i, tilt in enumerate(angles):
            motor.move_to(tilt)
            if not cfg["stepper"].get("hold_during_scan", True):
                motor.release()
            time.sleep(float(sw["settle_s"]))

            pts = capture_slice(lidar, cfg["slice"])
            if pts:
                q, th, d = (np.array(c) for c in zip(*pts))
                x, y, z = to_xyz(motor.angle, th, d, geo, lid.get("clockwise", True))
                for j in range(len(pts)):
                    rows.append([a.position, motor.angle, th[j], d[j], q[j], x[j], y[j], z[j]])
            print(f"  [{i + 1:>2}/{len(angles)}] 기울기 {motor.angle:6.2f}° | 점 {len(pts):>3}개 "
                  f"| {time.time() - t0:5.0f}초")
        done = True
    except KeyboardInterrupt:
        print("\n중단됨 — 지금까지 찍은 것만 저장")
    finally:
        try:
            lidar.stop()
            lidar.stop_motor()
            lidar.disconnect()
        except Exception as e:  # 라이다 연결이 끊겨도 모터는 꼭 복귀시키기
            print("라이다 종료 중 오류:", e)
        print("시작 각도로 복귀 중...")
        motor.move_to(float(sw["start_deg"]), backlash=False)
        motor.close()

    if rows:
        path = out_path(cfg["output"]["dir"], a.position, partial=not done)
        write_rows(path, rows)
        print(f"저장: {path} (점 {len(rows)}개)")
        print(f"노트북으로 가져오기: scp <사용자>@<파이IP>:~/{os.path.basename(os.getcwd())}/{path} .")
    else:
        print("저장할 점이 없음 — 라이다 연결/전원을 확인하세요")


if __name__ == "__main__":
    main()
