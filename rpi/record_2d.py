"""
걸으면서 2D 측정값 녹화 — 라즈베리파이에서 실행

  python rpi/record_2d.py --name walk01
  (걷기 시작 → 다 걸었으면 Ctrl + C)

파이는 측정값을 시간과 함께 저장만 하고, 지도는 노트북에서 만듦 (laptop/slam2d.py)

들고 다닐 때 요령
  - 라이다를 가슴 높이에서 최대한 수평으로
  - 천천히 걷기 (보통 걸음의 절반 정도), 방향 바꿀 때는 더 천천히
  - 시작할 때 3초 정도 가만히 서 있다가 출발
  - 가능하면 출발한 자리로 돌아와서 끝내기 (지도가 얼마나 틀어졌는지 확인 가능)

저장 형식 (data/walk01.csv): scan, t_s, theta_deg, dist_mm, quality
  scan = 라이다 몇 번째 바퀴인지, t_s = 녹화 시작 후 시간(초)
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from chungmi import load_config  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description="걸으면서 2D 측정값 녹화")
    ap.add_argument("--name", default=None, help="파일 이름 (기본: walk_시분초)")
    ap.add_argument("--config", default=None)
    a = ap.parse_args()

    cfg = load_config(a.config)
    lid = cfg["lidar"]
    out_dir = cfg["output"]["dir"]
    os.makedirs(out_dir, exist_ok=True)
    name = a.name or time.strftime("walk_%H%M%S")
    path = os.path.join(out_dir, name + ".csv")
    if os.path.exists(path):
        path = os.path.join(out_dir, f"{name}_{time.strftime('%H%M%S')}.csv")
        print(f"⚠ {name}.csv 가 이미 있어서 이번 녹화는 {os.path.basename(path)} 로 저장해요 (노트북으로 가져올 때 이 이름!)")

    from rplidar import RPLidar, RPLidarException  # 라즈베리파이에서만 필요

    class SafeLidar(RPLidar):
        """데이터가 2초 넘게 안 오면 멈춰 있지 말고 오류를 내서 다시 시작하게 함
        (원래 라이브러리는 선이 잠깐 빠지면 영원히 기다림)"""
        def _read_response(self, dsize):
            t_wait = time.monotonic()
            while self._serial.inWaiting() < dsize:
                if time.monotonic() - t_wait > 2.0:
                    raise RPLidarException("2초 동안 데이터 없음")
                time.sleep(0.001)
            return self._serial.read(dsize)

    lidar = SafeLidar(lid["port"], baudrate=lid["baudrate"])
    print("라이다:", lidar.get_info(), "| 상태:", lidar.get_health())
    lidar.start_motor()
    time.sleep(2.0)  # 회전 속도 안정화

    n_scans = n_pts = 0
    t0 = time.monotonic()
    last_report = t0
    print(f"녹화 시작 → {path}\n  3초 가만히 있다가 걷기 시작. 끝내려면 Ctrl + C")
    with open(path, "w", encoding="utf-8", buffering=1 << 20) as f:
        f.write("scan,t_s,theta_deg,dist_mm,quality\n")
        n_recover = 0
        try:
            while True:
                try:
                    for i, scan in enumerate(lidar.iter_scans(max_buf_meas=3000)):
                        if i == 0:
                            continue  # 시작 직후 바퀴는 중간부터 잘려 있음
                        t = time.monotonic() - t0
                        lines = [f"{n_scans},{t:.3f},{ang:.2f},{dist:.1f},{q}\n"
                                 for q, ang, dist in scan if dist > 0 and q > 0]
                        f.writelines(lines)
                        n_scans += 1
                        n_pts += len(lines)
                        now = time.monotonic()
                        if now - last_report >= 5:
                            print(f"  {t:5.0f}초 | {n_scans}바퀴 ({n_scans / t:.1f}바퀴/초) | 바퀴당 점 {len(lines)}개")
                            last_report = now
                except Exception as e:  # 선이 흔들려 데이터가 깨지거나 끊긴 경우 → 다시 시작
                    n_recover += 1
                    print(f"  ⚠ 라이다 데이터 끊김 ({e}) → 다시 시작 [{n_recover}번째]."
                          " 자주 나오면 라이다 USB 선/커넥터를 고정하세요")
                    if n_recover > 30:
                        print("  너무 자주 끊겨서 녹화를 멈춤")
                        break
                    try:
                        lidar.stop()
                        lidar.clean_input()
                        lidar.start_motor()
                    except Exception:
                        time.sleep(0.5)
                    time.sleep(1.0)
        except KeyboardInterrupt:
            pass
        finally:
            try:
                lidar.stop()
                lidar.stop_motor()
                lidar.disconnect()
            except Exception as e:
                print("라이다 종료 중 오류:", e)

    dur = time.monotonic() - t0
    print(f"\n저장: {path} | {dur:.0f}초, {n_scans}바퀴, 점 {n_pts}개")
    print("노트북에서: python laptop/slam2d.py " + path.replace(os.sep, "/"))


if __name__ == "__main__":
    main()
