# 청미프 — 핸드헬드 LiDAR 매핑

**RPLIDAR A1** + **라즈베리파이 5**로 실내 공간 지도를 만드는 프로젝트. 두 가지 방식이 있어요.

> **처음 해보는 사람은 → [걸으면서 2D 지도 만들기 — 실행 단계](docs/RUN_2D.md)부터 보세요.**
> 노트북에서 명령어 없이 하려면 저장소 폴더의 **`run_gui.bat`**을 더블클릭하세요.
> 다음에 할 일 (순서대로): [docs/TODO.md](docs/TODO.md)
> 설계서(Claude Code용): 1단계 [통합 GUI](docs/GUI_DESIGN.md) · 2단계 [실시간 확인 + AI 품질 검사](docs/STAGE2_REALTIME_AI.md)
> 실제 관측 데이터는 [recordings/](recordings/README.md), 문제와 해결 기록은 [시행착오 기록](docs/LOG.md), 첫 3D 결과는 [3D 뷰어 (돌려 보기)](https://raw.githack.com/kimdduramy/rplidar-3d-pointcloud/main/docs/3d/walk11.html)에 있어요.

| 방식 | 하는 일 | 상태 |
|---|---|---|
| **① 걸으면서 2D 지도** (지금 목표) | 라이다를 들고 걸으면 지나간 곳의 평면 지도 + 걸어간 경로 | 코드 완성, 가상 건물에서 시험 |
| ② 멈춰서 3D 스캔 | 삼각대에서 스테퍼 모터로 라이다를 0°→90° 기울이며 찍고, 여러 위치를 ICP로 합침 | 코드 완성, 가상 방에서 시험 |

- 라즈베리파이: 측정만 → CSV 저장
- 노트북: 지도 만들기, 보기, 합치기

> 이 저장소는 [ziqiangg/RPLidar-3D-PointCloud](https://github.com/ziqiangg/RPLidar-3D-PointCloud)를 포크해서
> 우리 장비에 맞게 새로 정리한 버전이에요. "모터로 한 각도씩 돌리며 한 장씩 찍어 3D로 쌓는" 구조와
> 여러 바퀴의 중앙값으로 한 장을 만드는 방법은 원본의 `robust_3d_scan_module.py`를 참고했어요.
> 원본의 서보+Pico, MQTT 통신, 웹캠 파노라마, AI 분류(RandLA-Net)는 뺐어요.

## 폴더 구성

```
config.yaml            설정 (핀 번호, 기울기 범위, 장착 치수) ← 여기만 고치면 됨
run_gui.bat            [노트북] 더블클릭 → GUI (2D 지도 · 3D · 결과 보기 · 업데이트를 한 창에서)
laptop/gui.py          [노트북] GUI 본체 (slam2d.py, tilt3d.py를 실행만 함) / gui_options.py: 옵션 칸 자동 만들기
rpi/record_2d.py       [파이] ① 걸으면서 측정값 녹화 → data/walkNN.csv
laptop/slam2d.py       [노트북] ① 녹화 파일 → 2D 지도 + 경로
laptop/tilt3d.py       [노트북] 기울인 녹화 + 2D 경로 + 높이·기울기 → 3D (돌려 보는 html 뷰어, ply, png)
laptop/quality.py      [노트북] AI 품질 검사 (2단계): 바퀴마다 규칙과 AI(IsolationForest)로 이상치를 찾고 비교
rpi/scan_station.py    [파이] 한 위치에서 3D 스캔 → data/posNN.csv
rpi/test_stepper.py    [파이] 모터만 따로 시험
rpi/stepper.py         [파이] 28BYJ-48 제어
laptop/view2d.py       [노트북] 2D 평면도로 빠른 확인 (ultra_simple 출력도 가능)
laptop/view3d.py       [노트북] 3D 보기
laptop/merge_icp.py    [노트북] 여러 위치 합치기 → merged.ply
chungmi/               공용 코드 (3D 변환, CSV 읽기/쓰기)
docs/CSV_FORMAT.md     팀 공용 CSV 형식
```

## ① 걸으면서 2D 지도

> 실제로 해보면서 생긴 문제와 해결 방법은 [시행착오 기록](docs/LOG.md)에 모아요.

**파이 (처음 한 번 설치는 아래 "라즈베리파이 — 처음 한 번" 참고)**
```bash
ssh bsraspberryy@192.168.137.210
cd rplidar-3d-pointcloud && source .venv/bin/activate
python rpi/record_2d.py --name walk01
```
3초 가만히 → 천천히 걷기 → 출발점으로 돌아와서 `Ctrl + C` → `data/walk01.csv`

**노트북**
```bash
scp bsraspberryy@192.168.137.210:~/rplidar-3d-pointcloud/data/walk01.csv data/
python laptop/slam2d.py data/walk01.csv
```
→ `walk01_map.png`(지도 그림), `walk01_map.csv`(벽 점), `walk01_traj.csv`(걸어간 경로)

**들고 다니는 요령 — 결과를 크게 좌우함**
- **라이다를 머리 위로 들기 (셀카봉, 막대 등).** 가슴 앞에 들면 내 몸이 뒤쪽 약 60°를 가려요.
  가상 시험에서 몸이 가리면 복도에서 위치를 수 m씩 놓쳤고, 안 가리면 평균 10~40cm로 줄었어요.
- 수평 유지, 보통 걸음의 절반 속도, 돌 때는 더 천천히
- 출발점으로 돌아와서 끝내기 → 그림 제목의 "start-end gap"이 작을수록 지도가 정확한 것
- 머리 위가 어려우면 `--blind 150 210`처럼 몸에 가린 각도를 빼주면 조금 나아져요

**원리**: 새 바퀴의 점들을 지금까지 만든 지도에 가장 잘 겹치게 맞추면(점-선 ICP) 그게 내 위치.
위치를 알면 그 바퀴를 지도에 추가. 사람이 걷는 속도 한계(1.2 m/s, 120°/s)를 넘는 답은 버리고,
한 바퀴 도는 0.18초 동안 움직인 만큼은 보정해요.

**가상 시험 결과** (방 8×6.5m + 문이 반복되는 18m 복도, 왕복 약 54m, 손떨림·측정오차 포함)

| 조건 | 평균 위치 오차 | 최대 | 끝 위치 오차 |
|---|---|---|---|
| 몸이 뒤를 안 가림 (4회) | 10~25 cm | 0.3~0.9 m | 1~3 cm |
| 몸이 뒤 60°를 가림, 문 있는 복도 (5회) | 0.3~2.2 m | 0.9~4.0 m | 3cm~3.9m |
| 몸이 뒤 60°를 가림, 아무것도 없는 복도 (1회) | 4.2 m | 14 m | 14 m (실패) |

방 안에서는 어느 경우든 5cm 안팎으로 정확해요. 약점은 **똑같이 생긴 긴 복도**예요
(벽이 양옆에만 보이면 앞으로 몇 m 갔는지를 알기 어려움). 다음 단계로 핸드폰 센서
(자이로 = 돌아선 각도, 걸음 수 = 앞으로 간 거리)를 붙여서 보완할 예정이에요. **실제 장비로는 아직 안 돌려봤어요.**

## ② 멈춰서 3D 스캔 — 배선

| ULN2003 보드 | 라즈베리파이 5 |
|---|---|
| IN1 | GPIO17 (핀 11) |
| IN2 | GPIO18 (핀 12) |
| IN3 | GPIO27 (핀 13) |
| IN4 | GPIO22 (핀 15) |
| − (GND) | GND (핀 6) — **모터 전원 GND와도 같이 연결** |
| + (5V) | 외부 5V 권장 (18650 → 5V 승압 모듈) |

라이다는 USB로 파이에 연결 (`/dev/ttyUSB0`). 아두이노·Pico는 필요 없음.

## 라즈베리파이 — 처음 한 번

```bash
git clone https://github.com/kimdduramy/rplidar-3d-pointcloud.git
cd rplidar-3d-pointcloud
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install -r requirements_rpi.txt
```

그다음 모터 확인:

```bash
python rpi/test_stepper.py
```
- 30° 위로 기울어지면 OK. 반대로 가면 `config.yaml`의 `invert: true`
- 각도기로 재서 30°가 아니면 `steps_per_rev` 또는 `gear_ratio` 조정

## 측정할 때마다

PowerShell에서 파이 접속:
```bash
ssh bsraspberryy@192.168.137.210
cd rplidar-3d-pointcloud
source .venv/bin/activate
```

1. 장치를 **수평(0°)**에 맞춰두기 (리밋 스위치가 없어서 켤 때 위치가 기준)
2. 위치 1에서:
   ```bash
   python rpi/scan_station.py --position 1
   ```
   46장 찍고 자동으로 0°로 돌아옴 → `data/pos01.csv`
3. 장치를 옮기고 (줄자로 이동 거리 재두기) `--position 2`, `3` ...
4. 기울기 0°에서 한 장만 빠르게 찍어보기: `python rpi/scan_station.py --position 99 --sweep 0 0 1`

## 노트북

처음 한 번: 이 저장소를 받고 `pip install -r requirements_laptop.txt`

```bash
# 파이에서 파일 가져오기 (PowerShell, 저장소 폴더에서)
mkdir data
scp bsraspberryy@192.168.137.210:~/rplidar-3d-pointcloud/data/*.csv data/

python laptop/view2d.py data/pos01.csv            # 2D 확인
python laptop/view3d.py data/pos01.csv            # 3D 보기
python laptop/merge_icp.py data/pos01.csv data/pos02.csv --init init_pose.yaml
python laptop/view3d.py merged.ply
```

`init_pose.yaml`(대략 이동량)은 [docs/init_pose_example.yaml](docs/init_pose_example.yaml) 참고. 없어도 되지만 있으면 잘 붙어요.

## 실제로 재서 넣어야 하는 값 (`config.yaml`의 `geometry`)

- `lidar_height_mm`: 틸트 회전축 ↔ 라이다 회전 중심 거리
- `axis_yaw_deg`: 라이다 0° 방향(본체 삼각형 표시)과 틸트축 사이 각도. 0°를 틸트축 방향으로 맞춰 달면 0
- `tripod_height_mm`: 바닥 ↔ 틸트축 높이 (넣으면 바닥이 z=0)

## 알아둘 점

- **0°→90°만 돌리면 공간의 절반만 찍혀요.** 스캔 평면이 축을 중심으로 90° 도는 동안 "위-왼쪽"과 "아래-오른쪽" 쪽만 지나가거든요.
  모든 방향을 찍으려면 `end_deg: 180`(장치가 허락하면)으로 하거나, 같은 자리에서 장치를 180° 돌려 한 번 더 찍으면 돼요.
- 측정 중 사람이 지나가면 그대로 점으로 찍혀요.
- 이 코드는 가짜 라이다·가짜 GPIO로 만든 가상 방(8m×6.5m)에서 두 위치를 찍고 합치는 것까지 시험했어요
  (ICP 결과: 실제 이동 2.00m/30° → 계산 2.00m/29.97°). **실제 장비에서는 아직 안 돌려봤어요.**
