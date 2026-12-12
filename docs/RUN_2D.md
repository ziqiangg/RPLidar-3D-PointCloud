# 걸으면서 2D 지도 만들기 — 실행 단계

라이다를 들고 걸으면서 녹화하면(라즈베리파이), 노트북이 그 녹화로 2D 지도와 걸어간 경로를 만들어요.

> **GUI로 하기 (명령어 없이)**
> 녹화 파일을 노트북 `data/`(또는 `recordings/`)에 가져온 뒤, 저장소 폴더의 **`run_gui.bat`을 더블클릭**하세요.
> - **2D 지도** 탭: 녹화 파일 고르기 → [2D 지도 만들기] → 오른쪽에 지도와 "시작-끝 거리"가 보여요
> - **3D** 탭: 기울인 녹화 + 경로 파일(`_traj.csv`, 2D 탭에서 만든 것이 자동으로 채워짐) → 천장 높이 또는 높이·기울기(**수평 기준**) → [3D 만들기] → [3D 뷰어 열기]
> - **결과** 탭: 만든 파일 목록, 두 번 누르면 열림
> - 오른쪽 위 **[업데이트]**: 최신 코드 받기 (녹화 파일과 `config.yaml`은 그대로)
> - 로그 첫 줄에 실제 명령어가 나와요. 보고서에 그대로 옮기거나 PowerShell에 붙여 넣어도 같은 결과예요.
> - 창이 안 뜨면 검은 창의 안내를 읽어 보세요 (파이썬 설치 때 tcl/tk 옵션이 필요해요).
>
> 아래는 명령어로 하는 방법이에요. 라즈베리파이 녹화와 파일 가져오기(`scp`)는 지금처럼 PowerShell로 해요.

## 0. 준비물과 시작 전 확인

| 준비물 | 쓰임 |
| --- | --- |
| 라즈베리파이 5 + RPLIDAR A1 (USB 연결) | 측정, 녹화 |
| 20000mAh 보조배터리 | 걸어 다닐 때 파이 전원 |
| 노트북 (윈도우, 모바일 핫스팟 켠 상태) | 파이 접속, 지도 만들기 |
| 막대나 판 | 라이다를 머리 위로 들기 |

- `ultra_simple`이 켜져 있으면 `Ctrl + C`로 먼저 끄기. 라이다는 한 번에 한 프로그램만 쓸 수 있어요.
- `ultra_simple`(Slamtec SDK)은 라이다 연결 확인용이에요. 지도는 이 저장소 코드로 만들어요.
- 처음 설치할 때는 파이가 인터넷에 연결돼 있어야 해요. `ping -c 3 github.com`으로 확인하고,
  응답이 없으면 노트북이 인터넷에 연결된 상태에서 핫스팟을 켜세요.

## 1. 라즈베리파이 설치 (처음 한 번)

노트북 PowerShell에서 파이에 접속한 뒤, 한 줄씩 입력해요. 이미 접속해 있으면 첫 줄은 건너뛰어요.

```bash
ssh bsraspberryy@192.168.137.210
cd ~
git clone https://github.com/kimdduramy/rplidar-3d-pointcloud.git
cd rplidar-3d-pointcloud
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install -r requirements_rpi.txt
ls -l /dev/ttyUSB*
```

- 마지막 줄에 `/dev/ttyUSB0`가 보이면 라이다가 연결된 거예요.
- `.venv`는 이 프로젝트 전용 파이썬 공간이에요. 파이에 접속할 때마다 `source .venv/bin/activate`를 먼저 해야 해요.

## 2. 노트북 설치 (처음 한 번)

1. 이 저장소 페이지에서 Code → Download ZIP으로 받아서 압축을 풀어요.
2. 압축 푼 폴더 빈 곳에서 Shift + 오른쪽 클릭 → "여기에 PowerShell 창 열기"
3. 아래를 입력해요.

```powershell
pip install numpy scipy matplotlib pyyaml
mkdir data
```

- 파이썬은 3.10~3.12 버전을 권장해요.
- `pip`나 `python`을 못 찾는다고 나오면 `py -m pip install ...`, `py laptop/slam2d.py ...`처럼 `py`로 실행해 보세요.

## 3. 녹화하기 (측정할 때마다)

파이에 접속한 창에서 입력해요. 이름은 녹화할 때마다 바꿔요 (`walk01`, `walk02` ...).

```bash
cd ~/rplidar-3d-pointcloud
source .venv/bin/activate
python rpi/record_2d.py --name walk01
```

1. "녹화 시작"이 뜨면 장치를 머리 위로 들고 3초 가만히 서 있어요.
2. 보통 걸음의 절반 속도로 걸어요. 방향을 바꿀 때는 더 천천히 돌아요.
3. 출발한 자리로 돌아와서 `Ctrl + C`를 눌러요.
4. `저장: data/walk01.csv`가 나오면 끝이에요.

- 5초마다 `5.5바퀴/초 | 바퀴당 점 300개` 비슷한 줄이 나오면 정상이에요.
- 라이다를 가슴 앞에 들면 내 몸이 뒤쪽 약 60°를 가려서 복도에서 위치를 크게 놓쳐요. 꼭 머리 위로 드세요.
- 걷다가 와이파이가 끊기면 녹화도 같이 끊겨요. 첫 테스트는 노트북 가까이에서 교실 하나만 해보세요.

## 4. 지도 만들기 (노트북)

노트북 PowerShell을 압축 푼 폴더에서 열고, 파이의 녹화 파일을 가져와서 지도를 만들어요.

```powershell
scp bsraspberryy@192.168.137.210:~/rplidar-3d-pointcloud/data/walk01.csv data/
python laptop/slam2d.py data/walk01.csv
```

지도 창이 뜨고, `data` 폴더에 결과 파일 3개가 생겨요.

| 파일 | 내용 |
| --- | --- |
| `walk01_map.png` | 지도 그림 (검은 점 = 벽, 색깔 선 = 걸어간 길) |
| `walk01_map.csv` | 지도 점 좌표 (x_m, y_m) |
| `walk01_traj.csv` | 바퀴마다 위치 (x, y, 방향, 일치율) |

- 녹화 초반(또는 끝부분)을 빼고 싶으면 시간 구간을 정해서 만들어요 (초 단위):
  `python laptop/slam2d.py data/walk01.csv --start 4.5 --end 43`
- 가슴 앞에 들고 녹화했다면 몸에 가린 각도를 빼고 다시 만들어 보세요:
  `python laptop/slam2d.py data/walk01.csv --blind 150 210`

## 5. 3D 만들기 (기울인 녹화가 있을 때)

같은 코스를 ① 수평으로 한 번(→ 2D 지도·경로), ② 라이다를 앞쪽 아래로 숙여서 한 번 녹화해요.
몸 방향은 돌리지 말고, 두 번 다 비슷한 속도로 걸어요.

```powershell
python laptop/slam2d.py data/walk10.csv
python laptop/tilt3d.py data/walk11.csv --poses data/walk10_traj.csv --height 2.0 --tilt 34
```

- `--height`: 바닥에서 라이다까지 높이(m), `--tilt`: 숙인 각도(°). 기울기를 모르면 `--tilt`를 빼면 자동 계산
- 결과 `data/walk11_3d.html`을 브라우저로 열면 돌려 볼 수 있어요. 팀원과 보려면 `docs/3d/`에 넣고 올리면
  `https://raw.githack.com/kimdduramy/rplidar-3d-pointcloud/main/docs/3d/파일이름.html`로 열려요.
- 천장 높이를 알면 `--ceiling 3.0`처럼 넣어요 → 높이·기울기를 데이터로 함께 계산해서 제일 정확해요.
- 3D가 거꾸로 보이면 숙인 쪽이 라이다 0° 표시의 반대편인 거예요 → `--down 180`을 더해요.
- 기울기(`--tilt`)는 **수평 기준** 각도예요. 수직(바닥)에서 25°면 `--tilt 65`.
- 핸드폰 기울기 센서를 같이 붙여 찍었다면 `--phone 핸드폰.csv`를 더하면 바퀴마다 기울기를 그 값으로 써요 (실험용).

## 6. 결과 확인과 문제 해결

교실 벽이 사각형으로 나오고, 그림 제목의 "start-end gap"이 0.2m 안쪽이면 성공이에요.

| 증상 | 해결 |
| --- | --- |
| `ls /dev/ttyUSB*`에 아무것도 안 나옴 | 라이다 USB 케이블을 다시 꽂기 |
| `could not open port` 또는 `Permission denied` | `ultra_simple`이 아직 켜져 있는지 확인. 아니면 `sudo usermod -aG dialout $USER` 후 다시 접속 |
| `Wrong get_info reply length` 같은 라이다 오류 | `Ctrl + C`, 라이다 USB를 뽑았다 꽂고 다시 실행 |
| `pip install`에서 `externally-managed` 오류 | `source .venv/bin/activate`를 먼저 실행 |
| 녹화 중 화면이 멈추고 접속이 끊김 | 와이파이 범위를 벗어남. 노트북 가까이에서 다시 녹화 |
| `scp`에서 `No such file` | 파이에서 `ls ~/rplidar-3d-pointcloud/data`로 파일 이름 확인 |
| 지도가 휘거나 벽이 겹쳐 보임, gap이 큼 | 더 천천히, 머리 위로 들고 다시 녹화. 가슴 앞이었다면 `--blind 150 210` |
| "위치 놓친 바퀴가 많음" 경고 | 돌 때 더 천천히. 똑같이 생긴 긴 복도는 아직 약점 |
