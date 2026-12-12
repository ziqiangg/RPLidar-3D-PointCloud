# 실제 관측 데이터

RPLIDAR A1 + 라즈베리파이 5로 학교 교실에서 직접 녹화한 원본 측정값이에요 (2026-12-10 ~ 11).
형식은 `rpi/record_2d.py`가 저장하는 그대로: `scan, t_s, theta_deg, dist_mm, quality`
(scan = 몇 번째 바퀴, t_s = 녹화 시작 후 초, theta = 라이다 각도(시계방향), dist = 거리 mm).

| 파일 | 장소 | 들고 찍은 방법 | 내용 | 2D 결과 (최신 코드) |
| --- | --- | --- | --- | --- |
| `walk03.csv` | 교실 1 | 수평, 가만히 둠 | 박스 옆에 45초 정지 (초반 4초에 높이 바뀜) | 4.5~43초만 사용, 위치 흔들림 6cm |
| `walk05.csv` | 교실 1 | 수평 | 뒤쪽에서 앞 책상까지 한 방향으로 약 7m | 출발점 안 돌아옴 |
| `walk08.csv` | 교실 1 | 수평, 모서리에서 몸과 함께 90° 회전 | 가운데 책상 묶음 한 바퀴 (반시계) | 시작-끝 0.38m / 19.5m |
| `walk10.csv` | 교실 1 | 수평, 라이다 방향 고정(몸만 돎) | walk08과 같은 코스 | 시작-끝 0.19m / 19.6m |
| `walk11.csv` | 교실 1 | 높이 2m, 라이다 0° 쪽을 앞 아래로 숙임 | walk10과 같은 코스 | 2D 불가(기울임) → 3D 재료 |
| `walk17.csv` | 교실 2 | 수평, 라이다 방향 고정 | 가운데 책상 두 줄 한 바퀴 | 시작-끝 0.14m / 23.7m |
| `walk18.csv` | 교실 2 | 라이다 180° 쪽을 아래로 숙임 | walk17과 같은 코스 | 2D 불가(기울임) → 3D 재료 |

`results/` 폴더: 수평 녹화로 만든 2D 지도 그림(`*_map.png`), 지도 점(`*_map.csv`), 경로(`*_traj.csv`).
AI 품질 검사 결과(`*_quality.png`, `*_features.csv`, `quality_summary.csv`)도 여기 있어요.

`labels.csv`: 정답 라벨 (녹화 이름, 시작 초, 끝 초, 문제 종류, 출처). 사람이 지도·기록을 보고 "문제 구간"을 적어요.
`python laptop/quality.py "recordings/walk*.csv" --out recordings/results`로 다시 만들 수 있어요.

## 다시 만들어 보기

```powershell
# 2D 지도
python laptop/slam2d.py recordings/walk10.csv

# 3D (기울인 녹화 + 같은 코스 수평 녹화의 경로)
python laptop/tilt3d.py recordings/walk11.csv --poses recordings/results/walk10_traj.csv --height 2.0
python laptop/tilt3d.py recordings/walk18.csv --poses recordings/results/walk17_traj.csv --down 180 --ceiling 3.0
```

3D 결과 보기: [walk11](https://raw.githack.com/kimdduramy/rplidar-3d-pointcloud/main/docs/3d/walk11.html) ·
[walk18](https://raw.githack.com/kimdduramy/rplidar-3d-pointcloud/main/docs/3d/walk18.html)

각 녹화에서 있었던 문제와 해결은 [시행착오 기록](../docs/LOG.md)에 있어요.
