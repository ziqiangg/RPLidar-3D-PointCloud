# 팀 공용 CSV 형식

`rpi/scan_station.py`가 만들고, `laptop/` 스크립트들이 읽는 형식이에요.
측정 위치 하나에 파일 하나: `data/pos01.csv`, `data/pos02.csv` ...

| 열 | 단위 | 뜻 |
|---|---|---|
| `position` | - | 측정 위치 번호 (`--position`으로 지정) |
| `tilt_deg` | ° | 그 순간 모터 기울기 (0 = 수평) |
| `theta_deg` | ° | 라이다 회전 각도 (A1 기준, 위에서 볼 때 시계방향) |
| `dist_mm` | mm | 측정 거리 (여러 바퀴의 중앙값) |
| `quality` | 0~63 | 측정 품질 (클수록 신호 강함) |
| `x_mm`, `y_mm`, `z_mm` | mm | 3D 좌표 (아래 좌표계) |

**좌표계** (장치 기준)

- x: 틸트 회전축 방향 = 라이다 0° 방향
- y: 기울기 0°일 때 왼쪽
- z: 위쪽 (`tripod_height_mm`를 넣으면 바닥이 z=0)

원본 측정값(`tilt_deg`, `theta_deg`, `dist_mm`)을 같이 남겨두기 때문에,
나중에 장착 치수를 다시 재도 3D 좌표를 다시 계산할 수 있어요 (`chungmi/geometry.py`의 `to_xyz`).

예시:

```
position,tilt_deg,theta_deg,dist_mm,quality,x_mm,y_mm,z_mm
1,0.00,0.50,2000.0,47,1999.9,-17.5,0.0
1,0.00,1.50,2000.7,47,2000.0,-52.4,0.0
```
