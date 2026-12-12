# 청미프 저장소 — Claude Code 안내

고등학생 팀의 핸드헬드 라이다 매핑 프로젝트. RPLIDAR A1 + 라즈베리파이 5로 녹화하고, 노트북(Windows, Python 3.15)에서 2D 지도와 3D를 만든다.

## 먼저 읽을 것

- `README.md` — 폴더 구성
- `docs/LOG.md` — 실제로 겪은 문제와 해결 (같은 실수를 반복하지 않기 위해)
- `docs/GUI_DESIGN.md` — 1단계: 지금 만들 통합 GUI 설계서 (구현 순서와 테스트 포함)
- `docs/STAGE2_REALTIME_AI.md` — 2단계: 실시간 매핑 확인 + AI 결측·이상치 검사 + 재측정 안내 (1단계 끝난 뒤)

프로젝트 목표는 AI 프로젝트다: 실시간으로 매핑을 확인하고, AI가 결측치·이상치를 찾아, 그 자리에서 재측정하게 하는 것.

## 규칙

- 화면 글, 출력 메시지, 주석, 문서는 **한국어, 쉬운 말**로 쓴다. 사용자는 고등학생 팀이다.
- 기존 명령어(CLI)는 계속 그대로 동작해야 한다. 옵션 이름과 결과 파일 이름을 바꾸지 않는다.
- `data/`, `recordings/`의 녹화 파일(`walk*.csv`)은 지우거나 덮어쓰지 않는다.
- 노트북 코드는 numpy, scipy, matplotlib, pyyaml만 쓴다. open3d는 선택 기능(`--show`)에만 쓰고 import를 그 안에 둔다 (Python 3.15에서 설치가 안 될 수 있음).
  예외: 2단계 AI 품질 검사는 scikit-learn을 쓴다. 설치가 안 되면 규칙 기준선만으로 동작하게 만든다.
- 라즈베리파이 코드(`rpi/`)는 Python 3.11 (Raspberry Pi OS Bookworm) 기준이다.
- 문제가 생겼다가 해결되면 `docs/LOG.md` 맨 위에 날짜 · 증상 · 원인 · 해결 · 교훈 순서로 기록한다. 사용자가 해결한 것이면 어떻게 해결했는지 사용자에게 물어서 적는다.
- 커밋 메시지는 한국어로, 무엇을 왜 바꿨는지 한 줄 요약부터 쓴다.

## 확인 명령어

```bash
python -m pyflakes laptop rpi chungmi
python laptop/slam2d.py recordings/walk10.csv --no-show     # 시작-끝 거리 약 0.19 m
python laptop/tilt3d.py recordings/walk18.csv --poses recordings/results/walk17_traj.csv --down 180 --ceiling 3.0   # 기울기 약 36°, 높이 약 1.74 m
```

## 좌표·각도 약속 (헷갈리기 쉬움)

- A1의 각도는 위에서 볼 때 **시계방향**으로 증가한다. 코드는 y 부호를 뒤집어 반시계(수학 좌표)로 바꾼다.
- 2D 지도의 +x = 녹화 시작 때 라이다 0° 방향(본체 삼각형 표시).
- `--tilt`는 **수평 기준** 각도다. 사용자가 "수직에서 25°"라고 하면 65°다.
- `--down`은 아래로 숙인 쪽의 라이다 각도다. 3D가 거꾸로 보이면 180이다.
