"""
모터만 따로 확인 — 라이다 없이 실행 가능

  python rpi/test_stepper.py          # 0° → 30° → 0°
  python rpi/test_stepper.py 90       # 0° → 90° → 0°

확인할 것
  - 위로 기울어지는가? 반대면 config.yaml 의 stepper.invert 를 true로
  - 각도기로 재서 30°가 맞는가? 다르면 steps_per_rev 또는 gear_ratio 조정
  - 덜덜 떨기만 하고 안 돌면: 배선 순서(IN1~IN4) 또는 step_delay_s 를 늘려보기
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from chungmi import load_config  # noqa: E402
from stepper import Stepper  # noqa: E402

target = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
cfg = load_config()
m = Stepper(start_deg=0.0, **cfg["stepper"])
try:
    t = time.time()
    m.move_to(target)
    print(f"{m.angle:.1f}° 도착 ({time.time() - t:.1f}초). 각도기로 확인 후 Enter")
    input()
    m.move_to(0.0, backlash=False)
    print("0°로 복귀")
finally:
    m.close()
