"""
28BYJ-48 스테퍼 모터 (ULN2003 드라이버 보드) 제어

원본 저장소는 서보 모터를 Pico 보드로 따로 돌렸지만,
우리는 ULN2003 보드를 라즈베리파이 GPIO에 바로 연결해서 돌림.

배선 (기본값, config.yaml에서 변경 가능)
  ULN2003 IN1 → GPIO17 (핀 11)
  ULN2003 IN2 → GPIO18 (핀 12)
  ULN2003 IN3 → GPIO27 (핀 13)
  ULN2003 IN4 → GPIO22 (핀 15)
  ULN2003 +   → 5V 외부 전원 권장 (라즈베리파이 5V 핀은 전류가 부족할 수 있음)
  ULN2003 -   → GND (라즈베리파이 GND와 반드시 연결)

주의: 리밋 스위치가 없어서 "지금 몇 도인지"는 켤 때 위치를 기준으로 셈.
      스캔 전에 장치를 시작 각도(보통 수평 0°)에 손으로 맞춰둘 것.
"""
import time

from gpiozero import OutputDevice

# 하프스텝 순서 (IN1, IN2, IN3, IN4)
HALF_STEP = [
    (1, 0, 0, 0),
    (1, 1, 0, 0),
    (0, 1, 0, 0),
    (0, 1, 1, 0),
    (0, 0, 1, 0),
    (0, 0, 1, 1),
    (0, 0, 0, 1),
    (1, 0, 0, 1),
]


class Stepper:
    def __init__(self, pins, steps_per_rev=4096, gear_ratio=1.0, step_delay_s=0.002,
                 invert=False, start_deg=0.0, backlash_deg=0.0, **_):
        self.coils = [OutputDevice(p) for p in pins]
        self.steps_per_deg = steps_per_rev * gear_ratio / 360.0
        self.delay = max(float(step_delay_s), 0.0015)
        self.dir = -1 if invert else 1
        self.backlash_deg = float(backlash_deg)
        self.phase = 0
        self.pos_steps = round(start_deg * self.steps_per_deg)

    @property
    def angle(self):
        return self.pos_steps / self.steps_per_deg

    def _step(self, direction):
        self.phase = (self.phase + direction * self.dir) % len(HALF_STEP)
        for coil, on in zip(self.coils, HALF_STEP[self.phase]):
            coil.value = on
        self.pos_steps += direction
        time.sleep(self.delay)

    def _go(self, target_steps):
        while self.pos_steps != target_steps:
            self._step(1 if target_steps > self.pos_steps else -1)

    def move_to(self, deg, backlash=True):
        """목표 각도로 이동. 기어 유격을 줄이려고 항상 각도가 커지는 방향으로 도착함.
        (시작 위치로 돌아갈 때는 backlash=False: 시작 각도 아래로 내려가지 않게)"""
        target = round(deg * self.steps_per_deg)
        if backlash and target < self.pos_steps and self.backlash_deg > 0:
            self._go(target - round(self.backlash_deg * self.steps_per_deg))
        self._go(target)

    def release(self):
        """코일 전류 끄기 (발열 방지). 끄면 무게 때문에 처질 수 있음."""
        for coil in self.coils:
            coil.off()

    def close(self):
        self.release()
        for coil in self.coils:
            coil.close()
