"""직진 전용 바퀴 오도메트리. 최초 대기 위치에서 앞바퀴와 상판 간격은 55 cm."""
import math

WAIT_GAP = 0.55
FOLLOW_GAP = 0.30
TRAVEL = WAIT_GAP - FOLLOW_GAP
WHEEL_RADIUS = 0.10
MAX_SPEED = 0.08
TOLERANCE = 0.001


class BaseMotion:
    def __init__(self):
        self.origin = None
        self.reset_motion()

    def reset_motion(self):
        # stop 후 다시 시작해도 원점은 보존한다.
        self.target = None
        self.deadline = 0.0
        self.best_error = math.inf
        self.progress_time = 0.0

    def update(self, measured, returning, now):
        wheels = [measured.get(name, math.nan) for name in ("left_wheel", "right_wheel")]
        if not all(map(math.isfinite, wheels)):
            raise ValueError("바퀴 측정값 누락")
        if self.origin is None:
            self.origin = wheels
        # 두 회전축 모두 -Y. 최대 이동량 2.5 rad는 π보다 작아 각도 래핑을 제거할 수 있다.
        left, right = [-WHEEL_RADIUS * math.remainder(q - q0, math.tau) for q, q0 in zip(wheels, self.origin)]
        position = (left + right) / 2
        if abs(left - right) > 0.03 or not -0.02 <= position <= TRAVEL + 0.02:
            raise ValueError("직진 범위 이탈")
        target = 0.0 if returning else TRAVEL
        error = target - position
        if self.target != target:
            self.target = target
            self.deadline = now + 8.0
            self.best_error = math.inf
        if abs(error) <= TOLERANCE:
            self.reset_motion()
            return 0.0
        if abs(error) > self.best_error + 0.005:
            raise ValueError("베이스 역방향 이동")
        if abs(error) < self.best_error - 0.001:
            self.best_error = abs(error)
            self.progress_time = now
        if now > self.deadline or now - self.progress_time > 0.8:
            raise ValueError("베이스 이동 지연 또는 역방향 이동")
        return max(-MAX_SPEED, min(MAX_SPEED, 3.0 * error))
