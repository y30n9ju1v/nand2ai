"""Pure-Python closed-loop 2-wheel differential-drive rover simulator.

Mirrors the Lean 4 contracts in books/nand2ai/robotics/:
  - PWM gate with hard E-stop override (estop=True => duty=(0, 0))
  - Watchdog timer (WDT): expires after `limit` ticks without kick
  - Anti-windup clamped PID controller
  - SE(2) differential-drive odometry (x, y, theta)
  - Fail-safe FSM: INIT -> ARMED -> RUNNING -> DEGRADED -> ESTOP
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import math


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def wrap_angle(theta: float) -> float:
    """Wrap angle to [-pi, pi)."""
    return (theta + math.pi) % (2.0 * math.pi) - math.pi


class SafetyState(Enum):
    INIT = "INIT"
    ARMED = "ARMED"
    RUNNING = "RUNNING"
    DEGRADED = "DEGRADED"
    ESTOP = "ESTOP"


@dataclass
class Watchdog:
    limit: int
    counter: int = 0
    expired: bool = False

    def kick(self) -> None:
        if not self.expired:
            self.counter = 0

    def tick(self) -> bool:
        if self.expired:
            return True
        self.counter += 1
        if self.counter >= self.limit:
            self.expired = True
        return self.expired

    def reset(self) -> None:
        self.counter = 0
        self.expired = False


@dataclass
class AntiWindupPID:
    kp: float
    ki: float
    kd: float
    out_min: float
    out_max: float
    integ_min: float = -2.0
    integ_max: float = 2.0
    integral: float = 0.0
    prev_err: float = 0.0

    def step(self, error: float, dt: float) -> float:
        p = self.kp * error
        cand_i = clamp(self.integral + error * dt, self.integ_min, self.integ_max)
        d = self.kd * (error - self.prev_err) / dt if dt > 0.0 else 0.0
        raw = p + self.ki * cand_i + d
        out = clamp(raw, self.out_min, self.out_max)
        # Anti-windup: freeze integral update when saturated in error direction.
        if out == raw or (raw > out and error < 0.0) or (raw < out and error > 0.0):
            self.integral = cand_i
        self.prev_err = error
        return out


@dataclass
class PwmOutput:
    period: int
    left: int = 0
    right: int = 0

    def apply(self, left_cmd: float, right_cmd: float, estop: bool) -> tuple[int, int]:
        if estop:
            self.left = 0
            self.right = 0
        else:
            self.left = int(round(clamp(left_cmd, -1.0, 1.0) * self.period))
            self.right = int(round(clamp(right_cmd, -1.0, 1.0) * self.period))
        return self.left, self.right


@dataclass
class RoverPose:
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0


@dataclass
class Obstacle:
    x: float
    y: float
    radius: float


@dataclass
class RoverSim:
    wheel_base: float = 0.20
    max_wheel_speed: float = 1.0
    dt: float = 0.02
    pwm_period: int = 1000
    wdt_limit: int = 10
    pose: RoverPose = field(default_factory=RoverPose)
    state: SafetyState = SafetyState.INIT
    wdt: Watchdog = field(init=False)
    pwm: PwmOutput = field(init=False)
    pid_v: AntiWindupPID = field(
        default_factory=lambda: AntiWindupPID(kp=1.2, ki=0.2, kd=0.05, out_min=-1.0, out_max=1.0)
    )
    pid_w: AntiWindupPID = field(
        default_factory=lambda: AntiWindupPID(kp=2.4, ki=0.1, kd=0.08, out_min=-1.0, out_max=1.0)
    )
    npu_in_doubt: bool = False
    ai_alive: bool = True
    sensor_ok: bool = True

    def __post_init__(self) -> None:
        self.wdt = Watchdog(limit=self.wdt_limit)
        self.pwm = PwmOutput(period=self.pwm_period)

    def boot_to_running(self) -> None:
        if self.state == SafetyState.INIT and self.sensor_ok:
            self.state = SafetyState.ARMED
        if self.state == SafetyState.ARMED and self.sensor_ok:
            self.wdt.kick()
            self.state = SafetyState.RUNNING

    def inject_ai_fault(self) -> None:
        self.ai_alive = False
        if self.state == SafetyState.RUNNING:
            self.state = SafetyState.DEGRADED
            self.npu_in_doubt = True

    def trigger_estop(self) -> None:
        self.state = SafetyState.ESTOP
        self.pwm.apply(0.0, 0.0, estop=True)

    def complete_npu_drain(self) -> None:
        """Acknowledge that an in-flight NPU job actually reached completion/reset."""
        if self.state in (SafetyState.DEGRADED, SafetyState.ESTOP):
            self.npu_in_doubt = False

    def reset_from_estop(self) -> None:
        if self.state == SafetyState.ESTOP and self.sensor_ok:
            self.wdt.reset()
            self.ai_alive = True
            self.npu_in_doubt = False
            self.state = SafetyState.INIT

    def compute_avoidance_bias(self, obstacles: list[Obstacle]) -> float:
        """Simple repulsive steering bias mirroring the quantized NPU policy."""
        bias = 0.0
        for obs in obstacles:
            dx = obs.x - self.pose.x
            dy = obs.y - self.pose.y
            dist = math.hypot(dx, dy) - obs.radius
            if dist < 0.75 and dist > 0.01:
                angle_to_obs = wrap_angle(math.atan2(dy, dx) - self.pose.theta)
                if abs(angle_to_obs) < math.pi / 2.0:
                    sign = -1.0 if angle_to_obs >= 0.0 else 1.0
                    bias += sign * (0.75 - dist) * 1.4
        return clamp(bias, -0.9, 0.9)

    def step(self, goal: tuple[float, float], obstacles: list[Obstacle]) -> tuple[int, int]:
        if not self.sensor_ok:
            self.trigger_estop()
            return self.pwm.left, self.pwm.right

        if self.state == SafetyState.ESTOP:
            return self.pwm.apply(0.0, 0.0, estop=True)

        if self.ai_alive:
            self.wdt.kick()
        if self.wdt.tick():
            self.trigger_estop()
            return self.pwm.left, self.pwm.right

        if self.state == SafetyState.DEGRADED:
            # Slow down safely while MPU isolates the faulted AI task.
            l_cmd, r_cmd = self.pwm.apply(0.15, 0.15, estop=False)
        else:
            gx, gy = goal
            dx, dy = gx - self.pose.x, gy - self.pose.y
            dist = math.hypot(dx, dy)
            desired_theta = math.atan2(dy, dx)
            err_theta = wrap_angle(desired_theta - self.pose.theta)
            avoid = self.compute_avoidance_bias(obstacles) if self.ai_alive else 0.0

            v_norm = self.pid_v.step(dist, self.dt) if dist > 0.08 else 0.0
            w_norm = self.pid_w.step(err_theta + avoid, self.dt)
            left_norm = clamp(v_norm - 0.5 * w_norm, -1.0, 1.0)
            right_norm = clamp(v_norm + 0.5 * w_norm, -1.0, 1.0)
            l_cmd, r_cmd = self.pwm.apply(left_norm, right_norm, estop=False)

        v_l = (l_cmd / self.pwm.period) * self.max_wheel_speed
        v_r = (r_cmd / self.pwm.period) * self.max_wheel_speed
        v = 0.5 * (v_l + v_r)
        omega = (v_r - v_l) / self.wheel_base

        self.pose.x += v * math.cos(self.pose.theta) * self.dt
        self.pose.y += v * math.sin(self.pose.theta) * self.dt
        self.pose.theta = wrap_angle(self.pose.theta + omega * self.dt)
        return l_cmd, r_cmd


def run_demo() -> None:
    rover = RoverSim()
    rover.boot_to_running()
    obstacles = [Obstacle(1.2, 0.08, 0.25)]
    goal = (2.5, 0.0)
    for t in range(300):
        rover.step(goal, obstacles)
    dist_goal = math.hypot(goal[0] - rover.pose.x, goal[1] - rover.pose.y)
    print(
        f"Normal run: pose=({rover.pose.x:.2f}, {rover.pose.y:.2f}, "
        f"{rover.pose.theta:.2f}), dist_to_goal={dist_goal:.2f}, state={rover.state.value}"
    )

    # Fault injection scenario: AI crashes -> DEGRADED -> WDT expires -> ESTOP (PWM=0)
    rover.inject_ai_fault()
    for _ in range(rover.wdt_limit + 2):
        rover.step(goal, obstacles)
    print(
        f"Fault run:  state={rover.state.value}, pwm=({rover.pwm.left}, {rover.pwm.right}), "
        f"npu_in_doubt={rover.npu_in_doubt}"
    )


if __name__ == "__main__":
    run_demo()
