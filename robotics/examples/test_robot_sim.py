"""Unit tests verifying core safety and control invariants of robot_sim.py."""

from __future__ import annotations

import math
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import robot_sim as rs


class TestRoverContracts(unittest.TestCase):
    def test_estop_always_forces_zero_pwm(self) -> None:
        pwm = rs.PwmOutput(period=1000)
        self.assertEqual(pwm.apply(0.9, -0.8, estop=True), (0, 0))
        self.assertEqual((pwm.left, pwm.right), (0, 0))

    def test_pid_output_and_integral_stay_bounded(self) -> None:
        pid = rs.AntiWindupPID(kp=5.0, ki=2.0, kd=0.1, out_min=-1.0, out_max=1.0)
        for _ in range(200):
            u = pid.step(error=100.0, dt=0.02)
            self.assertGreaterEqual(u, -1.0)
            self.assertLessEqual(u, 1.0)
            self.assertLessEqual(abs(pid.integral), 2.0)

    def test_watchdog_expires_without_kick(self) -> None:
        wdt = rs.Watchdog(limit=5)
        for _ in range(4):
            self.assertFalse(wdt.tick())
        self.assertTrue(wdt.tick())
        wdt.kick()
        self.assertTrue(wdt.expired)

    def test_ai_fault_triggers_degraded_then_estop(self) -> None:
        rover = rs.RoverSim(wdt_limit=6)
        rover.boot_to_running()
        rover.inject_ai_fault()
        self.assertEqual(rover.state, rs.SafetyState.DEGRADED)
        self.assertTrue(rover.npu_in_doubt)
        for _ in range(10):
            rover.step((2.0, 0.0), [])
        self.assertEqual(rover.state, rs.SafetyState.ESTOP)
        self.assertEqual((rover.pwm.left, rover.pwm.right), (0, 0))
        self.assertTrue(rover.npu_in_doubt)
        rover.complete_npu_drain()
        self.assertFalse(rover.npu_in_doubt)

    def test_sensor_loss_stops_immediately(self) -> None:
        rover = rs.RoverSim()
        rover.boot_to_running()
        rover.sensor_ok = False
        self.assertEqual(rover.step((2.0, 0.0), []), (0, 0))
        self.assertEqual(rover.state, rs.SafetyState.ESTOP)

    def test_normal_navigation_approaches_goal_and_avoids_obstacle(self) -> None:
        rover = rs.RoverSim()
        rover.boot_to_running()
        obs = [rs.Obstacle(1.0, 0.05, 0.20)]
        goal = (2.4, 0.0)
        min_clearance = float("inf")
        for _ in range(350):
            rover.step(goal, obs)
            clearance = math.hypot(obs[0].x - rover.pose.x, obs[0].y - rover.pose.y) - obs[0].radius
            min_clearance = min(min_clearance, clearance)
        dist = math.hypot(goal[0] - rover.pose.x, goal[1] - rover.pose.y)
        self.assertGreater(min_clearance, 0.0)
        self.assertLess(dist, 0.35)


if __name__ == "__main__":
    unittest.main()
