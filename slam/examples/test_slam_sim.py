"""Unit tests for the pure-Python 2D SLAM simulation (slam_sim.py)."""

from __future__ import annotations

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import slam_sim as ss


class TestSlamSim(unittest.TestCase):
    def test_deterministic_seed_replay(self) -> None:
        r1 = ss.run_slam_sim(seed=42)
        r2 = ss.run_slam_sim(seed=42)
        self.assertEqual(r1.raw_loop_error_m, r2.raw_loop_error_m)
        self.assertEqual(r1.corrected_loop_error_m, r2.corrected_loop_error_m)
        self.assertEqual(r1.accepted_loops, r2.accepted_loops)
        self.assertEqual(r1.rejected_loops, r2.rejected_loops)
        self.assertEqual(r1.occupied_cells, r2.occupied_cells)
        self.assertEqual(r1.free_cells, r2.free_cells)
        self.assertEqual(r1.slam_poses, r2.slam_poses)
        self.assertEqual(r1.grid, r2.grid)

    def test_occupied_and_free_cell_counts(self) -> None:
        res = ss.run_slam_sim(seed=7)
        self.assertGreater(res.occupied_cells, 50)
        self.assertGreater(res.free_cells, 500)
        self.assertLess(res.occupied_cells + res.free_cells, ss.GRID_W * ss.GRID_H)

    def test_loop_closure_reduces_error(self) -> None:
        res = ss.run_slam_sim(seed=42)
        self.assertGreaterEqual(res.accepted_loops, 1)
        self.assertGreater(res.raw_loop_error_m, 0.20)
        self.assertLess(res.corrected_loop_error_m, res.raw_loop_error_m * 0.25)

    def test_false_loop_rejection(self) -> None:
        res = ss.run_slam_sim(seed=42)
        self.assertGreaterEqual(res.rejected_loops, 1)
        # Direct gate checks for temporal, spatial, descriptor, and residual bounds.
        self.assertFalse(ss.loop_gate(0, 5, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 50000, 0.01))
        self.assertFalse(ss.loop_gate(0, 20, (0.0, 0.0, 0.0), (3.0, 0.0, 0.0), 50000, 0.01))
        self.assertFalse(ss.loop_gate(0, 20, (0.0, 0.0, 0.0), (0.1, 0.0, 0.0), 500, 0.01))
        self.assertFalse(ss.loop_gate(0, 20, (0.0, 0.0, 0.0), (0.1, 0.0, 0.0), 50000, 0.80))

    def test_anchor_pose_immutability(self) -> None:
        res = ss.run_slam_sim(seed=99)
        self.assertEqual(res.slam_poses[0], (0.0, 0.0, 0.0))
        self.assertEqual(res.odom_poses[0], (0.0, 0.0, 0.0))
        self.assertEqual(res.gt_poses[0], (0.0, 0.0, 0.0))

    def test_grid_bounds_and_log_odds_clamping(self) -> None:
        res = ss.run_slam_sim(seed=42)
        self.assertEqual(len(res.grid), ss.GRID_H)
        for row in res.grid:
            self.assertEqual(len(row), ss.GRID_W)
            for cell in row:
                self.assertGreaterEqual(cell, ss.L_MIN)
                self.assertLessEqual(cell, ss.L_MAX)


if __name__ == "__main__":
    unittest.main()
