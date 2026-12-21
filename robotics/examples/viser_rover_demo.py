"""Optional 3D visualization of the 2-wheel rover using viser.

Run with: uv run --with viser python examples/viser_rover_demo.py
"""

from __future__ import annotations

import math
import time

import numpy as np
import viser

import robot_sim as rs


def main() -> None:
    server = viser.ViserServer()
    server.scene.add_grid("/grid", width=6.0, height=6.0, cell_size=0.5)

    obstacles = [rs.Obstacle(1.2, 0.08, 0.25)]
    goal = (2.5, 0.0)
    for i, obs in enumerate(obstacles):
        server.scene.add_icosphere(
            f"/obstacle_{i}",
            radius=obs.radius,
            color=(220, 38, 38),
            position=(obs.x, obs.y, obs.radius),
        )
    server.scene.add_icosphere(
        "/goal",
        radius=0.10,
        color=(16, 185, 129),
        position=(goal[0], goal[1], 0.10),
    )

    rover = rs.RoverSim()
    rover.boot_to_running()
    traj: list[list[float]] = [[rover.pose.x, rover.pose.y, 0.05]]

    rover_body = server.scene.add_box(
        "/rover",
        dimensions=(0.24, 0.20, 0.10),
        color=(15, 118, 110),
        position=(0.0, 0.0, 0.05),
    )

    for _ in range(300):
        rover.step(goal, obstacles)
        yaw = rover.pose.theta
        rover_body.position = (rover.pose.x, rover.pose.y, 0.05)
        rover_body.wxyz = (math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0))
        traj.append([rover.pose.x, rover.pose.y, 0.05])
        if len(traj) % 5 == 0:
            pts = np.array(traj, dtype=np.float32)
            segs = np.stack([pts[:-1], pts[1:]], axis=1)
            server.scene.add_line_segments("/trail", points=segs, colors=(3, 105, 161), line_width=2.0)
        time.sleep(rover.dt)

    print("Simulation finished; press Ctrl+C to close viser server.")
    while True:
        time.sleep(1.0)


if __name__ == "__main__":
    main()
