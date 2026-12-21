"""Optional interactive 3D visualization of the 2D SLAM demo using viser.

Run with: uv run --with viser python books/nand2ai/slam/examples/viser_slam_demo.py
"""

from __future__ import annotations

import sys
import time
from typing import List, Tuple

import slam_sim as ss


def _poses_to_segments(poses: List[ss.Pose], z: float) -> List[List[Tuple[float, float, float]]]:
    return [
        [(poses[i][0], poses[i][1], z), (poses[i + 1][0], poses[i + 1][1], z)]
        for i in range(len(poses) - 1)
    ]


def main() -> None:
    try:
        import numpy as np
        import viser
    except ImportError as exc:
        print(
            f"Optional dependency missing ({exc}).\n"
            "Install and run with:\n"
            "  uv run --with viser python books/nand2ai/slam/examples/viser_slam_demo.py",
            file=sys.stderr,
        )
        sys.exit(0)

    res = ss.run_slam_sim(seed=42)
    print(
        f"SLAM simulation complete: "
        f"raw_err={res.raw_loop_error_m:.3f}m, "
        f"corrected_err={res.corrected_loop_error_m:.3f}m, "
        f"accepted_loops={res.accepted_loops}, "
        f"rejected_loops={res.rejected_loops}, "
        f"occupied={res.occupied_cells}, free={res.free_cells}"
    )

    server = viser.ViserServer()
    server.scene.add_grid("/grid", width=8.0, height=8.0, cell_size=0.5)

    # Render occupied grid cells as 3D tiles.
    for cy in range(ss.GRID_H):
        for cx in range(ss.GRID_W):
            if res.grid[cy][cx] >= ss.L_THRESH:
                wx = ss.GRID_ORIGIN_X + (cx + 0.5) * ss.CELL_M
                wy = ss.GRID_ORIGIN_Y + (cy + 0.5) * ss.CELL_M
                server.scene.add_box(
                    f"/map/occ_{cx}_{cy}",
                    dimensions=(ss.CELL_M * 0.92, ss.CELL_M * 0.92, 0.25),
                    color=(51, 65, 85),
                    position=(wx, wy, 0.125),
                )

    # Trajectories: ground truth (green), raw odometry (red), SLAM (blue).
    gt_segs = np.array(_poses_to_segments(res.gt_poses, 0.04), dtype=np.float32)
    odom_segs = np.array(_poses_to_segments(res.odom_poses, 0.08), dtype=np.float32)
    slam_segs = np.array(_poses_to_segments(res.slam_poses, 0.12), dtype=np.float32)

    server.scene.add_line_segments("/traj/gt", points=gt_segs, colors=(16, 185, 129), line_width=2.5)
    server.scene.add_line_segments("/traj/odom", points=odom_segs, colors=(220, 38, 38), line_width=2.0)
    server.scene.add_line_segments("/traj/slam", points=slam_segs, colors=(37, 99, 235), line_width=3.0)

    # Loop-closure edges (amber).
    if res.loop_edges:
        loop_pts = np.array(
            [
                [
                    (res.slam_poses[i][0], res.slam_poses[i][1], 0.16),
                    (res.slam_poses[j][0], res.slam_poses[j][1], 0.16),
                ]
                for i, j in res.loop_edges
            ],
            dtype=np.float32,
        )
        server.scene.add_line_segments(
            "/traj/loops", points=loop_pts, colors=(245, 158, 11), line_width=4.0
        )

    print("Viser server running; press Ctrl+C to exit.")
    while True:
        time.sleep(1.0)


if __name__ == "__main__":
    main()
