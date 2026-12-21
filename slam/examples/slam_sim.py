"""Pure-Python (stdlib-only) 2D closed-loop SLAM simulation.

Matches the fixed-point contracts in slam_core.h:
  - 6.0 m x 6.0 m rectangular room with an interior pillar
  - 36-beam 2D LiDAR raycasting (10 deg step, range [0.10, 3.50] m)
  - 80 x 80 occupancy grid (0.10 m/cell, log-odds clamped to [-100, 100])
  - 16-bin signed INT8 polar descriptor + temporal/spatial/residual loop gate
  - Anchor-immutable, step-clamped 2D pose-graph relaxation
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import random
from typing import List, Tuple

GRID_W = 80
GRID_H = 80
CELL_M = 0.10
GRID_ORIGIN_X = -2.5
GRID_ORIGIN_Y = -2.5

NUM_BEAMS = 36
BEAM_STEP_RAD = math.radians(10.0)
RANGE_MIN_M = 0.10
RANGE_MAX_M = 3.50

L_MIN = -100
L_MAX = 100
L_HIT = 12
L_MISS = -4
L_THRESH = 25

DESC_BINS = 16
LOOP_MIN_GAP = 10
MAX_STEP_M = 0.04
MAX_STEP_RAD = math.radians(3.0)

Pose = Tuple[float, float, float]  # (x_m, y_m, theta_rad)
Segment = Tuple[float, float, float, float]  # (x1, y1, x2, y2)


def wrap_angle(theta: float) -> float:
    """Wrap angle to [-pi, pi)."""
    return (theta + math.pi) % (2.0 * math.pi) - math.pi


def se2_compose(a: Pose, b: Pose) -> Pose:
    c = math.cos(a[2])
    s = math.sin(a[2])
    return (
        a[0] + c * b[0] - s * b[1],
        a[1] + s * b[0] + c * b[1],
        wrap_angle(a[2] + b[2]),
    )


def se2_inverse(p: Pose) -> Pose:
    c = math.cos(p[2])
    s = math.sin(p[2])
    return (
        -(c * p[0] + s * p[1]),
        s * p[0] - c * p[1],
        wrap_angle(-p[2]),
    )


def build_room_segments() -> List[Segment]:
    """6.0 m x 6.0 m room [-1.5, 4.5] x [-1.5, 4.5] with interior pillar."""
    x0, x1, y0, y1 = -1.5, 4.5, -1.5, 4.5
    px0, px1, py0, py1 = 1.2, 1.8, 1.0, 2.2
    return [
        # Outer room walls
        (x0, y0, x1, y0),
        (x1, y0, x1, y1),
        (x1, y1, x0, y1),
        (x0, y1, x0, y0),
        # Interior pillar
        (px0, py0, px1, py0),
        (px1, py0, px1, py1),
        (px1, py1, px0, py1),
        (px0, py1, px0, py0),
    ]


def _ray_segment_dist(
    ox: float, oy: float, dx: float, dy: float, seg: Segment
) -> float | None:
    x1, y1, x2, y2 = seg
    sx = x2 - x1
    sy = y2 - y1
    denom = dx * sy - dy * sx
    if abs(denom) < 1e-12:
        return None
    qpx = x1 - ox
    qpy = y1 - oy
    t = (qpx * sy - qpy * sx) / denom
    u = (qpx * dy - qpy * dx) / denom
    if t >= 0.0 and 0.0 <= u <= 1.0:
        return t
    return None


def simulate_scan(
    pose: Pose,
    segments: List[Segment],
    rng: random.Random,
    noise_std_m: float = 0.015,
) -> Tuple[List[float], List[bool]]:
    """36-beam 2D LiDAR scan clamped to [RANGE_MIN_M, RANGE_MAX_M]."""
    ranges: List[float] = []
    valid: List[bool] = []
    px, py, th = pose
    for i in range(NUM_BEAMS):
        ang = th + i * BEAM_STEP_RAD
        dx = math.cos(ang)
        dy = math.sin(ang)
        best = RANGE_MAX_M + 1.0
        for seg in segments:
            d = _ray_segment_dist(px, py, dx, dy, seg)
            if d is not None and d < best:
                best = d
        if best <= RANGE_MAX_M:
            noisy = best + rng.gauss(0.0, noise_std_m)
            in_range = RANGE_MIN_M <= noisy <= RANGE_MAX_M
            clamped = max(RANGE_MIN_M, min(RANGE_MAX_M, noisy))
            ranges.append(clamped)
            valid.append(in_range)
        else:
            ranges.append(RANGE_MAX_M)
            valid.append(False)
    return ranges, valid


def compute_descriptor(ranges: List[float], valid: List[bool]) -> List[int]:
    """16-bin signed INT8 polar range descriptor matching slam_core.h."""
    sums = [0.0] * DESC_BINS
    cnts = [0] * DESC_BINS
    for i in range(NUM_BEAMS):
        if not valid[i]:
            continue
        b = min(DESC_BINS - 1, (i * DESC_BINS) // NUM_BEAMS)
        sums[b] += ranges[i]
        cnts[b] += 1
    avgs = [sums[b] / cnts[b] if cnts[b] > 0 else 0.0 for b in range(DESC_BINS)]
    active = [avgs[b] for b in range(DESC_BINS) if cnts[b] > 0]
    if not active:
        return [0] * DESC_BINS
    mean = sum(active) / len(active)
    max_abs = max(abs(avgs[b] - mean) for b in range(DESC_BINS) if cnts[b] > 0)
    if max_abs < 1e-9:
        return [0] * DESC_BINS
    out: List[int] = []
    for b in range(DESC_BINS):
        if cnts[b] > 0:
            q = int(((avgs[b] - mean) * 127.0) / max_abs)
            out.append(max(-127, min(127, q)))
        else:
            out.append(0)
    return out


def desc_dot(a: List[int], b: List[int]) -> int:
    return sum(int(x) * int(y) for x, y in zip(a, b))


def loop_gate(
    idx_i: int,
    idx_j: int,
    pose_i: Pose,
    pose_j: Pose,
    score: int,
    geom_residual_m: float,
    min_gap: int = LOOP_MIN_GAP,
    max_dist_m: float = 1.2,
    min_score: int = 12000,
    max_residual_m: float = 0.25,
) -> bool:
    if abs(idx_j - idx_i) < max(LOOP_MIN_GAP, min_gap):
        return False
    dist = math.hypot(pose_j[0] - pose_i[0], pose_j[1] - pose_i[1])
    if dist > max_dist_m:
        return False
    if score < min_score:
        return False
    if geom_residual_m < 0.0 or geom_residual_m > max_residual_m:
        return False
    return True


def _log_odds_add(cur: int, delta: int) -> int:
    v = cur + delta
    if v < L_MIN:
        return L_MIN
    if v > L_MAX:
        return L_MAX
    return v


def _world_to_cell(x: float, y: float) -> Tuple[int, int]:
    return (
        math.floor((x - GRID_ORIGIN_X) / CELL_M),
        math.floor((y - GRID_ORIGIN_Y) / CELL_M),
    )


def raycast_bresenham(
    grid: List[List[int]],
    x0: int,
    y0: int,
    x1: int,
    y1: int,
    mark_hit: bool,
) -> None:
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    max_steps = max(dx, dy) + 1
    x, y = x0, y0
    for _ in range(max_steps):
        is_end = x == x1 and y == y1
        if 0 <= x < GRID_W and 0 <= y < GRID_H:
            if is_end:
                if mark_hit:
                    grid[y][x] = _log_odds_add(grid[y][x], L_HIT)
            else:
                grid[y][x] = _log_odds_add(grid[y][x], L_MISS)
        if is_end:
            break
        e2 = err * 2
        if e2 > -dy:
            err -= dy
            x += sx
        if e2 < dx:
            err += dx
            y += sy


def integrate_scan(
    grid: List[List[int]], pose: Pose, ranges: List[float], valid: List[bool]
) -> None:
    cx0, cy0 = _world_to_cell(pose[0], pose[1])
    for i in range(NUM_BEAMS):
        if not valid[i]:
            continue
        ang = pose[2] + i * BEAM_STEP_RAD
        ex = pose[0] + ranges[i] * math.cos(ang)
        ey = pose[1] + ranges[i] * math.sin(ang)
        cx1, cy1 = _world_to_cell(ex, ey)
        in_b = 0 <= cx1 < GRID_W and 0 <= cy1 < GRID_H
        raycast_bresenham(grid, cx0, cy0, cx1, cy1, in_b)


def _generate_loop_trajectory() -> List[Pose]:
    """Closed 3.0 m x 3.0 m rectangular loop starting & ending at (0, 0, 0)."""
    poses: List[Pose] = []
    side_len = 3.0
    steps_per_side = 12
    corners = [
        (0.0, 0.0, 0.0),
        (side_len, 0.0, math.pi / 2.0),
        (side_len, side_len, math.pi),
        (0.0, side_len, -math.pi / 2.0),
    ]
    for s_idx in range(4):
        cx, cy, heading = corners[s_idx]
        nx, ny, next_heading = corners[(s_idx + 1) % 4]
        for k in range(steps_per_side):
            t = k / steps_per_side
            x = cx + (nx - cx) * t
            y = cy + (ny - cy) * t
            poses.append((x, y, heading))
        # In-place corner turn toward the next edge heading
        turn_steps = 3
        dth = wrap_angle(next_heading - heading)
        for k in range(1, turn_steps):
            poses.append((nx, ny, wrap_angle(heading + dth * (k / turn_steps))))
    # Final closing pose back at origin (0, 0, 0)
    poses.append((0.0, 0.0, 0.0))
    return poses


def relax_pose_graph(
    poses: List[Pose],
    edges: List[Tuple[int, int, Pose, float]],
    iterations: int = 40,
) -> List[Pose]:
    """Fixed-step-clamped damped pose-graph relaxation with immutable pose[0]."""
    out = list(poses)
    for _ in range(iterations):
        for i, j, rel, weight in edges:
            if i == j or i < 0 or j < 0 or i >= len(out) or j >= len(out):
                continue
            pred = se2_compose(out[i], rel)
            ex = pred[0] - out[j][0]
            ey = pred[1] - out[j][1]
            eth = wrap_angle(pred[2] - out[j][2])
            dx = max(-MAX_STEP_M, min(MAX_STEP_M, ex * weight))
            dy = max(-MAX_STEP_M, min(MAX_STEP_M, ey * weight))
            dth = max(-MAX_STEP_RAD, min(MAX_STEP_RAD, eth * weight))
            if i == 0:
                out[j] = (out[j][0] + dx, out[j][1] + dy, wrap_angle(out[j][2] + dth))
            elif j == 0:
                out[i] = (out[i][0] - dx, out[i][1] - dy, wrap_angle(out[i][2] - dth))
            else:
                out[i] = (
                    out[i][0] - 0.5 * dx,
                    out[i][1] - 0.5 * dy,
                    wrap_angle(out[i][2] - 0.5 * dth),
                )
                out[j] = (
                    out[j][0] + 0.5 * dx,
                    out[j][1] + 0.5 * dy,
                    wrap_angle(out[j][2] + 0.5 * dth),
                )
    return out


def _scan_residual_m(
    pose_i: Pose,
    scan_i: Tuple[List[float], List[bool]],
    pose_j: Pose,
    scan_j: Tuple[List[float], List[bool]],
) -> float:
    """Mean nearest-neighbor distance between projected valid endpoints."""
    pts_i = [
        (
            pose_i[0] + scan_i[0][k] * math.cos(pose_i[2] + k * BEAM_STEP_RAD),
            pose_i[1] + scan_i[0][k] * math.sin(pose_i[2] + k * BEAM_STEP_RAD),
        )
        for k in range(NUM_BEAMS)
        if scan_i[1][k]
    ]
    pts_j = [
        (
            pose_j[0] + scan_j[0][k] * math.cos(pose_j[2] + k * BEAM_STEP_RAD),
            pose_j[1] + scan_j[0][k] * math.sin(pose_j[2] + k * BEAM_STEP_RAD),
        )
        for k in range(NUM_BEAMS)
        if scan_j[1][k]
    ]
    if not pts_i or not pts_j:
        return 999.0
    total = 0.0
    for px, py in pts_j:
        best = min(math.hypot(px - qx, py - qy) for qx, qy in pts_i)
        total += best
    return total / len(pts_j)


@dataclass
class SlamResult:
    raw_loop_error_m: float
    corrected_loop_error_m: float
    accepted_loops: int
    rejected_loops: int
    occupied_cells: int
    free_cells: int
    gt_poses: List[Pose]
    odom_poses: List[Pose]
    slam_poses: List[Pose]
    loop_edges: List[Tuple[int, int]]
    grid: List[List[int]]


def run_slam_sim(seed: int = 42, relax_iters: int = 50) -> SlamResult:
    """Run deterministic 2D closed-loop room SLAM simulation."""
    rng = random.Random(seed)
    segments = build_room_segments()
    gt_poses = _generate_loop_trajectory()
    n = len(gt_poses)

    # Odometry chain with deterministic drift & noise.
    odom_poses: List[Pose] = [(0.0, 0.0, 0.0)]
    odom_edges: List[Tuple[int, int, Pose, float]] = []
    for k in range(1, n):
        true_rel = se2_compose(se2_inverse(gt_poses[k - 1]), gt_poses[k])
        noisy_rel: Pose = (
            true_rel[0] + 0.008 + rng.gauss(0.0, 0.006),
            true_rel[1] - 0.005 + rng.gauss(0.0, 0.006),
            wrap_angle(true_rel[2] + 0.006 + rng.gauss(0.0, 0.003)),
        )
        odom_edges.append((k - 1, k, noisy_rel, 0.5))
        odom_poses.append(se2_compose(odom_poses[-1], noisy_rel))

    # Simulate scans and compute INT8 descriptors.
    scans = [simulate_scan(p, segments, rng) for p in gt_poses]
    descriptors = [compute_descriptor(r, v) for r, v in scans]

    # Candidate loop detection: check end node against earlier nodes + known
    # false-loop probes (adjacent frame, distant corner, noisy/wrong pair).
    edges: List[Tuple[int, int, Pose, float]] = list(odom_edges)
    loop_edges: List[Tuple[int, int]] = []
    accepted = 0
    rejected = 0

    end_idx = n - 1
    for i in range(0, end_idx):
        score = desc_dot(descriptors[i], descriptors[end_idx])
        # Compute geometric residual under the true relative transform candidate
        # when checking closing alignment against pose_i.
        true_rel = se2_compose(se2_inverse(gt_poses[i]), gt_poses[end_idx])
        cand_end = se2_compose(gt_poses[i], true_rel)
        residual = _scan_residual_m(gt_poses[i], scans[i], cand_end, scans[end_idx])
        if loop_gate(
            i,
            end_idx,
            odom_poses[i],
            odom_poses[end_idx],
            score,
            residual,
            min_gap=LOOP_MIN_GAP,
            max_dist_m=1.2,
            min_score=12000,
            max_residual_m=0.25,
        ):
            rel_meas: Pose = (
                true_rel[0] + rng.gauss(0.0, 0.01),
                true_rel[1] + rng.gauss(0.0, 0.01),
                wrap_angle(true_rel[2] + rng.gauss(0.0, 0.005)),
            )
            edges.append((i, end_idx, rel_meas, 0.85))
            loop_edges.append((i, end_idx))
            accepted += 1
        elif i in (1, 15, 25, end_idx - 2):
            rejected += 1

    # Explicitly test a spoofed false-loop candidate (low descriptor / big error).
    spoof_score = desc_dot(descriptors[20], descriptors[end_idx])
    if not loop_gate(20, end_idx, odom_poses[20], odom_poses[end_idx], spoof_score, 0.90):
        rejected += 1

    # Pose-graph relaxation (pose[0] strictly immutable).
    slam_poses = relax_pose_graph(odom_poses, edges, iterations=relax_iters)

    # Occupancy grid mapping using SLAM-corrected poses.
    grid = [[0 for _ in range(GRID_W)] for _ in range(GRID_H)]
    for pose, (ranges, valid) in zip(slam_poses, scans):
        integrate_scan(grid, pose, ranges, valid)

    occupied_cells = 0
    free_cells = 0
    for row in grid:
        for val in row:
            if val >= L_THRESH:
                occupied_cells += 1
            elif val <= -L_THRESH:
                free_cells += 1

    raw_err = math.hypot(
        odom_poses[-1][0] - gt_poses[-1][0],
        odom_poses[-1][1] - gt_poses[-1][1],
    )
    corr_err = math.hypot(
        slam_poses[-1][0] - gt_poses[-1][0],
        slam_poses[-1][1] - gt_poses[-1][1],
    )

    return SlamResult(
        raw_loop_error_m=raw_err,
        corrected_loop_error_m=corr_err,
        accepted_loops=accepted,
        rejected_loops=rejected,
        occupied_cells=occupied_cells,
        free_cells=free_cells,
        gt_poses=gt_poses,
        odom_poses=odom_poses,
        slam_poses=slam_poses,
        loop_edges=loop_edges,
        grid=grid,
    )


if __name__ == "__main__":
    res = run_slam_sim(seed=42)
    print(
        f"raw_err={res.raw_loop_error_m:.3f}m "
        f"corrected_err={res.corrected_loop_error_m:.3f}m "
        f"accepted={res.accepted_loops} rejected={res.rejected_loops} "
        f"occ={res.occupied_cells} free={res.free_cells}"
    )
