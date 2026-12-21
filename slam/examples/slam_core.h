/* Freestanding C99 2D fixed-point SLAM core.
 *
 * Matches the Lean 4 contracts in books/nand2ai/slam/:
 *   - 11th MMIO window (LiDAR 0x000542C0..0x000542FF, 64 B)
 *   - Fixed-point SE(2) (mm, 0.1 deg, sin/cos LUT scaled by 1000)
 *   - 36-beam scan clamping & monotonic timestamp check
 *   - 80x80 occupancy grid with clamped log-odds & bounds-checked Bresenham
 *   - Bounded correlative scan matching (CSM)
 *   - INT8 16-bin polar descriptor & false-loop rejection gate
 *   - Anchor-immutable, step-clamped 2D pose-graph relaxation
 *   - CRC-16-CCITT (poly 0x1021, init 0xFFFF) map integrity checksum
 *
 * Headers: <stdint.h> and <stddef.h> only (no FPU, no libc math, no malloc).
 */
#ifndef SLAM_CORE_H
#define SLAM_CORE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------- MMIO address contract (matches hw-cpu / sw / robotics) ---------- */

#define SLAM_WDT_MMIO_BASE   0x00054280u
#define SLAM_WDT_MMIO_END    0x000542C0u  /* exclusive: 0x00054280..0x000542BF */

#define LIDAR_MMIO_BASE      0x000542C0u
#define LIDAR_MMIO_END       0x00054300u  /* exclusive: 0x000542C0..0x000542FF (64 B) */

#define SLAM_USER_RAM_BASE   0x00100000u

/* Register offsets relative to LIDAR_MMIO_BASE */
#define LIDAR_REG_CTRL       0x00u
#define LIDAR_REG_STATUS     0x04u
#define LIDAR_REG_TIMESTAMP  0x08u
#define LIDAR_REG_BEAM_COUNT 0x0Cu
#define LIDAR_REG_RANGE_MIN  0x10u
#define LIDAR_REG_RANGE_MAX  0x14u
#define LIDAR_REG_WIN_IDX    0x18u
#define LIDAR_REG_WIN_DATA   0x1Cu

/* ---------- Fixed-point units & integer helpers ---------- */

#define SLAM_PI_D10          1800
#define SLAM_TWO_PI_D10      3600
#define SLAM_TRIG_SCALE      1000

static inline int32_t slam_clamp_i32(int32_t x, int32_t lo, int32_t hi) {
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

static inline int32_t slam_abs_i32(int32_t x) {
    return (x < 0) ? -x : x;
}

static inline int32_t slam_div_round_i64(int64_t num, int64_t den) {
    if (den <= 0) {
        return 0;
    }
    if (num >= 0) {
        return (int32_t)((num + den / 2) / den);
    }
    return (int32_t)((num - den / 2) / den);
}

/* Euclidean floor division for positive divisor den. */
static inline int32_t slam_floor_div_i32(int32_t num, int32_t den) {
    int32_t q = num / den;
    int32_t r = num % den;
    if (r < 0) {
        q -= 1;
    }
    return q;
}

/* Normalize angle in 0.1 deg units into [-1800, 1799]. */
static inline int32_t slam_wrap_d10(int32_t deg10) {
    int32_t r = (deg10 + SLAM_PI_D10) % SLAM_TWO_PI_D10;
    if (r < 0) {
        r += SLAM_TWO_PI_D10;
    }
    return r - SLAM_PI_D10;
}

/* First-quadrant 1-deg sin LUT scaled by 1000 (182 B, matches Vol 4 ch 07). */
static const int16_t SLAM_SIN_LUT_Q1[91] = {
       0,  17,  35,  52,  70,  87, 105, 122, 139, 156,
     174, 191, 208, 225, 242, 259, 276, 292, 309, 326,
     342, 358, 375, 391, 407, 423, 438, 454, 469, 485,
     500, 515, 530, 545, 559, 574, 588, 602, 616, 629,
     643, 656, 669, 682, 695, 707, 719, 731, 743, 755,
     766, 777, 788, 799, 809, 819, 829, 839, 848, 857,
     866, 875, 883, 891, 899, 906, 914, 921, 927, 934,
     940, 946, 951, 956, 961, 966, 970, 974, 978, 982,
     985, 988, 990, 993, 995, 996, 998, 999, 999,1000,
    1000
};

/* Interpolated first-quadrant sine for a_d10 in [0, 900], returns [0, 1000]. */
static inline int32_t slam_sin_q1_d10(int32_t a_d10) {
    if (a_d10 <= 0) {
        return 0;
    }
    if (a_d10 >= 900) {
        return SLAM_TRIG_SCALE;
    }
    int32_t idx = a_d10 / 10;
    int32_t rem = a_d10 % 10;
    int32_t v0 = (int32_t)SLAM_SIN_LUT_Q1[idx];
    int32_t v1 = (int32_t)SLAM_SIN_LUT_Q1[idx + 1];
    return v0 + ((v1 - v0) * rem) / 10;
}

static inline int32_t slam_sin_d10(int32_t deg10) {
    int32_t a = slam_wrap_d10(deg10);
    int32_t sign = 1;
    if (a < 0) {
        sign = -1;
        a = -a;
    }
    if (a > 900) {
        a = 1800 - a;
    }
    return sign * slam_sin_q1_d10(a);
}

static inline int32_t slam_cos_d10(int32_t deg10) {
    return slam_sin_d10(deg10 + 900);
}

/* ---------- Fixed-point SE(2) group ---------- */

typedef struct {
    int32_t x_mm;
    int32_t y_mm;
    int32_t theta_d10; /* [-1800, 1799] */
} slam_pose_t;

static inline slam_pose_t slam_compose(slam_pose_t a, slam_pose_t b) {
    int32_t c = slam_cos_d10(a.theta_d10);
    int32_t s = slam_sin_d10(a.theta_d10);
    int64_t dx = (int64_t)c * (int64_t)b.x_mm - (int64_t)s * (int64_t)b.y_mm;
    int64_t dy = (int64_t)s * (int64_t)b.x_mm + (int64_t)c * (int64_t)b.y_mm;
    slam_pose_t out;
    out.x_mm = a.x_mm + slam_div_round_i64(dx, SLAM_TRIG_SCALE);
    out.y_mm = a.y_mm + slam_div_round_i64(dy, SLAM_TRIG_SCALE);
    out.theta_d10 = slam_wrap_d10(a.theta_d10 + b.theta_d10);
    return out;
}

static inline slam_pose_t slam_inverse(slam_pose_t p) {
    int32_t c = slam_cos_d10(p.theta_d10);
    int32_t s = slam_sin_d10(p.theta_d10);
    int64_t nx = -(int64_t)c * (int64_t)p.x_mm - (int64_t)s * (int64_t)p.y_mm;
    int64_t ny =  (int64_t)s * (int64_t)p.x_mm - (int64_t)c * (int64_t)p.y_mm;
    slam_pose_t out;
    out.x_mm = slam_div_round_i64(nx, SLAM_TRIG_SCALE);
    out.y_mm = slam_div_round_i64(ny, SLAM_TRIG_SCALE);
    out.theta_d10 = slam_wrap_d10(-p.theta_d10);
    return out;
}

/* ---------- 2D LiDAR scan contract ---------- */

#define SLAM_NUM_BEAMS       36
#define SLAM_BEAM_STEP_D10   100   /* 10.0 deg */
#define SLAM_RANGE_MIN_MM    100
#define SLAM_RANGE_MAX_MM    3500

typedef struct {
    uint32_t timestamp_ms;
    int32_t ranges_mm[SLAM_NUM_BEAMS];
    uint8_t valid[SLAM_NUM_BEAMS];
} slam_scan_t;

/* Clamps every beam to [SLAM_RANGE_MIN_MM, SLAM_RANGE_MAX_MM] and marks
 * out-of-range beams invalid. Rejects stale/non-monotonic timestamps when
 * have_prev_ts != 0. Returns 1 if accepted, 0 if rejected.
 */
static inline int slam_filter_scan(const slam_scan_t *raw,
                                   slam_scan_t *out,
                                   uint32_t prev_ts_ms,
                                   int have_prev_ts) {
    if (raw == NULL || out == NULL) {
        return 0;
    }
    if (have_prev_ts && raw->timestamp_ms <= prev_ts_ms) {
        return 0;
    }
    out->timestamp_ms = raw->timestamp_ms;
    for (int i = 0; i < SLAM_NUM_BEAMS; ++i) {
        int32_t r = raw->ranges_mm[i];
        int in_range = (r >= SLAM_RANGE_MIN_MM && r <= SLAM_RANGE_MAX_MM);
        if (r < SLAM_RANGE_MIN_MM) {
            r = SLAM_RANGE_MIN_MM;
        } else if (r > SLAM_RANGE_MAX_MM) {
            r = SLAM_RANGE_MAX_MM;
        }
        out->ranges_mm[i] = r;
        out->valid[i] = (uint8_t)((raw->valid[i] != 0u && in_range) ? 1u : 0u);
    }
    return 1;
}

/* ---------- 2D occupancy grid & integer Bresenham raycasting ---------- */

#define SLAM_GRID_W          80
#define SLAM_GRID_H          80
#define SLAM_CELL_MM         100

#define SLAM_L_MIN           ((int8_t)-100)
#define SLAM_L_MAX           ((int8_t)100)
#define SLAM_L_HIT           ((int8_t)12)
#define SLAM_L_MISS          ((int8_t)-4)
#define SLAM_L_THRESH        ((int8_t)25)

typedef struct {
    int32_t origin_x_mm;
    int32_t origin_y_mm;
    int8_t cells[SLAM_GRID_H][SLAM_GRID_W];
} slam_grid_t;

static inline void slam_grid_init(slam_grid_t *g,
                                  int32_t origin_x_mm,
                                  int32_t origin_y_mm) {
    if (g == NULL) {
        return;
    }
    g->origin_x_mm = origin_x_mm;
    g->origin_y_mm = origin_y_mm;
    for (int y = 0; y < SLAM_GRID_H; ++y) {
        for (int x = 0; x < SLAM_GRID_W; ++x) {
            g->cells[y][x] = 0;
        }
    }
}

static inline int8_t slam_log_odds_add(int8_t cur, int8_t delta) {
    int32_t v = (int32_t)cur + (int32_t)delta;
    if (v < (int32_t)SLAM_L_MIN) {
        return SLAM_L_MIN;
    }
    if (v > (int32_t)SLAM_L_MAX) {
        return SLAM_L_MAX;
    }
    return (int8_t)v;
}

static inline int slam_cell_in_bounds(int32_t cx, int32_t cy) {
    return (cx >= 0 && cx < SLAM_GRID_W && cy >= 0 && cy < SLAM_GRID_H);
}

static inline int slam_world_to_cell(const slam_grid_t *g,
                                     int32_t x_mm,
                                     int32_t y_mm,
                                     int32_t *cx,
                                     int32_t *cy) {
    int32_t gx = slam_floor_div_i32(x_mm - g->origin_x_mm, SLAM_CELL_MM);
    int32_t gy = slam_floor_div_i32(y_mm - g->origin_y_mm, SLAM_CELL_MM);
    if (cx != NULL) {
        *cx = gx;
    }
    if (cy != NULL) {
        *cy = gy;
    }
    return slam_cell_in_bounds(gx, gy);
}

/* Integer-only, bounds-checked Bresenham raycaster in cell coordinates.
 * Interior cells receive SLAM_L_MISS; endpoint (x1, y1) receives SLAM_L_HIT
 * when mark_hit != 0. Returns number of in-bounds cells updated.
 */
static inline int32_t slam_raycast_bresenham(slam_grid_t *g,
                                             int32_t x0,
                                             int32_t y0,
                                             int32_t x1,
                                             int32_t y1,
                                             int mark_hit) {
    if (g == NULL) {
        return 0;
    }
    int32_t dx = slam_abs_i32(x1 - x0);
    int32_t dy = slam_abs_i32(y1 - y0);
    int32_t sx = (x0 < x1) ? 1 : -1;
    int32_t sy = (y0 < y1) ? 1 : -1;
    int32_t err = dx - dy;
    int32_t max_steps = ((dx > dy) ? dx : dy) + 1;
    int32_t updated = 0;

    int32_t x = x0;
    int32_t y = y0;
    for (int32_t step = 0; step < max_steps; ++step) {
        int is_end = (x == x1 && y == y1);
        if (slam_cell_in_bounds(x, y)) {
            if (is_end) {
                if (mark_hit) {
                    g->cells[y][x] = slam_log_odds_add(g->cells[y][x], SLAM_L_HIT);
                    updated += 1;
                }
            } else {
                g->cells[y][x] = slam_log_odds_add(g->cells[y][x], SLAM_L_MISS);
                updated += 1;
            }
        }
        if (is_end) {
            break;
        }
        int32_t e2 = err * 2;
        if (e2 > -dy) {
            err -= dy;
            x += sx;
        }
        if (e2 < dx) {
            err += dx;
            y += sy;
        }
    }
    return updated;
}

static inline void slam_integrate_scan(slam_grid_t *g,
                                       slam_pose_t pose,
                                       const slam_scan_t *scan) {
    if (g == NULL || scan == NULL) {
        return;
    }
    int32_t cx0 = 0;
    int32_t cy0 = 0;
    (void)slam_world_to_cell(g, pose.x_mm, pose.y_mm, &cx0, &cy0);
    for (int i = 0; i < SLAM_NUM_BEAMS; ++i) {
        if (!scan->valid[i]) {
            continue;
        }
        int32_t ang = slam_wrap_d10(pose.theta_d10 + i * SLAM_BEAM_STEP_D10);
        int32_t ex = pose.x_mm + slam_div_round_i64(
            (int64_t)scan->ranges_mm[i] * (int64_t)slam_cos_d10(ang),
            SLAM_TRIG_SCALE);
        int32_t ey = pose.y_mm + slam_div_round_i64(
            (int64_t)scan->ranges_mm[i] * (int64_t)slam_sin_d10(ang),
            SLAM_TRIG_SCALE);
        int32_t cx1 = 0;
        int32_t cy1 = 0;
        int in_b = slam_world_to_cell(g, ex, ey, &cx1, &cy1);
        (void)slam_raycast_bresenham(g, cx0, cy0, cx1, cy1, in_b);
    }
}

/* ---------- Correlative Scan Matching (CSM) ---------- */

static inline int32_t slam_csm_score(const slam_grid_t *g,
                                     slam_pose_t pose,
                                     const slam_scan_t *scan) {
    int32_t score = 0;
    for (int i = 0; i < SLAM_NUM_BEAMS; ++i) {
        if (!scan->valid[i]) {
            continue;
        }
        int32_t ang = slam_wrap_d10(pose.theta_d10 + i * SLAM_BEAM_STEP_D10);
        int32_t ex = pose.x_mm + slam_div_round_i64(
            (int64_t)scan->ranges_mm[i] * (int64_t)slam_cos_d10(ang),
            SLAM_TRIG_SCALE);
        int32_t ey = pose.y_mm + slam_div_round_i64(
            (int64_t)scan->ranges_mm[i] * (int64_t)slam_sin_d10(ang),
            SLAM_TRIG_SCALE);
        int32_t cx = 0;
        int32_t cy = 0;
        if (slam_world_to_cell(g, ex, ey, &cx, &cy)) {
            score += (int32_t)g->cells[cy][cx];
        }
    }
    return score;
}

/* Bounded correlative scan match over:
 *   dx, dy in {-2, -1, 0, 1, 2} cells (step = SLAM_CELL_MM = 100 mm)
 *   dth    in {-60, -30, 0, 30, 60} d10 (-6 deg .. +6 deg)
 * Writes best pose into *best_pose (if non-NULL) and returns its integer score.
 */
static inline int32_t slam_csm_match(const slam_grid_t *g,
                                     slam_pose_t prior,
                                     const slam_scan_t *scan,
                                     slam_pose_t *best_pose) {
    static const int32_t DTH_OFFSETS[5] = { -60, -30, 0, 30, 60 };
    slam_pose_t best = prior;
    int32_t best_score = slam_csm_score(g, prior, scan);

    for (int ti = 0; ti < 5; ++ti) {
        int32_t th = slam_wrap_d10(prior.theta_d10 + DTH_OFFSETS[ti]);
        for (int dy = -2; dy <= 2; ++dy) {
            for (int dx = -2; dx <= 2; ++dx) {
                slam_pose_t cand;
                cand.x_mm = prior.x_mm + dx * SLAM_CELL_MM;
                cand.y_mm = prior.y_mm + dy * SLAM_CELL_MM;
                cand.theta_d10 = th;
                int32_t sc = slam_csm_score(g, cand, scan);
                if (sc > best_score) {
                    best_score = sc;
                    best = cand;
                }
            }
        }
    }
    if (best_pose != NULL) {
        *best_pose = best;
    }
    return best_score;
}

/* ---------- INT8 polar descriptor & false-loop rejection gate ---------- */

#define SLAM_DESC_BINS       16
#define SLAM_LOOP_MIN_GAP    10

typedef struct {
    int8_t bins[SLAM_DESC_BINS];
} slam_desc_t;

static inline void slam_compute_descriptor(const slam_scan_t *scan,
                                           slam_desc_t *out) {
    if (scan == NULL || out == NULL) {
        return;
    }
    int32_t sums[SLAM_DESC_BINS];
    int32_t cnts[SLAM_DESC_BINS];
    int32_t avgs[SLAM_DESC_BINS];
    for (int b = 0; b < SLAM_DESC_BINS; ++b) {
        sums[b] = 0;
        cnts[b] = 0;
        avgs[b] = 0;
        out->bins[b] = 0;
    }

    for (int i = 0; i < SLAM_NUM_BEAMS; ++i) {
        if (!scan->valid[i]) {
            continue;
        }
        int b = (i * SLAM_DESC_BINS) / SLAM_NUM_BEAMS;
        if (b >= SLAM_DESC_BINS) {
            b = SLAM_DESC_BINS - 1;
        }
        sums[b] += scan->ranges_mm[i];
        cnts[b] += 1;
    }

    int32_t total = 0;
    int32_t active = 0;
    for (int b = 0; b < SLAM_DESC_BINS; ++b) {
        if (cnts[b] > 0) {
            avgs[b] = sums[b] / cnts[b];
            total += avgs[b];
            active += 1;
        }
    }
    if (active == 0) {
        return;
    }
    int32_t mean = total / active;

    int32_t max_abs = 0;
    for (int b = 0; b < SLAM_DESC_BINS; ++b) {
        if (cnts[b] > 0) {
            int32_t diff = avgs[b] - mean;
            int32_t ad = slam_abs_i32(diff);
            if (ad > max_abs) {
                max_abs = ad;
            }
        }
    }
    if (max_abs == 0) {
        return;
    }
    for (int b = 0; b < SLAM_DESC_BINS; ++b) {
        if (cnts[b] > 0) {
            int32_t diff = avgs[b] - mean;
            int32_t q = (diff * 127) / max_abs;
            out->bins[b] = (int8_t)slam_clamp_i32(q, -127, 127);
        } else {
            out->bins[b] = 0;
        }
    }
}

static inline int32_t slam_desc_dot(const slam_desc_t *a, const slam_desc_t *b) {
    if (a == NULL || b == NULL) {
        return 0;
    }
    int32_t acc = 0;
    for (int i = 0; i < SLAM_DESC_BINS; ++i) {
        acc += (int32_t)a->bins[i] * (int32_t)b->bins[i];
    }
    return acc;
}

/* False-loop rejection gate. Returns 1 iff all 4 checks pass:
 *   1. Temporal gap: |idx_j - idx_i| >= min_gap (enforced >= SLAM_LOOP_MIN_GAP)
 *   2. Spatial radius: dist(pose_i, pose_j)^2 <= max_dist_mm^2
 *   3. Descriptor score: desc_score >= min_score
 *   4. Geometric residual: 0 <= geom_residual_mm <= max_residual_mm
 */
static inline int slam_loop_gate(int32_t idx_i,
                                 int32_t idx_j,
                                 slam_pose_t pose_i,
                                 slam_pose_t pose_j,
                                 int32_t desc_score,
                                 int32_t geom_residual_mm,
                                 int32_t min_gap,
                                 int32_t max_dist_mm,
                                 int32_t min_score,
                                 int32_t max_residual_mm) {
    int32_t req_gap = (min_gap < SLAM_LOOP_MIN_GAP) ? SLAM_LOOP_MIN_GAP : min_gap;
    if (slam_abs_i32(idx_j - idx_i) < req_gap) {
        return 0;
    }
    if (max_dist_mm < 0) {
        return 0;
    }
    int64_t dx = (int64_t)pose_j.x_mm - (int64_t)pose_i.x_mm;
    int64_t dy = (int64_t)pose_j.y_mm - (int64_t)pose_i.y_mm;
    int64_t dist_sq = dx * dx + dy * dy;
    int64_t max_sq = (int64_t)max_dist_mm * (int64_t)max_dist_mm;
    if (dist_sq > max_sq) {
        return 0;
    }
    if (desc_score < min_score) {
        return 0;
    }
    if (geom_residual_mm < 0 || geom_residual_mm > max_residual_mm) {
        return 0;
    }
    return 1;
}

/* ---------- Bounded fixed-point 2D pose-graph relaxation ---------- */

#define SLAM_MAX_STEP_MM     40
#define SLAM_MAX_STEP_D10    30

typedef struct {
    int32_t from;
    int32_t to;
    slam_pose_t rel;
    int32_t weight_milli; /* 1..1000 damping weight */
} slam_edge_t;

static inline void slam_pose_graph_relax(slam_pose_t *poses,
                                         size_t num_poses,
                                         const slam_edge_t *edges,
                                         size_t num_edges,
                                         int32_t iterations) {
    if (poses == NULL || edges == NULL || num_poses < 2U || iterations <= 0) {
        return;
    }
    for (int32_t it = 0; it < iterations; ++it) {
        for (size_t e = 0; e < num_edges; ++e) {
            int32_t i = edges[e].from;
            int32_t j = edges[e].to;
            if (i < 0 || j < 0 || (size_t)i >= num_poses ||
                (size_t)j >= num_poses || i == j) {
                continue;
            }
            int32_t w = slam_clamp_i32(edges[e].weight_milli, 0, 1000);
            if (w == 0) {
                continue;
            }
            slam_pose_t pred = slam_compose(poses[i], edges[e].rel);
            int32_t ex = pred.x_mm - poses[j].x_mm;
            int32_t ey = pred.y_mm - poses[j].y_mm;
            int32_t eth = slam_wrap_d10(pred.theta_d10 - poses[j].theta_d10);

            int32_t dx = slam_clamp_i32(
                (int32_t)(((int64_t)ex * w) / 1000),
                -SLAM_MAX_STEP_MM, SLAM_MAX_STEP_MM);
            int32_t dy = slam_clamp_i32(
                (int32_t)(((int64_t)ey * w) / 1000),
                -SLAM_MAX_STEP_MM, SLAM_MAX_STEP_MM);
            int32_t dth = slam_clamp_i32(
                (int32_t)(((int64_t)eth * w) / 1000),
                -SLAM_MAX_STEP_D10, SLAM_MAX_STEP_D10);

            if (i == 0) {
                /* Anchor pose[0] is strictly immutable. */
                poses[j].x_mm += dx;
                poses[j].y_mm += dy;
                poses[j].theta_d10 = slam_wrap_d10(poses[j].theta_d10 + dth);
            } else if (j == 0) {
                poses[i].x_mm -= dx;
                poses[i].y_mm -= dy;
                poses[i].theta_d10 = slam_wrap_d10(poses[i].theta_d10 - dth);
            } else {
                int32_t hx = dx / 2;
                int32_t hy = dy / 2;
                int32_t hth = dth / 2;
                poses[i].x_mm -= hx;
                poses[i].y_mm -= hy;
                poses[i].theta_d10 = slam_wrap_d10(poses[i].theta_d10 - hth);
                poses[j].x_mm += (dx - hx);
                poses[j].y_mm += (dy - hy);
                poses[j].theta_d10 = slam_wrap_d10(poses[j].theta_d10 + (dth - hth));
            }
        }
    }
}

/* ---------- CRC-16-CCITT (poly 0x1021, init 0xFFFF, matches Vol 4 11c) ---------- */

static inline uint16_t slam_crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFu;
    if (data == NULL) {
        return crc;
    }
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int b = 0; b < 8; ++b) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

static inline uint16_t slam_map_crc(const slam_grid_t *g) {
    if (g == NULL) {
        return 0xFFFFu;
    }
    return slam_crc16_ccitt(
        (const uint8_t *)&g->cells[0][0],
        (size_t)(SLAM_GRID_H * SLAM_GRID_W));
}

#ifdef __cplusplus
}
#endif

#endif /* SLAM_CORE_H */
