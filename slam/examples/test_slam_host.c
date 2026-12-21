/* Host unit tests for slam_core.h (pure C99, 8 assert test suites). */
#include "slam_core.h"

#include <assert.h>
#include <stdio.h>

static void test_mmio_bounds_and_non_overlap(void) {
    /* LiDAR window must be exactly 64 B, above WDT, below USER_RAM. */
    assert(LIDAR_MMIO_BASE == 0x000542C0u);
    assert(LIDAR_MMIO_END == 0x00054300u);
    assert((LIDAR_MMIO_END - LIDAR_MMIO_BASE) == 64u);
    assert(SLAM_WDT_MMIO_BASE == 0x00054280u);
    assert(SLAM_WDT_MMIO_END <= LIDAR_MMIO_BASE);
    assert(LIDAR_MMIO_END < SLAM_USER_RAM_BASE);
    /* Register offsets stay inside the 64 B window and are 4-byte aligned. */
    assert((LIDAR_REG_WIN_DATA + 4u) <= (LIDAR_MMIO_END - LIDAR_MMIO_BASE));
    assert((LIDAR_REG_WIN_DATA % 4u) == 0u);
}

static void test_se2_wrap_identity_and_inverse(void) {
    /* Wrap range check: [-1800, 1799]. */
    assert(slam_wrap_d10(0) == 0);
    assert(slam_wrap_d10(1799) == 1799);
    assert(slam_wrap_d10(1800) == -1800);
    assert(slam_wrap_d10(-1800) == -1800);
    assert(slam_wrap_d10(-1801) == 1799);
    assert(slam_wrap_d10(3600) == 0);
    assert(slam_wrap_d10(-5400) == -1800);

    /* Trig LUT sanity matching Vol 4 ch 07. */
    assert(slam_sin_d10(0) == 0 && slam_cos_d10(0) == 1000);
    assert(slam_sin_d10(300) == 500 && slam_cos_d10(600) == 500);
    assert(slam_sin_d10(900) == 1000 && slam_cos_d10(900) == 0);
    assert(slam_sin_d10(-900) == -1000 && slam_cos_d10(1800) == -1000);

    /* Identity and compose(p, inverse(p)) roundtrip tolerance. */
    slam_pose_t id = { 0, 0, 0 };
    slam_pose_t samples[5] = {
        { 0, 0, 0 },
        { 1200, -450, 350 },
        { -800, 1500, 1275 },
        { 2500, 2100, -1423 },
        { -1350, -920, -1800 }
    };
    for (int i = 0; i < 5; ++i) {
        slam_pose_t p = samples[i];
        slam_pose_t r1 = slam_compose(p, id);
        slam_pose_t r2 = slam_compose(id, p);
        assert(r1.x_mm == p.x_mm && r1.y_mm == p.y_mm && r1.theta_d10 == p.theta_d10);
        assert(r2.x_mm == p.x_mm && r2.y_mm == p.y_mm && r2.theta_d10 == p.theta_d10);

        slam_pose_t inv = slam_inverse(p);
        slam_pose_t rt = slam_compose(p, inv);
        assert(slam_abs_i32(rt.x_mm) <= 5);
        assert(slam_abs_i32(rt.y_mm) <= 5);
        assert(slam_abs_i32(rt.theta_d10) == 0);
    }
}

static void test_scan_clamping_and_stale_timestamp(void) {
    slam_scan_t raw;
    slam_scan_t out;
    raw.timestamp_ms = 1000u;
    for (int i = 0; i < SLAM_NUM_BEAMS; ++i) {
        raw.ranges_mm[i] = 1200;
        raw.valid[i] = 1u;
    }
    raw.ranges_mm[0] = 20;     /* below min */
    raw.ranges_mm[1] = 5000;   /* above max */
    raw.ranges_mm[2] = 100;    /* exact min */
    raw.ranges_mm[3] = 3500;   /* exact max */
    raw.valid[4] = 0u;         /* explicitly invalid */

    assert(slam_filter_scan(&raw, &out, 900u, 1) == 1);
    assert(out.timestamp_ms == 1000u);
    assert(out.ranges_mm[0] == SLAM_RANGE_MIN_MM && out.valid[0] == 0u);
    assert(out.ranges_mm[1] == SLAM_RANGE_MAX_MM && out.valid[1] == 0u);
    assert(out.ranges_mm[2] == SLAM_RANGE_MIN_MM && out.valid[2] == 1u);
    assert(out.ranges_mm[3] == SLAM_RANGE_MAX_MM && out.valid[3] == 1u);
    assert(out.valid[4] == 0u);
    for (int i = 0; i < SLAM_NUM_BEAMS; ++i) {
        assert(out.ranges_mm[i] >= SLAM_RANGE_MIN_MM);
        assert(out.ranges_mm[i] <= SLAM_RANGE_MAX_MM);
    }

    /* Equal or older timestamps must be rejected. */
    assert(slam_filter_scan(&raw, &out, 1000u, 1) == 0);
    assert(slam_filter_scan(&raw, &out, 1500u, 1) == 0);
    /* Without a previous timestamp, initial scan is accepted. */
    assert(slam_filter_scan(&raw, &out, 5000u, 0) == 1);
}

static void test_log_odds_clamping_and_monotonicity(void) {
    int8_t v = 0;
    for (int i = 0; i < 30; ++i) {
        int8_t next = slam_log_odds_add(v, SLAM_L_HIT);
        assert(next >= v);
        assert(next <= SLAM_L_MAX);
        v = next;
    }
    assert(v == SLAM_L_MAX);

    for (int i = 0; i < 80; ++i) {
        int8_t next = slam_log_odds_add(v, SLAM_L_MISS);
        assert(next <= v);
        assert(next >= SLAM_L_MIN);
        v = next;
    }
    assert(v == SLAM_L_MIN);
}

static void test_bresenham_bounds_and_placement(void) {
    slam_grid_t g;
    slam_grid_init(&g, -4000, -4000);

    /* Horizontal ray inside grid: (10, 20) -> (15, 20). */
    int32_t upd = slam_raycast_bresenham(&g, 10, 20, 15, 20, 1);
    assert(upd == 6);
    for (int x = 10; x < 15; ++x) {
        assert(g.cells[20][x] == SLAM_L_MISS);
    }
    assert(g.cells[20][15] == SLAM_L_HIT);

    /* Out-of-bounds ray from (-10, 40) to (100, 40) must not crash or corrupt. */
    upd = slam_raycast_bresenham(&g, -10, 40, 100, 40, 1);
    assert(upd == SLAM_GRID_W);
    for (int x = 0; x < SLAM_GRID_W; ++x) {
        assert(g.cells[40][x] == SLAM_L_MISS);
    }

    /* Check no unrelated row was modified. */
    for (int x = 0; x < SLAM_GRID_W; ++x) {
        assert(g.cells[0][x] == 0);
        assert(g.cells[SLAM_GRID_H - 1][x] == 0);
    }
}

static void test_csm_recovers_shifted_pose(void) {
    slam_grid_t g;
    slam_grid_init(&g, -4000, -4000);

    /* Build a synthetic rectangular room wall directly on the grid:
     * x in [-2000, 2000] mm (cells 20..60), y in [-1500, 2000] mm (cells 25..60).
     */
    for (int cx = 20; cx <= 60; ++cx) {
        g.cells[25][cx] = SLAM_L_MAX;
        g.cells[60][cx] = SLAM_L_MAX;
    }
    for (int cy = 25; cy <= 60; ++cy) {
        g.cells[cy][20] = SLAM_L_MAX;
        g.cells[cy][60] = SLAM_L_MAX;
    }

    /* Generate a synthetic scan from true pose (0, 0, 0) against the box walls. */
    slam_scan_t scan;
    scan.timestamp_ms = 200u;
    for (int i = 0; i < SLAM_NUM_BEAMS; ++i) {
        int32_t ang = i * SLAM_BEAM_STEP_D10;
        int32_t c = slam_cos_d10(ang);
        int32_t s = slam_sin_d10(ang);
        int32_t best_r = SLAM_RANGE_MAX_MM;
        if (c > 0) {
            int32_t r = (2000 * SLAM_TRIG_SCALE) / c;
            if (r < best_r) best_r = r;
        } else if (c < 0) {
            int32_t r = (-2000 * SLAM_TRIG_SCALE) / c;
            if (r < best_r) best_r = r;
        }
        if (s > 0) {
            int32_t r = (2000 * SLAM_TRIG_SCALE) / s;
            if (r < best_r) best_r = r;
        } else if (s < 0) {
            int32_t r = (-1500 * SLAM_TRIG_SCALE) / s;
            if (r < best_r) best_r = r;
        }
        scan.ranges_mm[i] = slam_clamp_i32(best_r, SLAM_RANGE_MIN_MM, SLAM_RANGE_MAX_MM);
        scan.valid[i] = 1u;
    }

    /* Perturb prior by (+200 mm, -100 mm, +3.0 deg) inside CSM window. */
    slam_pose_t prior = { 200, -100, 30 };
    slam_pose_t est = { 0, 0, 0 };
    int32_t prior_score = slam_csm_score(&g, prior, &scan);
    int32_t best_score = slam_csm_match(&g, prior, &scan, &est);

    assert(best_score > prior_score);
    assert(est.x_mm == 0);
    assert(est.y_mm == 0);
    assert(est.theta_d10 == 0);
}

static void test_descriptor_and_loop_rejection_gate(void) {
    slam_scan_t s_a;
    slam_scan_t s_b;
    s_a.timestamp_ms = 100u;
    s_b.timestamp_ms = 500u;
    for (int i = 0; i < SLAM_NUM_BEAMS; ++i) {
        /* Asymmetric profile for s_a; inverted/shifted profile for s_b. */
        s_a.ranges_mm[i] = (i < 18) ? 2600 : 900;
        s_b.ranges_mm[i] = (i < 18) ? 900 : 2600;
        s_a.valid[i] = 1u;
        s_b.valid[i] = 1u;
    }

    slam_desc_t d_a;
    slam_desc_t d_b;
    slam_compute_descriptor(&s_a, &d_a);
    slam_compute_descriptor(&s_b, &d_b);

    int32_t self_score = slam_desc_dot(&d_a, &d_a);
    int32_t cross_score = slam_desc_dot(&d_a, &d_b);
    assert(self_score > 10000);
    assert(cross_score < 0);
    assert(self_score > cross_score);

    slam_pose_t p0 = { 0, 0, 0 };
    slam_pose_t p_near = { 120, -90, 20 };
    slam_pose_t p_far = { 2500, 1500, 0 };

    /* Valid loop passes all gates. */
    assert(slam_loop_gate(0, 20, p0, p_near, self_score, 80, 10, 800, 10000, 250) == 1);
    /* Adjacent frames rejected (temporal gap < 10). */
    assert(slam_loop_gate(0, 5, p0, p_near, self_score, 80, 10, 800, 10000, 250) == 0);
    /* Out-of-range pose rejected. */
    assert(slam_loop_gate(0, 20, p0, p_far, self_score, 80, 10, 800, 10000, 250) == 0);
    /* Low descriptor score rejected. */
    assert(slam_loop_gate(0, 20, p0, p_near, cross_score, 80, 10, 800, 10000, 250) == 0);
    /* Excessive geometric residual rejected. */
    assert(slam_loop_gate(0, 20, p0, p_near, self_score, 600, 10, 800, 10000, 250) == 0);
}

static void test_pose_graph_relax_and_map_crc(void) {
    /* Square loop with drift on pose[4]: should return near (0, 0, 0). */
    slam_pose_t poses[5] = {
        {    0,    0,    0 },
        { 1000,   40,  900 },
        {  980, 1060, 1800 },
        {  -60, 1080, -900 },
        {  260, -180,  120 }  /* drifted closure node */
    };
    slam_edge_t edges[5] = {
        { 0, 1, { 1000,    0,  900 }, 500 },
        { 1, 2, { 1000,    0,  900 }, 500 },
        { 2, 3, { 1000,    0,  900 }, 500 },
        { 3, 4, { 1000,    0,  900 }, 500 },
        { 0, 4, {    0,    0,    0 }, 700 }
    };

    int64_t err_before = (int64_t)poses[4].x_mm * poses[4].x_mm +
                         (int64_t)poses[4].y_mm * poses[4].y_mm;
    slam_pose_graph_relax(poses, 5u, edges, 5u, 40);
    int64_t err_after = (int64_t)poses[4].x_mm * poses[4].x_mm +
                        (int64_t)poses[4].y_mm * poses[4].y_mm;

    /* Anchor pose[0] strictly immutable. */
    assert(poses[0].x_mm == 0);
    assert(poses[0].y_mm == 0);
    assert(poses[0].theta_d10 == 0);
    /* Closure error drops sharply. */
    assert(err_after < err_before / 10);

    /* Standard CRC-16-CCITT check vector: "123456789" -> 0x29B1. */
    const uint8_t vec[9] = { '1','2','3','4','5','6','7','8','9' };
    assert(slam_crc16_ccitt(vec, sizeof(vec)) == 0x29B1u);

    /* Map CRC tamper detection. */
    slam_grid_t g;
    slam_grid_init(&g, -4000, -4000);
    g.cells[10][10] = SLAM_L_HIT;
    uint16_t crc0 = slam_map_crc(&g);
    g.cells[42][17] ^= 0x01;
    uint16_t crc1 = slam_map_crc(&g);
    assert(crc0 != crc1);
    g.cells[42][17] ^= 0x01;
    assert(slam_map_crc(&g) == crc0);
}

int main(void) {
    test_mmio_bounds_and_non_overlap();
    test_se2_wrap_identity_and_inverse();
    test_scan_clamping_and_stale_timestamp();
    test_log_odds_clamping_and_monotonicity();
    test_bresenham_bounds_and_placement();
    test_csm_recovers_shifted_pose();
    test_descriptor_and_loop_rejection_gate();
    test_pose_graph_relax_and_map_crc();
    printf("All 8 SLAM C99 host test suites passed.\n");
    return 0;
}
