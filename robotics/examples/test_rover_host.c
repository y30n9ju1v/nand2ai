/* Host unit tests for rover_control.h (pure C99, zero external deps). */
#include "rover_control.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void test_estop_override_and_wdt(void) {
    RoverPwm pwm = { .left = 500, .right = -400, .period = 1000 };
    rover_pwm_apply(&pwm, 850, 900, true);
    assert(pwm.left == 0);
    assert(pwm.right == 0);

    rover_pwm_apply(&pwm, 1500, -1500, false);
    assert(pwm.left == 1000);
    assert(pwm.right == -1000);

    RoverWdt wdt = { .limit = 10U, .counter = 0U, .expired = false };
    for (uint32_t i = 0; i < 9U; ++i) {
        assert(!rover_wdt_tick(&wdt));
    }
    assert(rover_wdt_tick(&wdt));
    assert(wdt.expired);
    /* Once expired, kick must not clear expiration. */
    rover_wdt_kick(&wdt);
    assert(wdt.expired);
    assert(rover_wdt_tick(&wdt));
}

static void test_pid_antiwindup_and_dt_guard(void) {
    RoverPidCfg cfg = {
        .kp = 1200, .ki = 200, .kd = 50, .scale = 1000,
        .out_min = -1000, .out_max = 1000,
        .integ_min = -2000, .integ_max = 2000,
        .dt_min_ms = 10, .dt_max_ms = 40,
        .d_alpha = 700
    };
    RoverPidState st = { 0 };

    /* Drive huge positive error to saturate output; integral must stay frozen
     * at 0 while saturated in the positive direction. */
    int32_t out = 0;
    for (int i = 0; i < 50; ++i) {
        out = rover_pid_step(&cfg, &st, 5000, 0, 20);
        assert(out >= cfg.out_min && out <= cfg.out_max);
    }
    assert(out == 1000);
    assert(st.integral >= cfg.integ_min && st.integral <= cfg.integ_max);
    assert(st.integral == 0);

    /* Anomalous dt is rejected without changing last_out or blowing up D. */
    int32_t prev = st.last_out;
    int32_t bad_out = rover_pid_step(&cfg, &st, 5000, 100, 0);
    assert(bad_out == prev);
    assert(st.dt_faults == 1U);
    bad_out = rover_pid_step(&cfg, &st, 5000, 100, 500);
    assert(bad_out == prev);
    assert(st.dt_faults == 2U);

    /* Reversing error lets output remain bounded and lowers error cleanly. */
    int32_t rev = rover_pid_step(&cfg, &st, -5000, 0, 20);
    assert(rev == -1000);
    assert(st.integral <= 0 && st.integral >= cfg.integ_min);
}

static void test_deadzone_and_slew_rate(void) {
    assert(rover_slew_limit(100, 500, 80) == 180);
    assert(rover_slew_limit(100, -200, 80) == 20);
    assert(rover_slew_limit(100, 140, 80) == 140);

    assert(rover_deadzone_comp(0, 120, 1000) == 0);
    assert(rover_deadzone_comp(50, 120, 1000) == 170);
    assert(rover_deadzone_comp(-50, 120, 1000) == -170);
    assert(rover_deadzone_comp(950, 120, 1000) == 1000);
}

static void test_pure_pursuit_and_braking_envelope(void) {
    /* y_L = +100 mm, Ld = 500 mm => kappa = 2*100/0.25 = 800 milli-1/m */
    assert(rover_pure_pursuit_kappa(100, 500, 2000) == 800);
    assert(rover_pure_pursuit_kappa(-100, 500, 2000) == -800);
    /* Extreme lateral error clamps to max_kappa. */
    assert(rover_pure_pursuit_kappa(2000, 300, 2000) == 2000);
    assert(rover_pure_pursuit_kappa(-2000, 300, 2000) == -2000);
    /* Invalid lookahead yields safe zero curvature. */
    assert(rover_pure_pursuit_kappa(100, 0, 2000) == 0);

    /* Braking envelope: v=600 mm/s, t_react=100 ms, a_max=1000 mm/s^2, m=150 mm
     * d_react = 60 mm, d_brake = 360000/2000 = 180 mm, total = 390 mm. */
    uint32_t d = rover_safe_stop_dist_mm(600U, 100U, 1000U, 150U);
    assert(d == 390U);

    /* Obstacle closer than margin forces immediate stop (v=0). */
    assert(rover_clamp_speed_for_obstacle(800U, 120U, 100U, 1000U, 150U) == 0U);

    /* For every obstacle distance, safe_stop_dist(v_safe) <= obs_dist. */
    for (uint32_t obs = 0U; obs <= 1200U; obs += 50U) {
        uint32_t v_safe = rover_clamp_speed_for_obstacle(
            800U, obs, 100U, 1000U, 150U);
        assert(v_safe <= 800U);
        if (obs >= 150U) {
            uint32_t stop_d = rover_safe_stop_dist_mm(
                v_safe, 100U, 1000U, 150U);
            assert(stop_d <= obs);
        } else {
            assert(v_safe == 0U);
        }
    }
}

static void test_blackbox_ring_wraparound(void) {
    RoverBlackbox bb;
    rover_bb_init(&bb);

    uint32_t total_pushes = ROVER_BB_CAPACITY + 9U;
    for (uint32_t i = 0; i < total_pushes; ++i) {
        RoverBbRecord rec = {
            .tick_ms = i * 20U,
            .x_mm = (int16_t)(i * 10U),
            .y_mm = (int16_t)(-(int32_t)i * 3),
            .yaw_deg10 = (int16_t)(i * 5U),
            .pwm_l = (int16_t)(300 + (int32_t)i),
            .pwm_r = (int16_t)(320 + (int32_t)i),
            .mode = (uint8_t)((i == total_pushes - 1U) ? 4U : 2U),
            .flags = 0x01U,
            .lat_err_mm = (int16_t)(i - 12),
            .obs_dist_mm = (uint16_t)(900U - i * 10U),
            .seq = 0U,
            .crc16 = 0U
        };
        uint16_t seq = rover_bb_push(&bb, rec);
        assert(seq == (uint16_t)i);
    }

    assert(bb.count == ROVER_BB_CAPACITY);
    assert(bb.dropped == 9U);
    assert(bb.head == (total_pushes % ROVER_BB_CAPACITY));

    /* Replay oldest..newest retained records (seq 9..24). */
    for (uint32_t k = 0; k < bb.count; ++k) {
        RoverBbRecord out;
        assert(rover_bb_read_verified(&bb, k, &out));
        uint32_t expected_seq = 9U + k;
        assert(out.seq == (uint16_t)expected_seq);
        assert(out.tick_ms == expected_seq * 20U);
        assert(out.x_mm == (int16_t)(expected_seq * 10U));
    }

    RoverBbRecord dummy;
    assert(!rover_bb_read_verified(&bb, bb.count, &dummy));
}

static void test_crc16_tamper_detection(void) {
    /* Standard CRC-16-CCITT check vector: "123456789" -> 0x29B1. */
    const uint8_t vec[9] = { '1','2','3','4','5','6','7','8','9' };
    assert(rover_crc16_ccitt(vec, sizeof(vec)) == 0x29B1U);

    RoverBlackbox bb;
    rover_bb_init(&bb);
    RoverBbRecord rec = {
        .tick_ms = 1200U, .x_mm = 420, .y_mm = -35, .yaw_deg10 = 150,
        .pwm_l = 0, .pwm_r = 0, .mode = 4U, .flags = 0x05U,
        .lat_err_mm = 12, .obs_dist_mm = 180U, .seq = 0U, .crc16 = 0U
    };
    rover_bb_push(&bb, rec);

    RoverBbRecord out;
    assert(rover_bb_read_verified(&bb, 0U, &out));
    assert(out.mode == 4U && out.pwm_l == 0 && out.pwm_r == 0);

    /* Flip 1 bit in payload and verify rejection. */
    bb.slots[0][10] ^= 0x01U;
    assert(!rover_bb_read_verified(&bb, 0U, &out));

    /* Restore payload, flip 1 bit in CRC trailer, verify rejection. */
    bb.slots[0][10] ^= 0x01U;
    bb.slots[0][22] ^= 0x80U;
    assert(!rover_bb_read_verified(&bb, 0U, &out));
}

int main(void) {
    test_estop_override_and_wdt();
    test_pid_antiwindup_and_dt_guard();
    test_deadzone_and_slew_rate();
    test_pure_pursuit_and_braking_envelope();
    test_blackbox_ring_wraparound();
    test_crc16_tamper_detection();
    printf("All 6 rover C99 host test suites passed.\n");
    return 0;
}
