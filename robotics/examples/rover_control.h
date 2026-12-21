/* Freestanding C99 rover control & blackbox telemetry core.
 *
 * Matches the Lean 4 contracts in books/nand2ai/robotics/:
 *   - Fixed-point (scale = 1000, milli-unit) anti-windup PID with dt guard
 *   - Hard E-stop gate (estop => pwm_l = 0, pwm_r = 0) and WDT expiry
 *   - Dead-zone compensation and slew-rate limiter
 *   - Fixed-point Pure Pursuit steering curvature + safe-stop speed clamp
 *   - Fixed-size lock-free SPSC blackbox ring buffer + CRC-16-CCITT
 *
 * Zero dynamic allocation, zero libc I/O dependencies (RV32I-friendly).
 */
#ifndef ROVER_CONTROL_H
#define ROVER_CONTROL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------- Fixed-point integer helpers (Q16.16 & milli-units) ---------- */

#define ROVER_SCALE_MILLI  1000
#define ROVER_Q16_ONE      ((int32_t)65536)

static inline int32_t rover_q16_from_milli(int32_t milli) {
    return (int32_t)(((int64_t)milli * ROVER_Q16_ONE) / ROVER_SCALE_MILLI);
}

static inline int32_t rover_clamp_i32(int32_t x, int32_t lo, int32_t hi) {
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

static inline int32_t rover_abs_i32(int32_t x) {
    return (x < 0) ? -x : x;
}

/* ---------- Hard E-stop PWM gate & Watchdog ---------- */

typedef struct {
    int32_t left;
    int32_t right;
    int32_t period;
} RoverPwm;

static inline void rover_pwm_apply(RoverPwm *pwm,
                                   int32_t left_cmd,
                                   int32_t right_cmd,
                                   bool estop) {
    if (estop || pwm->period <= 0) {
        pwm->left = 0;
        pwm->right = 0;
        return;
    }
    pwm->left = rover_clamp_i32(left_cmd, -pwm->period, pwm->period);
    pwm->right = rover_clamp_i32(right_cmd, -pwm->period, pwm->period);
}

static inline int32_t rover_slew_limit(int32_t prev_u,
                                       int32_t target_u,
                                       int32_t max_delta) {
    int32_t diff = target_u - prev_u;
    if (diff > max_delta) {
        return prev_u + max_delta;
    }
    if (diff < -max_delta) {
        return prev_u - max_delta;
    }
    return target_u;
}

static inline int32_t rover_deadzone_comp(int32_t cmd,
                                          int32_t min_pwm,
                                          int32_t max_pwm) {
    if (cmd == 0) {
        return 0;
    }
    if (cmd > 0) {
        return rover_clamp_i32(cmd + min_pwm, 0, max_pwm);
    }
    return rover_clamp_i32(cmd - min_pwm, -max_pwm, 0);
}

typedef struct {
    uint32_t limit;
    uint32_t counter;
    bool expired;
} RoverWdt;

static inline void rover_wdt_kick(RoverWdt *wdt) {
    if (!wdt->expired) {
        wdt->counter = 0U;
    }
}

static inline bool rover_wdt_tick(RoverWdt *wdt) {
    if (wdt->expired) {
        return true;
    }
    wdt->counter += 1U;
    if (wdt->counter >= wdt->limit) {
        wdt->expired = true;
    }
    return wdt->expired;
}

/* ---------- Fixed-point Anti-windup PID (with dt guard) ---------- */

typedef struct {
    int32_t kp;        /* milli-gain */
    int32_t ki;        /* milli-gain */
    int32_t kd;        /* milli-gain */
    int32_t scale;     /* typically 1000 */
    int32_t out_min;
    int32_t out_max;
    int32_t integ_min;
    int32_t integ_max;
    int32_t dt_min_ms; /* e.g., 10 */
    int32_t dt_max_ms; /* e.g., 40 */
    int32_t d_alpha;   /* 0..1000, weight on previous filtered D */
} RoverPidCfg;

typedef struct {
    int32_t integral;
    int32_t prev_meas;
    int32_t prev_d;
    int32_t last_out;
    uint32_t dt_faults;
} RoverPidState;

static inline int32_t rover_pid_step(const RoverPidCfg *cfg,
                                     RoverPidState *st,
                                     int32_t setpoint,
                                     int32_t measurement,
                                     int32_t dt_ms) {
    if (cfg->scale <= 0 || cfg->out_min > cfg->out_max ||
        cfg->integ_min > cfg->integ_max) {
        st->dt_faults += 1U;
        st->last_out = 0;
        return 0;
    }
    if (dt_ms < cfg->dt_min_ms || dt_ms > cfg->dt_max_ms || dt_ms <= 0) {
        /* Reject anomalous dt instead of amplifying derivative spikes. */
        st->dt_faults += 1U;
        return st->last_out;
    }

    int32_t err = setpoint - measurement;
    int64_t p_term = ((int64_t)cfg->kp * err) / cfg->scale;

    int32_t cand_i = rover_clamp_i32(
        (int32_t)(st->integral + ((int64_t)err * dt_ms) / 1000),
        cfg->integ_min, cfg->integ_max);

    int64_t d_raw = -(((int64_t)(measurement - st->prev_meas) * 1000) / dt_ms);
    int64_t d_filt = ((int64_t)cfg->d_alpha * st->prev_d +
                      (int64_t)(1000 - cfg->d_alpha) * d_raw) / 1000;
    int64_t d_term = ((int64_t)cfg->kd * d_filt) / cfg->scale;
    int64_t i_term = ((int64_t)cfg->ki * cand_i) / cfg->scale;

    int64_t raw64 = p_term + i_term + d_term;
    int32_t raw = rover_clamp_i32((int32_t)raw64, -1000000, 1000000);
    int32_t out = rover_clamp_i32(raw, cfg->out_min, cfg->out_max);

    /* Conditional integration anti-windup. */
    if (out == raw || (raw > out && err < 0) || (raw < out && err > 0)) {
        st->integral = cand_i;
    }
    st->prev_meas = measurement;
    st->prev_d = (int32_t)d_filt;
    st->last_out = out;
    return out;
}

/* ---------- Pure Pursuit steering & safe-stop braking envelope ---------- */

/* Computes curvature kappa in 1/m scaled by 1000 (milli-1/m).
 * lat_err_mm: lateral offset of lookahead point in robot frame (+left, -right)
 * ld_mm:      lookahead distance (> 0)
 * max_kappa_milli: physical steering curvature bound (>= 0)
 */
static inline int32_t rover_pure_pursuit_kappa(int32_t lat_err_mm,
                                               int32_t ld_mm,
                                               int32_t max_kappa_milli) {
    if (ld_mm <= 0 || max_kappa_milli < 0) {
        return 0;
    }
    /* kappa = 2 * y_L / Ld^2  (units: mm / mm^2 = 1/mm -> *1e6 = milli-1/m) */
    int64_t num = (int64_t)2 * lat_err_mm * 1000000LL;
    int64_t den = (int64_t)ld_mm * ld_mm;
    int64_t kappa = num / den;
    if (kappa > max_kappa_milli) {
        return max_kappa_milli;
    }
    if (kappa < -max_kappa_milli) {
        return -max_kappa_milli;
    }
    return (int32_t)kappa;
}

/* Minimum stopping distance in mm using ceiling division for conservatism:
 *   d_stop = v * t_react + v^2 / (2 * a_max)
 * v_mms >= 0 [mm/s], t_react_ms [ms], a_max_mms2 > 0 [mm/s^2], margin_mm >= 0
 */
static inline uint32_t rover_safe_stop_dist_mm(uint32_t v_mms,
                                               uint32_t t_react_ms,
                                               uint32_t a_max_mms2,
                                               uint32_t margin_mm) {
    if (a_max_mms2 == 0U) {
        return UINT32_MAX;
    }
    uint64_t react = ((uint64_t)v_mms * t_react_ms + 999U) / 1000U;
    uint64_t den = (uint64_t)2U * a_max_mms2;
    uint64_t brake = ((uint64_t)v_mms * v_mms + den - 1U) / den;
    uint64_t total = react + brake + margin_mm;
    return (total > UINT32_MAX) ? UINT32_MAX : (uint32_t)total;
}

/* Returns largest commanded speed <= v_req_mms such that
 * rover_safe_stop_dist_mm(v, ...) <= obs_dist_mm.
 */
static inline uint32_t rover_clamp_speed_for_obstacle(uint32_t v_req_mms,
                                                      uint32_t obs_dist_mm,
                                                      uint32_t t_react_ms,
                                                      uint32_t a_max_mms2,
                                                      uint32_t margin_mm) {
    if (obs_dist_mm <= margin_mm || a_max_mms2 == 0U) {
        return 0U;
    }
    if (rover_safe_stop_dist_mm(v_req_mms, t_react_ms, a_max_mms2, margin_mm)
        <= obs_dist_mm) {
        return v_req_mms;
    }
    /* Integer binary search over [0, v_req_mms] for guaranteed monotonicity. */
    uint32_t lo = 0U;
    uint32_t hi = v_req_mms;
    while (lo < hi) {
        uint32_t mid = lo + (hi - lo + 1U) / 2U;
        if (rover_safe_stop_dist_mm(mid, t_react_ms, a_max_mms2, margin_mm)
            <= obs_dist_mm) {
            lo = mid;
        } else {
            hi = mid - 1U;
        }
    }
    return lo;
}

/* ---------- CRC-16-CCITT (poly 0x1021, init 0xFFFF) ---------- */

static inline uint16_t rover_crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int b = 0; b < 8; ++b) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

/* ---------- Fixed-size Blackbox Telemetry Ring Buffer ---------- */

#define ROVER_BB_RECORD_BYTES  24U
#define ROVER_BB_CAPACITY      16U  /* must be >= 2 */

typedef struct {
    uint32_t tick_ms;
    int16_t  x_mm;
    int16_t  y_mm;
    int16_t  yaw_deg10;
    int16_t  pwm_l;
    int16_t  pwm_r;
    uint8_t  mode;
    uint8_t  flags;
    int16_t  lat_err_mm;
    uint16_t obs_dist_mm;
    uint16_t seq;
    uint16_t crc16;
} RoverBbRecord;

typedef struct {
    uint8_t  slots[ROVER_BB_CAPACITY][ROVER_BB_RECORD_BYTES];
    uint32_t head;
    uint32_t count;
    uint32_t dropped;
    uint16_t next_seq;
} RoverBlackbox;

static inline void rover_put_le16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static inline void rover_put_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static inline uint16_t rover_get_le16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t rover_get_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void rover_bb_init(RoverBlackbox *bb) {
    bb->head = 0U;
    bb->count = 0U;
    bb->dropped = 0U;
    bb->next_seq = 0U;
}

static inline void rover_bb_pack(const RoverBbRecord *rec,
                                 uint8_t out[ROVER_BB_RECORD_BYTES]) {
    rover_put_le32(&out[0], rec->tick_ms);
    rover_put_le16(&out[4], (uint16_t)rec->x_mm);
    rover_put_le16(&out[6], (uint16_t)rec->y_mm);
    rover_put_le16(&out[8], (uint16_t)rec->yaw_deg10);
    rover_put_le16(&out[10], (uint16_t)rec->pwm_l);
    rover_put_le16(&out[12], (uint16_t)rec->pwm_r);
    out[14] = rec->mode;
    out[15] = rec->flags;
    rover_put_le16(&out[16], (uint16_t)rec->lat_err_mm);
    rover_put_le16(&out[18], rec->obs_dist_mm);
    rover_put_le16(&out[20], rec->seq);
    uint16_t crc = rover_crc16_ccitt(out, 22U);
    rover_put_le16(&out[22], crc);
}

static inline bool rover_bb_unpack_verify(const uint8_t in[ROVER_BB_RECORD_BYTES],
                                          RoverBbRecord *rec) {
    uint16_t stored = rover_get_le16(&in[22]);
    uint16_t calc = rover_crc16_ccitt(in, 22U);
    if (stored != calc) {
        return false;
    }
    rec->tick_ms = rover_get_le32(&in[0]);
    rec->x_mm = (int16_t)rover_get_le16(&in[4]);
    rec->y_mm = (int16_t)rover_get_le16(&in[6]);
    rec->yaw_deg10 = (int16_t)rover_get_le16(&in[8]);
    rec->pwm_l = (int16_t)rover_get_le16(&in[10]);
    rec->pwm_r = (int16_t)rover_get_le16(&in[12]);
    rec->mode = in[14];
    rec->flags = in[15];
    rec->lat_err_mm = (int16_t)rover_get_le16(&in[16]);
    rec->obs_dist_mm = rover_get_le16(&in[18]);
    rec->seq = rover_get_le16(&in[20]);
    rec->crc16 = stored;
    return true;
}

/* Overwrite-oldest push: never blocks real-time control ISR. */
static inline uint16_t rover_bb_push(RoverBlackbox *bb, RoverBbRecord rec) {
    rec.seq = bb->next_seq;
    bb->next_seq = (uint16_t)(bb->next_seq + 1U);
    rover_bb_pack(&rec, bb->slots[bb->head]);
    bb->head = (bb->head + 1U) % ROVER_BB_CAPACITY;
    if (bb->count < ROVER_BB_CAPACITY) {
        bb->count += 1U;
    } else {
        bb->dropped += 1U;
    }
    return rec.seq;
}

/* Read i-th oldest retained record (0 = oldest, count-1 = newest). */
static inline bool rover_bb_read_verified(const RoverBlackbox *bb,
                                          uint32_t age_idx,
                                          RoverBbRecord *out) {
    if (age_idx >= bb->count) {
        return false;
    }
    uint32_t tail = (bb->head + ROVER_BB_CAPACITY - bb->count)
                    % ROVER_BB_CAPACITY;
    uint32_t slot = (tail + age_idx) % ROVER_BB_CAPACITY;
    return rover_bb_unpack_verify(bb->slots[slot], out);
}

#ifdef __cplusplus
}
#endif

#endif /* ROVER_CONTROL_H */
