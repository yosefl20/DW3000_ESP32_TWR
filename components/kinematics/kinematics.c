#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "kinematics.h"
#include "web_interface.h"   // extern uwb_cfg_t g_cfg
#include "dwtime.h"

/* ===== Edge Impulse serial CSV forwarder (internal) ===== */
/* Enable at build-time without touching main.c */
#ifndef KIN_EI_FWD_ENABLE
#define KIN_EI_FWD_ENABLE 1         // set 0 to compile-out the forwarder
#endif

#ifndef KIN_EI_FWD_HZ
#define KIN_EI_FWD_HZ    20         // CSV output rate (samples per second)
#endif

typedef struct {
    bool enabled;
    TickType_t last_pub;
    TickType_t period_ticks;
    bool header_printed;
    uint16_t last_seq;
} kin_fwd_t;

static kin_fwd_t s_fwd = {
    .enabled = KIN_EI_FWD_ENABLE ? true : false,
    .last_pub = 0,
    .period_ticks = (KIN_EI_FWD_HZ > 0) ? pdMS_TO_TICKS(1000 / KIN_EI_FWD_HZ) : pdMS_TO_TICKS(50),
    .header_printed = false,
    .last_seq = UINT16_MAX
};

static inline void kin_fwd_print_header(void) {
    if (!s_fwd.header_printed) {
        printf("timestamp_s,seq,mode,range_cm,range_raw_cm,velocity_cm_s,acceleration_cm_s2,tof_ns,round_init_us,round_resp_us,reply_init_us,reply_resp_us,clock_offset\n");
        s_fwd.header_printed = true;
        fflush(stdout);
    }
}

static inline float dtu_to_usf(uint32_t v) {
    return (float)DTU_TO_US((double)v);
}

static inline float tof_ps_to_ns(double ps) {
    return (float)(ps / 1000.0);
}

typedef struct {
    float raw_cm;
    TickType_t ticks;
    twr_report_t report;
} sample_t;

static inline void kin_fwd_maybe_emit(float tsec, float pos_cm, float spd_cm,
                                      float acc_cm, const sample_t *sample) {
    if (!s_fwd.enabled || !sample) return;
    const twr_report_t *r = &sample->report;
    if (!r->valid) return;

    TickType_t now = xTaskGetTickCount();
    bool new_seq = (r->sequence != s_fwd.last_seq);
    if (!new_seq && (now - s_fwd.last_pub < s_fwd.period_ticks)) return;

    if (new_seq) s_fwd.last_seq = r->sequence;
    s_fwd.last_pub = now;

    kin_fwd_print_header();

    float tof_ns = r->valid ? tof_ps_to_ns(r->tof_ps) : 0.0f;
    float round_init_us = r->round_trip_init_dtu ? dtu_to_usf(r->round_trip_init_dtu) : 0.0f;
    float round_resp_us = r->round_trip_resp_dtu ? dtu_to_usf(r->round_trip_resp_dtu) : 0.0f;
    float reply_init_us = r->reply_delay_init_dtu ? dtu_to_usf(r->reply_delay_init_dtu) : 0.0f;
    float reply_resp_us = r->reply_delay_resp_dtu ? dtu_to_usf(r->reply_delay_resp_dtu) : 0.0f;

    printf("%.6f,%u,%u,%.3f,%.3f,%.3f,%.3f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
           tsec,
           (unsigned)r->sequence,
           r->single_sided ? 0u : 1u,
           pos_cm,
           sample->raw_cm,
           spd_cm,
           acc_cm,
           tof_ns,
           round_init_us,
           round_resp_us,
           reply_init_us,
           reply_resp_us,
           r->clock_offset_ratio);
    fflush(stdout);
}

/* ===== live values (used by web UI) ===== */
volatile float live_t  = 0.f;
volatile float live_pos= 0.f;
volatile float live_spd= 0.f;
volatile float live_acc= 0.f;

/* ===== incoming (distance,ticks) queue ===== */
static QueueHandle_t s_q = NULL;

/* ===== Kalman filter utilities (constant-acceleration model) ===== */
typedef struct {
    bool init;
    float x[3];
    float P[3][3];
} kalman_t;

static inline float clamp_min(float v, float minv)
{
    return (v < minv) ? minv : v;
}

static void kalman_reset(kalman_t *kf, float position, float meas_var)
{
    memset(kf, 0, sizeof(*kf));
    kf->x[0] = position;
    kf->P[0][0] = clamp_min(meas_var, 1.0f);
    kf->P[1][1] = 10000.0f;
    kf->P[2][2] = 10000.0f;
    kf->init = true;
}

static void kalman_predict(kalman_t *kf, float dt, float accel_noise)
{
    const float dt2 = dt * dt;
    const float dt3 = dt2 * dt;
    const float dt4 = dt3 * dt;

    const float x0 = kf->x[0] + kf->x[1] * dt + 0.5f * kf->x[2] * dt2;
    const float x1 = kf->x[1] + kf->x[2] * dt;
    const float x2 = kf->x[2];
    kf->x[0] = x0;
    kf->x[1] = x1;
    kf->x[2] = x2;

    const float F[3][3] = {
        {1.f, dt, 0.5f * dt2},
        {0.f, 1.f, dt},
        {0.f, 0.f, 1.f},
    };

    float FP[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            FP[i][j] = F[i][0] * kf->P[0][j]
                     + F[i][1] * kf->P[1][j]
                     + F[i][2] * kf->P[2][j];
        }
    }

    const float Ft[3][3] = {
        {1.f, 0.f, 0.f},
        {dt, 1.f, 0.f},
        {0.5f * dt2, dt, 1.f},
    };

    float newP[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            newP[i][j] = FP[i][0] * Ft[j][0]
                       + FP[i][1] * Ft[j][1]
                       + FP[i][2] * Ft[j][2];
        }
    }

    const float q = clamp_min(accel_noise, 1e-3f);
    const float Q[3][3] = {
        {0.25f * dt4 * q, 0.5f * dt3 * q, 0.5f * dt2 * q},
        {0.5f  * dt3 * q,        dt2 * q,        dt * q},
        {0.5f  * dt2 * q,        dt * q,          1.f * q},
    };

    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            kf->P[i][j] = newP[i][j] + Q[i][j];
        }
    }
}

static void kalman_update(kalman_t *kf, float measurement, float meas_var)
{
    const float y = measurement - kf->x[0];
    const float S = clamp_min(kf->P[0][0] + meas_var, 1e-3f);
    const float K0 = kf->P[0][0] / S;
    const float K1 = kf->P[1][0] / S;
    const float K2 = kf->P[2][0] / S;

    kf->x[0] += K0 * y;
    kf->x[1] += K1 * y;
    kf->x[2] += K2 * y;

    const float P00 = kf->P[0][0];
    const float P01 = kf->P[0][1];
    const float P02 = kf->P[0][2];
    const float P11 = kf->P[1][1];
    const float P12 = kf->P[1][2];
    const float P22 = kf->P[2][2];

    kf->P[0][0] = P00 - K0 * P00;
    kf->P[0][1] = P01 - K0 * P01;
    kf->P[0][2] = P02 - K0 * P02;
    kf->P[1][0] = kf->P[0][1];
    kf->P[1][1] = P11 - K1 * P01;
    kf->P[1][2] = P12 - K1 * P02;
    kf->P[2][0] = kf->P[0][2];
    kf->P[2][1] = kf->P[1][2];
    kf->P[2][2] = P22 - K2 * P02;
}

static inline float meas_variance_from_cfg(void)
{
    const float base = 100.0f; // (10 cm)^2
    float scale = powf(2.0f, (float)g_cfg.k_pos);
    float var = base * scale;
    return clamp_min(var, 1.0f);
}

static inline float process_noise_from_cfg(void)
{
    const float base = 50.0f; // jerk intensity (cm/s^3)
    float expo = ((float)g_cfg.k_spd + (float)g_cfg.k_acc) * 0.5f;
    float denom = powf(2.0f, expo);
    if (denom < 1.0f) denom = 1.0f;
    float q = base / denom;
    return clamp_min(q, 1e-3f);
}

/* ===== history ring for plotting =====
   Capacity: ~2+ minutes at ~20 Hz. Adjust as needed. */
#define HIST_CAP  4096

typedef struct {
    float t[HIST_CAP];   /* seconds since task start */
    float pos[HIST_CAP];
    float spd[HIST_CAP];
    float acc[HIST_CAP];
    int   head;          /* next write index */
    int   count;         /* number of valid samples (<= HIST_CAP) */
    portMUX_TYPE mux;    /* spinlock for short critical sections */
} hist_t;

static hist_t s_hist = {
    .head = 0,
    .count = 0,
    .mux = portMUX_INITIALIZER_UNLOCKED
};

static inline void hist_push(float t, float p, float s, float a)
{
    taskENTER_CRITICAL(&s_hist.mux);
    s_hist.t  [s_hist.head] = t;
    s_hist.pos[s_hist.head] = p;
    s_hist.spd[s_hist.head] = s;
    s_hist.acc[s_hist.head] = a;
    s_hist.head = (s_hist.head + 1) % HIST_CAP;
    if (s_hist.count < HIST_CAP) s_hist.count++;
    taskEXIT_CRITICAL(&s_hist.mux);
}

/* ===== kinematics processing task ===== */
extern uwb_cfg_t g_cfg;  // from web_interface.h, defined in main

static void kinematics_task(void *arg)
{
    const float tick_s = portTICK_PERIOD_MS / 1000.0f;

    kalman_t kf = {0};
    TickType_t t0 = 0;
    bool have_origin = false;
    TickType_t last_ticks = 0;

    for (;;) {
        sample_t s;
        if (xQueueReceive(s_q, &s, pdMS_TO_TICKS(50)) != pdTRUE) {
            continue;
        }

        if (!have_origin) {
            t0 = s.ticks;
            have_origin = true;
        }

        const float tsec = (float)(s.ticks - t0) * tick_s;
        const float measurement = s.raw_cm;
        const float meas_var = meas_variance_from_cfg();

        if (!kf.init) {
            kalman_reset(&kf, measurement, meas_var);
            last_ticks = s.ticks;

            live_t   = tsec;
            live_pos = measurement;
            live_spd = 0.f;
            live_acc = 0.f;

            kin_fwd_maybe_emit(tsec, measurement, 0.f, 0.f, &s);
            hist_push(tsec, measurement, 0.f, 0.f);
            continue;
        }

        TickType_t delta_ticks = s.ticks - last_ticks;
        last_ticks = s.ticks;
        float dt = (float)delta_ticks * tick_s;
        if (dt <= 0.f) dt = tick_s;

        const float q = process_noise_from_cfg();
        kalman_predict(&kf, dt, q);
        kalman_update(&kf, measurement, meas_var);

        const float pos_sm = kf.x[0];
        const float spd_sm = kf.x[1];
        const float acc_sm = kf.x[2];

        live_t   = tsec;
        live_pos = pos_sm;
        live_spd = spd_sm;
        live_acc = acc_sm;

        kin_fwd_maybe_emit(tsec, pos_sm, spd_sm, acc_sm, &s);
        hist_push(tsec, pos_sm, spd_sm, acc_sm);
    }
}

void kinematics_init(void)
{
    s_q = xQueueCreate(32, sizeof(sample_t));
    s_fwd.last_pub = 0;
    s_fwd.header_printed = false;
    s_fwd.last_seq = UINT16_MAX;
    /* Pin to core 1 (Wi-Fi usually runs on core 0 on S3) */
    xTaskCreatePinnedToCore(kinematics_task, "kin", 4096, NULL, 3, NULL, 1);
}

void kinematics_push_sample(const twr_report_t *report, TickType_t ticks)
{
    if (!s_q || !report || !report->valid) return;
    sample_t s = {
        .raw_cm = (float)report->distance_cm,
        .ticks = ticks,
        .report = *report
    };
    (void)xQueueSend(s_q, &s, 0);
}

/* ===== Helpers for extracting series for plotting ===== */

static inline void hist_snapshot(int *head, int *count, float *t_newest)
{
    taskENTER_CRITICAL(&s_hist.mux);
    *head  = s_hist.head;
    *count = s_hist.count;
    if (*count > 0) {
        int newest = (*head + HIST_CAP - 1) % HIST_CAP;
        *t_newest = s_hist.t[newest];
    } else {
        *t_newest = 0.f;
    }
    taskEXIT_CRITICAL(&s_hist.mux);
}

static inline void hist_read_point(int idx, float *t, float *pos, float *spd, float *acc)
{
    taskENTER_CRITICAL(&s_hist.mux);
    *t   = s_hist.t[idx];
    *pos = s_hist.pos[idx];
    *spd = s_hist.spd[idx];
    *acc = s_hist.acc[idx];
    taskEXIT_CRITICAL(&s_hist.mux);
}

/* Copy packed samples {t,pos,spd,acc} within last seconds_back, oldest→newest. */
size_t kin_copy_recent(kin_sample_t *out, size_t max, float seconds_back)
{
    if (!out || max == 0) return 0;

    int head, count;
    float t_newest;
    hist_snapshot(&head, &count, &t_newest);
    if (count == 0) return 0;

    const float t_min = t_newest - ((seconds_back > 0.f) ? seconds_back : 0.f);

    /* collect newest→oldest indices first */
    int idxs[HIST_CAP];
    size_t n = 0;

    for (int i = 0; i < count; ++i) {
        int j = head - 1 - i;
        if (j < 0) j += HIST_CAP;
        float t;
        /* read only time to filter quickly */
        taskENTER_CRITICAL(&s_hist.mux);
        t = s_hist.t[j];
        taskEXIT_CRITICAL(&s_hist.mux);

        if (t < t_min) break;
        idxs[n++] = j;
        if (n == (size_t)HIST_CAP) break;
    }
    if (n == 0) return 0;

    /* reverse to oldest→newest and cap to max */
    size_t start = (n > max) ? (n - max) : 0;
    size_t out_n = 0;
    for (size_t k = n; k-- > start; ) {
        int j = idxs[k];
        float t, p, s, a;
        hist_read_point(j, &t, &p, &s, &a);
        out[out_n++] = (kin_sample_t){ t, p, s, a };
        if (out_n == max) break;
    }
    return out_n;
}

/* Copy one metric into (t_out[], v_out[]) within last seconds_back, oldest→newest. */
size_t kinematics_copy_series(kin_metric_t metric, float seconds_back,
                              float *t_out, float *v_out, size_t max_points)
{
    if (!t_out || !v_out || max_points == 0) return 0;

    int head, count;
    float t_newest;
    hist_snapshot(&head, &count, &t_newest);
    if (count == 0) return 0;

    const float t_min = t_newest - ((seconds_back > 0.f) ? seconds_back : 0.f);

    /* collect indices newest→oldest */
    int idxs[HIST_CAP];
    size_t n = 0;

    for (int i = 0; i < count; ++i) {
        int j = head - 1 - i;
        if (j < 0) j += HIST_CAP;
        float t;
        taskENTER_CRITICAL(&s_hist.mux);
        t = s_hist.t[j];
        taskEXIT_CRITICAL(&s_hist.mux);
        if (t < t_min) break;
        idxs[n++] = j;
        if (n == (size_t)HIST_CAP) break;
    }
    if (n == 0) return 0;

    /* downsample if needed, then output oldest→newest */
    size_t step = (n + max_points - 1) / max_points;
    if (step < 1) step = 1;

    size_t out_n = 0;
    for (size_t k = n; k-- > 0; ) {
        size_t kk = n - 1 - k;   // forward position
        if (kk % step) continue;

        int j = idxs[k];
        float t, v, p, s, a;
        hist_read_point(j, &t, &p, &s, &a);
        switch (metric) {
            case KIN_METRIC_SPD: v = s; break;
            case KIN_METRIC_ACC: v = a; break;
            case KIN_METRIC_POS:
            default:             v = p; break;
        }
        t_out[out_n] = t;
        v_out[out_n] = v;
        if (++out_n == max_points) break;
    }
    return out_n;
}
