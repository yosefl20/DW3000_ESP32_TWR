#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "kinematics.h"
#include "web_interface.h"   // extern uwb_cfg_t g_cfg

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
} kin_fwd_t;

static kin_fwd_t s_fwd = {
    .enabled = KIN_EI_FWD_ENABLE ? true : false,
    .last_pub = 0,
    .period_ticks = (KIN_EI_FWD_HZ > 0) ? pdMS_TO_TICKS(1000 / KIN_EI_FWD_HZ) : pdMS_TO_TICKS(50),
    .header_printed = false
};

/* Optional private helpers (kept static, no header exposure) */
static inline void kin_fwd_print_header(void) {
    if (!s_fwd.header_printed) {
        // Keep it simple: timestamp since task start (s), plus smoothed position (cm)
        // You can add live_spd (cm/s) and live_acc (cm/s^2) next if desired.
        printf("timestamp_s,range_cm\n");
        s_fwd.header_printed = true;
        fflush(stdout);
    }
}

static inline void kin_fwd_maybe_emit(float tsec, float pos_cm) {
    if (!s_fwd.enabled) return;
    TickType_t now = xTaskGetTickCount();
    if (now - s_fwd.last_pub < s_fwd.period_ticks) return;
    s_fwd.last_pub = now;

    kin_fwd_print_header();
    // CSV line: Edge Impulse Data Forwarder will map the columns interactively
    printf("%.6f,%.3f\n", tsec, pos_cm);
    fflush(stdout);
}

/* ===== live values (used by web UI) ===== */
volatile float live_t  = 0.f;
volatile float live_pos= 0.f;
volatile float live_spd= 0.f;
volatile float live_acc= 0.f;

/* ===== incoming (distance,ticks) queue ===== */
typedef struct { float cm; TickType_t ticks; } sample_t;
static QueueHandle_t s_q = NULL;

/* ===== exponential (recursive) moving average =====
   y[n] = y[n-1] + alpha * (x[n] - y[n-1])
   alpha in (0,1]; larger alpha = faster response, less smoothing. */
typedef struct {
    float y;
    bool  init;
} ema_t;

static inline float ema_update(ema_t* f, float x, float alpha)
{
    if (!f->init) {
        f->init = true;
        f->y = x;
    } else {
        f->y += alpha * (x - f->y);
    }
    return f->y;
}

/* Map UI window ±k (original 2k+1 boxcar) to an EMA step.
   Using alpha = 1/N approximates the inertia of an N-point SMA
   but is O(1) time and O(1) memory. */
static inline float alpha_from_k(uint8_t k)
{
    int N = 2 * (int)k + 1;       // 1,3,5,..., up to 17 in your UI
    if (N < 1)  N = 1;
    if (N > 17) N = 17;
    return 1.0f / (float)N;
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

    // EMA state per metric
    ema_t f_pos = {0};
    ema_t f_spd = {0};
    ema_t f_acc = {0};

    float last_pos   = 0.f;
    float last_spd   = 0.f;
    TickType_t t0    = xTaskGetTickCount();
    TickType_t last_ticks = 0;

    for (;;) {
        // Current alpha from UI (recomputed each loop in case user changes k)
        const float a_pos = alpha_from_k(g_cfg.k_pos);
        const float a_spd = alpha_from_k(g_cfg.k_spd);
        const float a_acc = alpha_from_k(g_cfg.k_acc);

        sample_t s;
        if (xQueueReceive(s_q, &s, pdMS_TO_TICKS(50)) != pdTRUE) {
            continue;
        }

        const float tsec = (float)(s.ticks - t0) * tick_s;

        // Position: EMA over raw distance (cm)
        const float pos_sm = ema_update(&f_pos, s.cm, a_pos);

        // Speed: finite diff of smoothed pos, then EMA
        float spd_inst = 0.f;
        float acc_inst = 0.f;

        if (last_ticks != 0) {
            const float dt = (float)(s.ticks - last_ticks) * tick_s;
            if (dt > 0.f) {
                spd_inst = (pos_sm - last_pos) / dt;      // cm/s
                acc_inst = (spd_inst - last_spd) / dt;    // cm/s^2
            }
        }

        const float spd_sm = ema_update(&f_spd, spd_inst, a_spd);
        const float acc_sm = ema_update(&f_acc, acc_inst, a_acc);

        /* publish live */
        live_t   = tsec;
        live_pos = pos_sm;
        live_spd = spd_sm;
        live_acc = acc_sm;

        /* emit a CSV line for Edge Impulse, at KIN_EI_FWD_HZ */
        kin_fwd_maybe_emit(tsec, pos_sm);

        /* store in history for plotting */
        hist_push(tsec, pos_sm, spd_sm, acc_sm);

        last_pos   = pos_sm;
        last_spd   = spd_sm;
        last_ticks = s.ticks;
    }
}

void kinematics_init(void)
{
    s_q = xQueueCreate(32, sizeof(sample_t));
    /* Pin to core 1 (Wi-Fi usually runs on core 0 on S3) */
    xTaskCreatePinnedToCore(kinematics_task, "kin", 4096, NULL, 3, NULL, 1);
}

void kinematics_push_sample(float cm, TickType_t ticks)
{
    if (!s_q) return;
    sample_t s = { .cm = cm, .ticks = ticks };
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
