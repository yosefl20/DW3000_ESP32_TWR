#pragma once
#include <stddef.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "ranging.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Live values already used by web UI (remain as-is) */
extern volatile float live_t;
extern volatile float live_pos;
extern volatile float live_spd;
extern volatile float live_acc;

/* Init/ingest entry points (you already call these) */
void kinematics_init(void);
void kinematics_push_sample(const twr_report_t *report, TickType_t ticks);

typedef struct { float t, pos, spd, acc; } kin_sample_t;
size_t kin_copy_recent(kin_sample_t *out, size_t max, float seconds_back);


/* Metric selector for series copy */
typedef enum {
    KIN_METRIC_POS = 0,
    KIN_METRIC_SPD = 1,
    KIN_METRIC_ACC = 2
} kin_metric_t;

/**
 * Copy up to max_points from the last `seconds_back` seconds into t_out[], v_out[].
 * Returns number of points copied (0..max_points). Times are absolute seconds (same as live_t).
 */
size_t kinematics_copy_series(kin_metric_t metric, float seconds_back,
                              float *t_out, float *v_out, size_t max_points);

#ifdef __cplusplus
}
#endif
