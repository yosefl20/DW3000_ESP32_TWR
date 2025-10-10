#pragma once
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Two-way ranging modes */
#define UWB_TWR_MODE_SS 0
#define UWB_TWR_MODE_DS 1

/* 0=ANCHOR, 1=TAG */
typedef struct {
    uint16_t panid;
    uint16_t mac16;
    uint16_t remote_id;
    uint16_t twr_processing_delay_us;  // must match on both boards
    uint16_t ant_delay;
    uint8_t  twr_mode; // 0=SS, 1=DS
    uint8_t  role;   // 0=ANCHOR, 1=TAG
    uint8_t  k_pos;  // smoothing windows (±k)
    uint8_t  k_spd;
    uint8_t  k_acc;
} uwb_cfg_t;

/* Runtime config edited from the web UI (define once in main.c) */
extern uwb_cfg_t g_cfg;


/* Starts NVS, SoftAP (SSID uses g_cfg.mac16), and HTTP server. */
esp_err_t web_if_start(void);

#ifdef __cplusplus
}
#endif
