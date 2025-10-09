#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_system.h"

#include "dw3000_hw.h"
#include "dwhw.h"
#include "dwphy.h"
#include "dwmac.h"
#include "dwproto.h"
#include "ranging.h"
#include "platform/dwmac_task.h"

#include "web_interface.h"   // uwb_cfg_t + extern g_cfg (comes from your header)
#include "kinematics.h"      // kinematics_push_sample()

#ifndef APP_CPU_NUM
#define APP_CPU_NUM 1
#endif
#ifndef PRO_CPU_NUM
#define PRO_CPU_NUM 0
#endif

#define TAG_PERIOD_MS_DEFAULT 200  // safe min spacing for TAG

static const char *TAG = "uwb_core";

static volatile bool g_twr_inflight = false;
static uint16_t s_prev_pan = 0, s_prev_mac = 0;
static uint16_t s_prev_ant = 0;
static uint16_t s_prev_tpd = 0;

static inline uint16_t effective_ant_delay(void)
{
    // If ant_delay==0, use library’s default DWPHY_ANTENNA_DELAY
    return (g_cfg.ant_delay == 0) ? DWPHY_ANTENNA_DELAY : g_cfg.ant_delay;
}

static void twr_done_cb(uint64_t src, uint64_t dst, uint16_t dist_cm, uint16_t seq)
{
    // log outside IRQ heavy path
    ESP_LOGI(TAG, "TWR Done src=0x%04X dst=0x%04X dist=%u cm seq=%u",
             (uint16_t)src, (uint16_t)dst, dist_cm, seq);

    // forward to kinematics
    kinematics_push_sample((float)dist_cm, xTaskGetTickCount());
    g_twr_inflight = false;
}

static void apply_pan_mac_if_changed(void)
{
    if (g_cfg.panid != s_prev_pan) {
        dwt_setpanid(g_cfg.panid);
        s_prev_pan = g_cfg.panid;
        ESP_LOGI(TAG, "Applied PANID=0x%04X", s_prev_pan);
    }
    if (g_cfg.mac16 != s_prev_mac) {
        dwt_setaddress16(g_cfg.mac16);
        s_prev_mac = g_cfg.mac16;
        ESP_LOGI(TAG, "Applied MAC16=0x%04X", s_prev_mac);
    }
}

static void apply_antenna_if_changed(void)
{
    uint16_t ant_now = effective_ant_delay();
    if (ant_now != s_prev_ant) {
        dwphy_set_antenna_delay(ant_now);
        s_prev_ant = ant_now;
        ESP_LOGI(TAG, "Applied antenna delay: %u (default=%u ui=%u)",
                 ant_now, DWPHY_ANTENNA_DELAY, g_cfg.ant_delay);
    }
}

static void apply_processing_if_changed(void)
{
    if (g_cfg.twr_processing_delay_us != s_prev_tpd) {
        twr_init(g_cfg.twr_processing_delay_us, false);
        s_prev_tpd = g_cfg.twr_processing_delay_us;
        ESP_LOGI(TAG, "Re-init TWR with processing delay: %u us", s_prev_tpd);
    }
}

static void tag_task(void *arg)
{
    ESP_LOGI(TAG, "ROLE=TAG → ranging to 0x%04X", g_cfg.remote_id);
    TickType_t last_start = xTaskGetTickCount();

    for (;;) {
        apply_pan_mac_if_changed();
        apply_antenna_if_changed();
        apply_processing_if_changed();

        // enforce min spacing between ranges
        const TickType_t min_period = pdMS_TO_TICKS(TAG_PERIOD_MS_DEFAULT);
        TickType_t now = xTaskGetTickCount();
        if (!g_twr_inflight && (now - last_start) >= min_period) {
            g_twr_inflight = true;
            last_start = now;
            twr_start_ss(g_cfg.remote_id);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static void anchor_task(void *arg)
{
    ESP_LOGI(TAG, "ROLE=ANCHOR → listening…");
    dwmac_set_rx_reenable(true);
    dwt_forcetrxoff();
    dwt_rxenable(DWT_START_RX_IMMEDIATE);

    for (;;) {
        apply_pan_mac_if_changed();
        apply_antenna_if_changed();
        apply_processing_if_changed();
        vTaskDelay(pdMS_TO_TICKS(100)); // idle/housekeeping
    }
}

esp_err_t uwb_core_init(void)
{
    // DW3000 HW + driver init
    dw3000_hw_init();
    dw3000_hw_reset();
    dw3000_hw_init_interrupt();

    dwhw_init();
    dwphy_config();
    dwphy_set_antenna_delay(effective_ant_delay());

    dwmac_init(g_cfg.panid, g_cfg.mac16, dwprot_rx_handler, NULL, NULL);
    dwmac_set_frame_filter();
    dwtask_init();  // start DecaMAC worker before ranging

    // remember initial values
    s_prev_pan = g_cfg.panid;
    s_prev_mac = g_cfg.mac16;
    s_prev_ant = effective_ant_delay();
    s_prev_tpd = g_cfg.twr_processing_delay_us;

    // TWR setup (must match on both peers)
    twr_init(g_cfg.twr_processing_delay_us, false);
    twr_set_observer(twr_done_cb);

    return ESP_OK;
}

void uwb_core_start(void)
{
    if (g_cfg.role == 1) {
        xTaskCreatePinnedToCore(tag_task, "twr_tag", 4096, NULL, 5, NULL, PRO_CPU_NUM);
    } else {
        xTaskCreatePinnedToCore(anchor_task, "twr_anchor", 4096, NULL, 5, NULL, PRO_CPU_NUM);
    }
}
