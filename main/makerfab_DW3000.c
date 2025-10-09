#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "web_interface.h"   // web_if_start(), uwb_cfg_t g_cfg (extern)
#include "uwb_core.h"        // uwb_core_init(), uwb_core_start()
#include "kinematics.h"      // kinematics_init()

#include "web_interface.h"  // for uwb_cfg_t

// The one and only definition:
uwb_cfg_t g_cfg = {
    .panid = 0x1234,
    .mac16 = 0x0002,
    .remote_id = 0x0001,
    .twr_processing_delay_us = 800,
    .ant_delay = 0,
    .role = 0,     // 0=ANCHOR, 1=TAG
    .k_pos = 1,
    .k_spd = 1,
    .k_acc = 1,
};

static const char *TAG = "app";

void app_main(void)
{
    // keep logs quiet in ISR-heavy app
    esp_log_level_set("*", ESP_LOG_WARN);
    esp_log_level_set(TAG, ESP_LOG_INFO);
    esp_log_level_set("DECA", ESP_LOG_ERROR);

    // 1) Start SoftAP + HTTP and load NVS config inside
    ESP_ERROR_CHECK(web_if_start());

    // 2) Init DW3000 and libdeca
    ESP_ERROR_CHECK(uwb_core_init());

    // 3) Start kinematics (smoothing + live_* for web)
    kinematics_init();

    // 4) Start TAG/ANCHOR worker task (picks role from g_cfg.role)
    uwb_core_start();

    // nothing else to do here
    for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
}
