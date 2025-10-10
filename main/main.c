#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

#include <esp_err.h>
#include <esp_log.h>
#include <esp_random.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "deca_device_api.h"
#include "dw3000_hw.h"
#include "dwhw.h"
#include "dwmac.h"
#include "dwphy.h"
#include "dwproto.h"
#include "ranging.h"

static const char* TAG = "DS_TWR_APP";

typedef enum {
	DS_TWR_ROLE_TAG = 0,
	DS_TWR_ROLE_ANCHOR
} ds_twr_role_t;

typedef struct {
	uint16_t pan_id;
	uint16_t short_addr;
	uint64_t extended_addr;
	uint64_t peer_addr;
	ds_twr_role_t role;
	TickType_t poll_interval_ticks;
	bool send_report;
} ds_twr_config_t;

static const ds_twr_config_t g_twr_cfg = {
	.pan_id = 0x1234,
	.short_addr = 0x0002,
	.extended_addr = 0xDECA013355667788ULL,
	.peer_addr = 0x0001,
	.role = DS_TWR_ROLE_TAG,
	.poll_interval_ticks = pdMS_TO_TICKS(250),
	.send_report = false,
};

static void twr_result_cb(uint64_t src, uint64_t dst, uint16_t dist_cm,
						  uint16_t sequence_num)
{
	if (dist_cm == TWR_FAILED_VALUE) {
		ESP_LOGW(TAG,
				 "DS-TWR #%u failed between 0x%04" PRIX16 " and 0x%04" PRIX16,
				 sequence_num, (uint16_t)src, (uint16_t)dst);
		return;
	}

	ESP_LOGI(TAG,
			 "DS-TWR #%u 0x%04" PRIX16 " -> 0x%04" PRIX16 ": %u cm (%.3f m)",
			 sequence_num, (uint16_t)src, (uint16_t)dst, dist_cm,
			 dist_cm / 100.0f);
}

static void mac_timeout_handler(uint32_t status)
{
	ESP_LOGW(TAG, "MAC timeout status=0x%08" PRIX32, status);
}

static void mac_error_handler(uint32_t status)
{
	ESP_LOGE(TAG, "MAC error status=0x%08" PRIX32, status);
}

static void seed_random_generator(void)
{
	uint32_t seed = esp_random();
	srand(seed);
	ESP_LOGI(TAG, "RNG seeded with 0x%08" PRIX32, seed);
}

static bool init_uwb_stack(const ds_twr_config_t* cfg)
{
	ESP_LOGI(TAG, "Initializing DW3000 hardware");

	int ret = dw3000_hw_init();
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "dw3000_hw_init failed (%d)", ret);
		return false;
	}

	dw3000_hw_reset();

	ret = dw3000_hw_init_interrupt();
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "dw3000_hw_init_interrupt failed (%d)", ret);
		return false;
	}

	if (!dwhw_init()) {
		ESP_LOGE(TAG, "dwhw_init failed");
		return false;
	}

	if (!dwphy_config()) {
		ESP_LOGE(TAG, "dwphy_config failed");
		return false;
	}
	dwphy_set_antenna_delay(DWPHY_ANTENNA_DELAY);

	dwmac_set_mac64(cfg->extended_addr);
	if (!dwmac_init(cfg->pan_id, cfg->short_addr, dwprot_rx_handler,
					mac_timeout_handler, mac_error_handler)) {
		ESP_LOGE(TAG, "dwmac_init failed");
		return false;
	}
	dwmac_set_frame_filter();
	dwmac_set_rx_reenable(true);

	twr_init(TWR_PROCESSING_DELAY, cfg->send_report);
	twr_set_observer(twr_result_cb);

	dw3000_hw_interrupt_enable();
	seed_random_generator();
	return true;
}

static void run_tag(const ds_twr_config_t* cfg)
{
	ESP_LOGI(TAG, "Starting DS-TWR TAG -> peer 0x%04" PRIX16,
			 (uint16_t)cfg->peer_addr);

	while (true) {
		if (!twr_in_progress()) {
			if (!twr_start(cfg->peer_addr)) {
				ESP_LOGW(TAG, "twr_start failed");
			}
		}
		vTaskDelay(cfg->poll_interval_ticks);
	}
}

static void run_anchor(void)
{
	ESP_LOGI(TAG, "DS-TWR anchor ready, listening for TAG polls");
	dwt_forcetrxoff();
	dwt_rxenable(DWT_START_RX_IMMEDIATE);

	while (true) {
		vTaskDelay(pdMS_TO_TICKS(1000));
	}
}

void app_main(void)
{
	ds_twr_config_t cfg = g_twr_cfg;

	if (cfg.role == DS_TWR_ROLE_ANCHOR) {
		cfg.send_report = true;
	}

	if (!init_uwb_stack(&cfg)) {
		ESP_LOGE(TAG, "Initialization failed, halting");
		return;
	}

	if (cfg.role == DS_TWR_ROLE_TAG) {
		run_tag(&cfg);
	} else {
		run_anchor();
	}
}
