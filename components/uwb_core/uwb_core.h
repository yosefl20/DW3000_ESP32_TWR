#pragma once
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t uwb_core_init(void);   // DW3000 + libdeca init, TWR setup
void      uwb_core_start(void);  // start TAG/ANCHOR task

#ifdef __cplusplus
}
#endif
