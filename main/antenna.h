#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Antenna-switch chip (e.g. Waveshare ESP32-C5-Zero, GPIO26): drive the pin from the persisted
 * CONFIG_INDEX_ANTENNA. Without CONFIG_ANTENNA_SWITCH_PIN (>= 0) all of this is a no-op. */
bool antenna_available(void);

/* Needs config_init(). */
void antenna_init(void);

/* external: false = onboard antenna (pin low), true = external connector (pin high). Not persisted. */
esp_err_t antenna_apply(bool external);

#ifdef __cplusplus
}
#endif
