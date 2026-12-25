#ifndef OLED_SCOPE_H
#define OLED_SCOPE_H

#include <stdint.h>
#include "esp_err.h"

/**
 * @brief Initialize the 128x64 SSD1306 I2C OLED and periodic scope sampler.
 *        Auto-detects I2C address 0x3C or 0x3D at 400 kHz.
 */
esp_err_t oled_scope_init(int sda_pin, int scl_pin);

/**
 * @brief Publish the current differential display state to the oscilloscope.
 *        Safe to call from displayTask on Core 0.
 *
 * @param level Differential level: +1 (+3.3V), 0 (0.0V), or -1 (-3.3V)
 * @param ch1   CH1 logic level (0 or 1)
 * @param ch2   CH2 logic level (0 or 1)
 */
void oled_scope_set_live_level(int8_t level, uint8_t ch1, uint8_t ch2);

/**
 * @brief FreeRTOS task that renders the rolling square wave to the OLED
 *        and handles the onboard BOOT button (GPIO 0: short press = HOLD/RUN,
 *        long press = cycle timebase). Pin to Core 0 at lower priority than displayTask.
 */
void oled_scope_task(void *pvParameters);

#endif /* OLED_SCOPE_H */
