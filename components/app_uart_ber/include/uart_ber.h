#ifndef UART_BER_H
#define UART_BER_H

#include "esp_err.h"

/**
 * @brief Initialize UART2 (TX=GPIO17, RX=GPIO16) for the CAT6 ISI / BER cable test.
 */
esp_err_t uart_ber_init(void);

/**
 * @brief FreeRTOS task that repeatedly runs the UART2 BER cable test with a 50 ms gap.
 *        Pin to Core 0 alongside displayTask and oled_scope_task.
 */
void uart_ber_task(void *pvParameters);

#endif /* UART_BER_H */
