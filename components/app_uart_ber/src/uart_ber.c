#include "uart_ber.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_timer.h"

// =============================================================================
// CHANGE BIT RATE HERE (115200, 500000, 810000, 1000000)
// =============================================================================
#define UART_BER_BIT_RATE       810000U
#define UART_BER_PORT           UART_NUM_2
#define UART_BER_TX_PIN         17
#define UART_BER_RX_PIN         16

static const char PAYLOAD[] = "G07_CAT6_ISI_TEST_0123456789_";
#define PAYLOAD_LEN             (sizeof(PAYLOAD) - 1U)
#define BYTES_PER_RUN           12000U
#define RX_TIMEOUT_MS           200U
#define UART_BUF_SIZE           2048

static uint8_t count_bit_diffs(uint8_t expected_byte, uint8_t actual_byte)
{
    uint8_t diff = expected_byte ^ actual_byte;
    uint8_t bits_wrong = 0;
    while (diff > 0U)
    {
        bits_wrong += (diff & 0x01U);
        diff >>= 1;
    }
    return bits_wrong;
}

static void drain_rx_buffer(uint32_t bytes_sent,
                            uint32_t *bytes_received,
                            uint32_t *wrong_bytes,
                            uint64_t *bit_errors,
                            TickType_t wait_ticks)
{
    uint8_t rx_buf[128];
    while (*bytes_received < bytes_sent)
    {
        uint32_t remaining = bytes_sent - *bytes_received;
        size_t to_read = (remaining < sizeof(rx_buf)) ? remaining : sizeof(rx_buf);
        int n = uart_read_bytes(UART_BER_PORT, rx_buf, to_read, wait_ticks);
        if (n <= 0)
        {
            break;
        }
        for (int k = 0; k < n; k++)
        {
            uint8_t expected = (uint8_t)PAYLOAD[(*bytes_received) % PAYLOAD_LEN];
            uint8_t actual   = rx_buf[k];
            (*bytes_received)++;
            if (actual != expected)
            {
                (*wrong_bytes)++;
                (*bit_errors) += count_bit_diffs(expected, actual);
            }
        }
        wait_ticks = 0; // Only block on first read if requested
    }
}

static void run_cable_test(uint32_t baud_rate, uint32_t total_bytes_to_send)
{
    uart_flush_input(UART_BER_PORT);

    uint32_t bytes_sent     = 0;
    uint32_t bytes_received = 0;
    uint32_t wrong_bytes    = 0;
    uint64_t bit_errors     = 0;

    printf("\n==========================================\n");
    printf("BIT_RATE = %lu bps (Tb = %.3f us)\n",
           (unsigned long)baud_rate, 1e6f / (float)baud_rate);

    uint8_t tx_chunk[64];
    while (bytes_sent < total_bytes_to_send)
    {
        uint32_t remaining = total_bytes_to_send - bytes_sent;
        size_t chunk_len = (remaining < sizeof(tx_chunk)) ? remaining : sizeof(tx_chunk);

        for (size_t k = 0; k < chunk_len; k++)
        {
            tx_chunk[k] = (uint8_t)PAYLOAD[(bytes_sent + k) % PAYLOAD_LEN];
        }

        int written = uart_write_bytes(UART_BER_PORT, (const char *)tx_chunk, chunk_len);
        if (written > 0)
        {
            bytes_sent += (uint32_t)written;
        }

        drain_rx_buffer(bytes_sent, &bytes_received, &wrong_bytes, &bit_errors, 0);
    }

    int64_t wait_start_ms = esp_timer_get_time() / 1000LL;
    while (bytes_received < bytes_sent &&
           ((esp_timer_get_time() / 1000LL) - wait_start_ms) < (int64_t)RX_TIMEOUT_MS)
    {
        drain_rx_buffer(bytes_sent, &bytes_received, &wrong_bytes, &bit_errors, pdMS_TO_TICKS(10));
    }

    if (bytes_received < bytes_sent)
    {
        uint32_t missing_bytes = bytes_sent - bytes_received;
        wrong_bytes += missing_bytes;
        bit_errors  += (uint64_t)missing_bytes * 8ULL;
    }

    uint64_t total_data_bits = (uint64_t)bytes_sent * 8ULL;
    double ber = (total_data_bits > 0ULL) ? ((double)bit_errors / (double)total_data_bits) : 0.0;

    printf("Bytes sent   : %lu | Received: %lu\n",
           (unsigned long)bytes_sent, (unsigned long)bytes_received);
    printf("Wrong bytes  : %lu\n", (unsigned long)wrong_bytes);
    printf("Bit errors   : %llu / %llu bits\n",
           (unsigned long long)bit_errors, (unsigned long long)total_data_bits);
    printf("Measured BER : %.6e (%.4f%%)\n", ber, ber * 100.0);
    printf("==========================================\n");
}

esp_err_t uart_ber_init(void)
{
    uart_config_t cfg = {
        .baud_rate  = (int)UART_BER_BIT_RATE,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_driver_install(UART_BER_PORT, UART_BUF_SIZE, UART_BUF_SIZE, 0, NULL, 0);
    if (err != ESP_OK) { return err; }

    err = uart_param_config(UART_BER_PORT, &cfg);
    if (err != ESP_OK) { return err; }

    return uart_set_pin(UART_BER_PORT, UART_BER_TX_PIN, UART_BER_RX_PIN,
                        UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

void uart_ber_task(void *pvParameters)
{
    (void)pvParameters;
    while (1)
    {
        run_cable_test(UART_BER_BIT_RATE, BYTES_PER_RUN);
        vTaskDelay(pdMS_TO_TICKS(50)); // 50 ms gap so an oscilloscope triggers cleanly on every burst
    }
}
