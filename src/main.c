#include <stdint.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "gpio_interface.h"
#include "timer_interface.h"
#include "oled_scope.h"
#include "uart_ber.h"

char message[] = "G30";

#define AUDIO_GPIO          19
#define CH1_GPIO            15
#define CH2_GPIO            18
#define OLED_SDA_GPIO       21
#define OLED_SCL_GPIO       22

#define BR_PERIOD           60000U          // audio bit period in us (20 ms)
#define BR_HALF_PERIOD      (BR_PERIOD/2U)  // 10 ms
#define DISPLAY_PERIOD_MS   300U            // display bit period in ms
#define DISPLAY_HALF_P_MS   (DISPLAY_PERIOD_MS/2U) // 150 ms

#define HIGH_TONE_HZ        2000U
#define LOW_TONE_HZ         1250U
#define START_BYTE          240U            // 11110000
#define END_BYTE            15U             // 00001111
#define PREAMBLE_BYTE       170U            // 10101010

typedef enum {
    NRZ = 0,
    MANCHESTER,
    P_NRZ,
    BIPOLAR
} line_code_type;


static void play_tone(uint32_t freq_hz, uint32_t duration_us, uint64_t *next_edge)
{
    uint32_t half_period = 1000000U / (2U * freq_hz);
    uint32_t half_cycles = duration_us / half_period;
    PIN_LEVEL level = HIGH;

    for (uint32_t i = 0; i < half_cycles; i++)
    {
        gpio_write_pin(AUDIO_GPIO, level);
        level = (level == HIGH) ? LOW : HIGH;
        *next_edge += half_period;
        timer_wait_until(*next_edge);
    }
}

static void send_bit(int bit, line_code_type mode, uint64_t *next_edge)
{
    switch (mode)
    {
        case NRZ:
            if (bit) { play_tone(HIGH_TONE_HZ, BR_PERIOD, next_edge); }
            else     { play_tone(LOW_TONE_HZ,  BR_PERIOD, next_edge); }
            break;

        case MANCHESTER:
            if (bit)
            {
                play_tone(LOW_TONE_HZ,  BR_HALF_PERIOD, next_edge);
                play_tone(HIGH_TONE_HZ, BR_HALF_PERIOD, next_edge);
            }
            else
            {
                play_tone(HIGH_TONE_HZ, BR_HALF_PERIOD, next_edge);
                play_tone(LOW_TONE_HZ,  BR_HALF_PERIOD, next_edge);
            }
            break;

        case BIPOLAR:
        case P_NRZ:
            break;
    }
}

static void send_byte(uint8_t frame_byte, line_code_type mode, uint64_t *next_edge)
{
    for (int i = 7; i >= 0; i--)
    {
        uint8_t bit = (frame_byte >> i) & 1U;
        send_bit(bit, mode, next_edge);
    }
}

static void transmit(const char *text, line_code_type mode)
{
    uint64_t current_edge = timer_get_us();
    send_byte((uint8_t)PREAMBLE_BYTE, mode, &current_edge);
    send_byte((uint8_t)PREAMBLE_BYTE, mode, &current_edge);
    send_byte((uint8_t)236, mode, &current_edge);
    send_byte((uint8_t)161, mode, &current_edge);

    for (int rep = 21; rep > 0; rep--)
    {
        for (size_t i = 0; i < strlen(text); i++)
        {
            send_byte((uint8_t)text[i], mode, &current_edge);
        }
        gpio_write_pin(AUDIO_GPIO, LOW);
    }
}


static void set_display_level(int level, uint32_t duration_ms, TickType_t *last_wake)
{
    switch (level)
    {
        case 1:  // ch1 = 3.3V, ch2 = 0V -> diff = +3.3V
            gpio_write_pin(CH1_GPIO, HIGH);
            gpio_write_pin(CH2_GPIO, LOW);
            oled_scope_set_live_level(1, 1, 0);
            break;

        case 0:  // ch1 = 0V, ch2 = 0V -> diff = 0V
            gpio_write_pin(CH1_GPIO, LOW);
            gpio_write_pin(CH2_GPIO, LOW);
            oled_scope_set_live_level(0, 0, 0);
            break;

        case -1: // ch1 = 0V, ch2 = 3.3V -> diff = -3.3V
            gpio_write_pin(CH1_GPIO, LOW);
            gpio_write_pin(CH2_GPIO, HIGH);
            oled_scope_set_live_level(-1, 0, 1);
            break;
    }

    vTaskDelayUntil(last_wake, pdMS_TO_TICKS(duration_ms));
}

static void display_bit(int bit, line_code_type mode, TickType_t *last_wake)
{
    switch (mode)
    {
        case NRZ:
            if (bit) { set_display_level(1, DISPLAY_PERIOD_MS, last_wake); }
            else     { set_display_level(0, DISPLAY_PERIOD_MS, last_wake); }
            break;

        case P_NRZ:
            if (bit) { set_display_level(1,  DISPLAY_PERIOD_MS, last_wake); }
            else     { set_display_level(-1, DISPLAY_PERIOD_MS, last_wake); }
            break;

        case MANCHESTER:
            if (bit)
            {
                set_display_level(1,  DISPLAY_HALF_P_MS, last_wake);
                set_display_level(-1, DISPLAY_HALF_P_MS, last_wake);
            }
            else
            {
                set_display_level(-1, DISPLAY_HALF_P_MS, last_wake);
                set_display_level(1,  DISPLAY_HALF_P_MS, last_wake);
            }
            break;

        case BIPOLAR:
            if (bit)
            {
                static int toggle = 0;
                if (toggle) { set_display_level(1,  DISPLAY_PERIOD_MS, last_wake); }
                else        { set_display_level(-1, DISPLAY_PERIOD_MS, last_wake); }
                toggle = (toggle == 0) ? 1 : 0;
            }
            else
            {
                set_display_level(0, DISPLAY_PERIOD_MS, last_wake);
            }
            break;
    }
}

static void display_byte(uint8_t frame_byte, line_code_type mode, TickType_t *last_wake)
{
    for (int i = 7; i >= 0; i--)
    {
        uint8_t bit = (frame_byte >> i) & 1U;
        display_bit(bit, mode, last_wake);
    }
}

static void display(const char *text, line_code_type mode)
{
    TickType_t last_wake = xTaskGetTickCount();

    for (int rep = 21; rep > 0; rep--)
    {
        for (size_t i = 0; i < strlen(text); i++)
        {
            display_byte((uint8_t)text[i], mode, &last_wake);
        }
        gpio_write_pin(CH1_GPIO, LOW);
        gpio_write_pin(CH2_GPIO, LOW);
        oled_scope_set_live_level(0, 0, 0);
    }
}


static void displayTask(void *pvParameters)
{
    const char *msg = (const char *)pvParameters;
    while (1)
    {
        display(msg, MANCHESTER);
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

static void transmitTask(void *pvParameters)
{
    const char *msg = (const char *)pvParameters;
    while (1)
    {
        transmit(msg, MANCHESTER);
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

void app_main(void)
{
    gpio_init_pin(AUDIO_GPIO, OUTPUT, DRV_20MA);
    gpio_init_pin(CH1_GPIO,   OUTPUT, DRV_20MA);
    gpio_init_pin(CH2_GPIO,   OUTPUT, DRV_20MA);

    timer_init();
    oled_scope_init(OLED_SDA_GPIO, OLED_SCL_GPIO);
    uart_ber_init();

    TaskHandle_t displayhandle   = NULL;
    TaskHandle_t uartberhandle   = NULL;
    TaskHandle_t oledscopehandle = NULL;
    TaskHandle_t transmithandle  = NULL;

    xTaskCreatePinnedToCore(displayTask,     "Display",   4096, (void *)message, 3, &displayhandle,   0);
    xTaskCreatePinnedToCore(uart_ber_task,   "UartBer",   4096, NULL,            2, &uartberhandle,   0);
    xTaskCreatePinnedToCore(oled_scope_task, "OledScope", 4096, NULL,            1, &oledscopehandle, 0);
    xTaskCreatePinnedToCore(transmitTask,    "Transmit",  4096, (void *)message, 5, &transmithandle,  1);
}
