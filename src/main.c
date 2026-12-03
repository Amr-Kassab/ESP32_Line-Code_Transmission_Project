#include <stdint.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "gpio_interface.h"
#include "timer_interface.h"

#define AUDIO_GPIO          18      
#define BR_PERIOD           1000U   // bit period in us
#define BR_HALF_PERIOD      500U    
#define HIGH_TONE_HZ        2000U
#define LOW_TONE_HZ         1250U
#define START_BYTE          240U    // 11110000
#define END_BYTE            15U     // 00001111

typedef enum {
    NRZ = 0,
    MANCHESTER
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

    for (size_t i = 0; i < strlen(text); i++)
    {
        send_byte(START_BYTE, mode, &current_edge);
        send_byte((uint8_t)text[i], mode, &current_edge);
        send_byte(END_BYTE, mode, &current_edge);
    }

    gpio_write_pin(AUDIO_GPIO, LOW);
}

void app_main(void)
{
    gpio_init_pin(AUDIO_GPIO, OUTPUT, DRV_20MA);
    timer_init();

    char message[] = "G30";

    while (1)
    {
        transmit(message, MANCHESTER);
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}
