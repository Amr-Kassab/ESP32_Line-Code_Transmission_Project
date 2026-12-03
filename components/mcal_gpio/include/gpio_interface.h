#ifndef GPIO_INTERFACE_H
#define GPIO_INTERFACE_H

#include <stdint.h>

typedef enum {
    OUTPUT = 0,
    INPUT  = 1,
} PIN_MODE;

typedef enum {
    LOW  = 0,
    HIGH = 1,
} PIN_LEVEL;

// drive strength
typedef enum {
    DRV_5MA  = 0,
    DRV_10MA = 1,
    DRV_20MA = 2,
    DRV_40MA = 3,
} PIN_DRIVE;

void gpio_init_pin(int PIN_NUM, PIN_MODE MODE, uint32_t LEVEL);
void gpio_write_pin(int pin_num, PIN_LEVEL level);
void gpio_toggle_level(int pin_num);
PIN_LEVEL gpio_read_level(int pin_num);

#endif
