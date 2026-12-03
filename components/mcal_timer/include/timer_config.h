#ifndef TIMER_CONFIG_H
#define TIMER_CONFIG_H

// ESP32 APB peripheral clock is 80 MHz
#define TIMER_APB_CLK_HZ        (80000000UL)

// divide 80 MHz by 80 -> 1 MHz (1 tick = 1 microsecond)
#define TIMER_PRESCALER_DIV     (80UL)

#endif
