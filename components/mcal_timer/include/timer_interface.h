#ifndef TIMER_INTERFACE_H
#define TIMER_INTERFACE_H

#include <stdint.h>

void timer_init(void);
uint64_t timer_get_us(void);
void timer_wait_until(uint64_t target_us);
void timer_delay_us(uint32_t delay_us);

#endif
