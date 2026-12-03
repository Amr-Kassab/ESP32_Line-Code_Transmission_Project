#include "timer_register.h"
#include "timer_config.h"
#include "timer_interface.h"

void timer_init(void)
{
    // enable TIMG1 peripheral clock and release it from reset
    MCAL_DPORT_PERIP_CLK_EN_REG |= MCAL_DPORT_TIMG1_BIT;
    MCAL_DPORT_PERIP_RST_EN_REG &= ~MCAL_DPORT_TIMG1_BIT;

    // disable timer before changing prescaler
    uint32_t cfg = MCAL_TIMG1_T0CONFIG_REG;
    cfg &= ~MCAL_TIMG_EN_BIT;
    MCAL_TIMG1_T0CONFIG_REG = cfg;

    // count up, disable auto-reload, alarms, and interrupts
    cfg |= MCAL_TIMG_INCREASE_BIT;
    cfg &= ~(MCAL_TIMG_AUTORELOAD_BIT | MCAL_TIMG_EDGE_INT_BIT |
             MCAL_TIMG_LEVEL_INT_BIT | MCAL_TIMG_ALARM_EN_BIT);

    // set 16-bit prescaler to 80 (80 MHz / 80 = 1 MHz -> 1 us per tick)
    cfg &= ~MCAL_TIMG_DIVIDER_MASK;
    cfg |= ((TIMER_PRESCALER_DIV & 0xFFFFUL) << MCAL_TIMG_DIVIDER_SHIFT);
    MCAL_TIMG1_T0CONFIG_REG = cfg;

    // reset 64-bit counter to 0
    MCAL_TIMG1_T0LOADLO_REG = 0UL;
    MCAL_TIMG1_T0LOADHI_REG = 0UL;
    MCAL_TIMG1_T0LOAD_REG   = 1UL;

    // start the timer
    MCAL_TIMG1_T0CONFIG_REG = cfg | MCAL_TIMG_EN_BIT;
}

uint64_t timer_get_us(void)
{
    // trigger hardware latch and wait until hardware finishes copying the 64-bit count
    MCAL_TIMG1_T0UPDATE_REG = MCAL_TIMG_UPDATE_BIT;
    while (MCAL_TIMG1_T0UPDATE_REG & MCAL_TIMG_UPDATE_BIT)
    {
    }

    // read latched low and high 32-bit halves and combine into 64-bit microseconds
    uint32_t lo = MCAL_TIMG1_T0LO_REG;
    uint32_t hi = MCAL_TIMG1_T0HI_REG;
    return ((uint64_t)hi << 32) | (uint64_t)lo;
}

void timer_wait_until(uint64_t target_us)
{
    // wait until hardware counter reaches the exact scheduled timestamp
    while (timer_get_us() < target_us)
    {
    }
}

void timer_delay_us(uint32_t delay_us)
{
    timer_wait_until(timer_get_us() + (uint64_t)delay_us);
}
