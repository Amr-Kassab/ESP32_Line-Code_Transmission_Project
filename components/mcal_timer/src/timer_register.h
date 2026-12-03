#ifndef TIMER_REGISTER_H
#define TIMER_REGISTER_H

#include <stdint.h>

#define MCAL_REG32(addr)                (*(volatile uint32_t *)(addr))

// DPORT peripheral clock & reset registers (enable TIMG1)
#define MCAL_DPORT_BASE                 (0x3FF00000UL)
#define MCAL_DPORT_PERIP_CLK_EN_REG     MCAL_REG32(MCAL_DPORT_BASE + 0x00C0UL)
#define MCAL_DPORT_PERIP_RST_EN_REG     MCAL_REG32(MCAL_DPORT_BASE + 0x00C4UL)
#define MCAL_DPORT_TIMG1_BIT            (1UL << 15)

// Timer Group 1, Timer 0 registers (TRM Table 10.3, p. 225)
#define MCAL_TIMG1_BASE                 (0x3FF60000UL)
#define MCAL_TIMG1_T0CONFIG_REG         MCAL_REG32(MCAL_TIMG1_BASE + 0x0000UL) /* R/W */
#define MCAL_TIMG1_T0LO_REG             MCAL_REG32(MCAL_TIMG1_BASE + 0x0004UL) /* RO  */
#define MCAL_TIMG1_T0HI_REG             MCAL_REG32(MCAL_TIMG1_BASE + 0x0008UL) /* RO  */
#define MCAL_TIMG1_T0UPDATE_REG         MCAL_REG32(MCAL_TIMG1_BASE + 0x000CUL) /* R/W */
#define MCAL_TIMG1_T0LOADLO_REG         MCAL_REG32(MCAL_TIMG1_BASE + 0x0018UL) /* R/W */
#define MCAL_TIMG1_T0LOADHI_REG         MCAL_REG32(MCAL_TIMG1_BASE + 0x001CUL) /* R/W */
#define MCAL_TIMG1_T0LOAD_REG           MCAL_REG32(MCAL_TIMG1_BASE + 0x0020UL) /* WO  */

// TIMG1_T0CONFIG_REG bit fields (TRM Register 10.1, p. 227)
#define MCAL_TIMG_EN_BIT                (1UL << 31)     /* enable counter */
#define MCAL_TIMG_INCREASE_BIT          (1UL << 30)     /* 1 = count up, 0 = count down */
#define MCAL_TIMG_AUTORELOAD_BIT        (1UL << 29)     /* auto-reload on alarm */
#define MCAL_TIMG_DIVIDER_SHIFT         (13U)
#define MCAL_TIMG_DIVIDER_MASK          (0xFFFFUL << MCAL_TIMG_DIVIDER_SHIFT) /* bits [28:13] */
#define MCAL_TIMG_EDGE_INT_BIT          (1UL << 12)     /* edge interrupt enable */
#define MCAL_TIMG_LEVEL_INT_BIT         (1UL << 11)     /* level interrupt enable */
#define MCAL_TIMG_ALARM_EN_BIT          (1UL << 10)     /* alarm enable */

// TIMG1_T0UPDATE_REG latch trigger bit (bit 31 self-clears when latched)
#define MCAL_TIMG_UPDATE_BIT            (1UL << 31)

#endif
