/*
 * File: gpio_register.h
 * Layer: MCAL - PRIVATE Hardware Register Map (ESP32)
 *
 * Reference: docs/esp32_technical_reference_manual_en.pdf
 *   - Chapter 6: IO MUX and GPIO Matrix (pp. 115-149)
 *   - Table 6.10-1: IO_MUX Pin Summary (p. 133)
 *   - Table 6.12-1: GPIO Matrix Register Summary (pp. 134-136)
 *   - Table 6.12-2: IO MUX Register Summary (pp. 136-137)
 *   - Register 6.34: IO_MUX_x_REG (p. 149)
 *
 * Note: Macros are prefixed with MCAL_ to avoid name clashes with ESP-IDF's
 *       built-in soc/gpio_reg.h headers if those are ever included elsewhere.
 */

#ifndef GPIO_REGISTER_H
#define GPIO_REGISTER_H

#include <stdint.h>

/* =========================================================================
 * Helper Macro for 32-bit Memory-Mapped Hardware Registers
 * ========================================================================= */
#define MCAL_REG32(addr)                (*(volatile uint32_t *)(addr))

/* =========================================================================
 * Peripheral Base Addresses (TRM Table 6.12-1 & Table 6.12-2)
 * ========================================================================= */
#define MCAL_GPIO_BASE                  (0x3FF44000UL)
#define MCAL_IO_MUX_BASE                (0x3FF49000UL)

/* =========================================================================
 * GPIO Matrix Registers (TRM Table 6.12-1, pp. 134-136)
 * ========================================================================= */

/* Output Data Registers (Pins 0-31) */
#define MCAL_GPIO_OUT_REG               MCAL_REG32(MCAL_GPIO_BASE + 0x0004UL) /* R/W */
#define MCAL_GPIO_OUT_W1TS_REG          MCAL_REG32(MCAL_GPIO_BASE + 0x0008UL) /* WO  */
#define MCAL_GPIO_OUT_W1TC_REG          MCAL_REG32(MCAL_GPIO_BASE + 0x000CUL) /* WO  */

/* Output Data Registers (Pins 32-39; use bit (pin - 32)) */
#define MCAL_GPIO_OUT1_REG              MCAL_REG32(MCAL_GPIO_BASE + 0x0010UL) /* R/W */
#define MCAL_GPIO_OUT1_W1TS_REG         MCAL_REG32(MCAL_GPIO_BASE + 0x0014UL) /* WO  */
#define MCAL_GPIO_OUT1_W1TC_REG         MCAL_REG32(MCAL_GPIO_BASE + 0x0018UL) /* WO  */

/* Output Enable / Direction Registers (Pins 0-31) */
#define MCAL_GPIO_ENABLE_REG            MCAL_REG32(MCAL_GPIO_BASE + 0x0020UL) /* R/W */
#define MCAL_GPIO_ENABLE_W1TS_REG       MCAL_REG32(MCAL_GPIO_BASE + 0x0024UL) /* WO  */
#define MCAL_GPIO_ENABLE_W1TC_REG       MCAL_REG32(MCAL_GPIO_BASE + 0x0028UL) /* WO  */

/* Output Enable / Direction Registers (Pins 32-39; use bit (pin - 32)) */
#define MCAL_GPIO_ENABLE1_REG           MCAL_REG32(MCAL_GPIO_BASE + 0x002CUL) /* R/W */
#define MCAL_GPIO_ENABLE1_W1TS_REG      MCAL_REG32(MCAL_GPIO_BASE + 0x0030UL) /* WO  */
#define MCAL_GPIO_ENABLE1_W1TC_REG      MCAL_REG32(MCAL_GPIO_BASE + 0x0034UL) /* WO  */

/* Input Data Registers (Read-Only) */
#define MCAL_GPIO_IN_REG                MCAL_REG32(MCAL_GPIO_BASE + 0x003CUL) /* RO  */
#define MCAL_GPIO_IN1_REG               MCAL_REG32(MCAL_GPIO_BASE + 0x0040UL) /* RO  */

/* Peripheral Output Function Select for Pin n (n = 0..39, stride = 4 bytes) */
#define MCAL_GPIO_FUNC_OUT_SEL_REG(n)   MCAL_REG32(MCAL_GPIO_BASE + 0x0530UL + (4UL * (uint32_t)(n)))

/* GPIO_FUNCn_OUT_SEL_CFG_REG Fields (TRM p. 147) */
#define MCAL_GPIO_FUNC_OUT_SEL_MASK     (0x1FFUL)   /* Bits [8:0] */
#define MCAL_GPIO_SIMPLE_OUTPUT_SIG     (0x100UL)   /* 256 = Simple GPIO output */

/* =========================================================================
 * IO_MUX_x_REG Bit Fields (TRM Register 6.34, p. 149)
 * ========================================================================= */
#define MCAL_IO_MUX_MCU_SEL_SHIFT       (12U)
#define MCAL_IO_MUX_MCU_SEL_MASK        (0x7UL << MCAL_IO_MUX_MCU_SEL_SHIFT)  /* Bits [14:12] */
#define MCAL_IO_MUX_FUNC_GPIO           (2UL)                                 /* Function 2 = GPIO for ALL pins */

#define MCAL_IO_MUX_FUN_DRV_SHIFT       (10U)
#define MCAL_IO_MUX_FUN_DRV_MASK        (0x3UL << MCAL_IO_MUX_FUN_DRV_SHIFT)  /* Bits [11:10] (0..3) */

#define MCAL_IO_MUX_FUN_IE_BIT          (1UL << 9)   /* Bit 9: Input enable */
#define MCAL_IO_MUX_FUN_WPU_BIT         (1UL << 8)   /* Bit 8: Internal weak pull-up */
#define MCAL_IO_MUX_FUN_WPD_BIT         (1UL << 7)   /* Bit 7: Internal weak pull-down */

/* =========================================================================
 * IO_MUX Register Lookup Table Indexed by GPIO Number (0..39)
 * Source: TRM Table 6.12-2 (pp. 136-137) & Table 6.10-1 (p. 133)
 *
 * Entries set to 0UL are either:
 *   - Connected to internal SPI Flash on ESP32-WROOM-32 (GPIO 6..11)
 *   - Not bonded / non-existent on ESP32-WROOM-32 (GPIO 20, 24, 28..31)
 * Check (MCAL_IO_MUX_REG_ADDR[pin] == 0UL) in your driver to reject them!
 * ========================================================================= */
#define MCAL_GPIO_MAX_PINS              (40U)

static const uint32_t MCAL_IO_MUX_REG_ADDR[MCAL_GPIO_MAX_PINS] = {
    [0]  = MCAL_IO_MUX_BASE + 0x0044UL, /* GPIO0  (strapping pin) */
    [1]  = MCAL_IO_MUX_BASE + 0x0088UL, /* GPIO1  (U0TXD) */
    [2]  = MCAL_IO_MUX_BASE + 0x0040UL, /* GPIO2  (strapping pin / onboard LED) */
    [3]  = MCAL_IO_MUX_BASE + 0x0084UL, /* GPIO3  (U0RXD) */
    [4]  = MCAL_IO_MUX_BASE + 0x0048UL, /* GPIO4  */
    [5]  = MCAL_IO_MUX_BASE + 0x006CUL, /* GPIO5  (strapping pin) */

    /* GPIO 6..11: FORBIDDEN (wired to internal SPI Flash on ESP32-WROOM-32) */
    [6]  = 0UL,
    [7]  = 0UL,
    [8]  = 0UL,
    [9]  = 0UL,
    [10] = 0UL,
    [11] = 0UL,

    [12] = MCAL_IO_MUX_BASE + 0x0034UL, /* GPIO12 (MTDI / strapping pin) */
    [13] = MCAL_IO_MUX_BASE + 0x0038UL, /* GPIO13 (MTCK) */
    [14] = MCAL_IO_MUX_BASE + 0x0030UL, /* GPIO14 (MTMS) */
    [15] = MCAL_IO_MUX_BASE + 0x003CUL, /* GPIO15 (MTDO / strapping pin) */
    [16] = MCAL_IO_MUX_BASE + 0x004CUL, /* GPIO16 */
    [17] = MCAL_IO_MUX_BASE + 0x0050UL, /* GPIO17 */
    [18] = MCAL_IO_MUX_BASE + 0x0070UL, /* GPIO18 */
    [19] = MCAL_IO_MUX_BASE + 0x0074UL, /* GPIO19 */

    [20] = 0UL,                         /* GPIO20: unavailable on WROOM-32 */

    [21] = MCAL_IO_MUX_BASE + 0x007CUL, /* GPIO21 */
    [22] = MCAL_IO_MUX_BASE + 0x0080UL, /* GPIO22 */
    [23] = MCAL_IO_MUX_BASE + 0x008CUL, /* GPIO23 */

    [24] = 0UL,                         /* GPIO24: does not exist */

    [25] = MCAL_IO_MUX_BASE + 0x0024UL, /* GPIO25 (RTC / DAC_1) */
    [26] = MCAL_IO_MUX_BASE + 0x0028UL, /* GPIO26 (RTC / DAC_2) */
    [27] = MCAL_IO_MUX_BASE + 0x002CUL, /* GPIO27 (RTC) */

    /* GPIO 28..31: do not exist */
    [28] = 0UL,
    [29] = 0UL,
    [30] = 0UL,
    [31] = 0UL,

    [32] = MCAL_IO_MUX_BASE + 0x001CUL, /* GPIO32 (RTC) */
    [33] = MCAL_IO_MUX_BASE + 0x0020UL, /* GPIO33 (RTC) */

    /* GPIO 34..39: INPUT-ONLY (no output driver, no internal pull-up/pull-down) */
    [34] = MCAL_IO_MUX_BASE + 0x0014UL, /* GPIO34 (Input-only) */
    [35] = MCAL_IO_MUX_BASE + 0x0018UL, /* GPIO35 (Input-only) */
    [36] = MCAL_IO_MUX_BASE + 0x0004UL, /* GPIO36 (Input-only) */
    [37] = MCAL_IO_MUX_BASE + 0x0008UL, /* GPIO37 (Input-only) */
    [38] = MCAL_IO_MUX_BASE + 0x000CUL, /* GPIO38 (Input-only) */
    [39] = MCAL_IO_MUX_BASE + 0x0010UL, /* GPIO39 (Input-only) */
};

#endif /* GPIO_REGISTER_H */
