#include "gpio_register.h"
#include "gpio_interface.h"
#include "gpio_config.h"

void gpio_init_pin(int PIN_NUM, PIN_MODE MODE, uint32_t LEVEL)
{
    if (MCAL_IO_MUX_REG_ADDR[PIN_NUM] == 0UL || PIN_NUM > MCAL_GPIO_MAX_PINS || PIN_NUM < 0)
    {
        return;
    }
    if (MODE == OUTPUT && PIN_NUM >= 34)
    {
        return;
    }

    //this is the value stored in the IO mux register of this pin
    uint32_t IO_MUX = MCAL_REG32(MCAL_IO_MUX_REG_ADDR[PIN_NUM]);
    //first I clear the field of func in IO mux
    IO_MUX &= ~MCAL_IO_MUX_MCU_SEL_MASK;
    //then I write two in it
    IO_MUX |= (0x2 << MCAL_IO_MUX_MCU_SEL_SHIFT);
    //now it is set to GPIO mode

    //this clears the two bits for pull_up and pull_down till I make the logic for them
    IO_MUX &= ~MCAL_IO_MUX_FUN_WPU_BIT;
    IO_MUX &= ~MCAL_IO_MUX_FUN_WPD_BIT;

    //this sets the drive power
    IO_MUX &= ~MCAL_IO_MUX_FUN_DRV_MASK;
    IO_MUX |= ((LEVEL & 0x3UL) << MCAL_IO_MUX_FUN_DRV_SHIFT);

    //this sets the mode bit
    if(MODE == OUTPUT)
    {
        IO_MUX &= ~MCAL_IO_MUX_FUN_IE_BIT;
        MCAL_GPIO_FUNC_OUT_SEL_REG(PIN_NUM) = MCAL_GPIO_SIMPLE_OUTPUT_SIG;
    }
    else{IO_MUX |= MCAL_IO_MUX_FUN_IE_BIT;}

    //write the changes back
    MCAL_REG32(MCAL_IO_MUX_REG_ADDR[PIN_NUM]) = IO_MUX;

    if(MODE == OUTPUT)
    {
        MCAL_GPIO_OUT_W1TC_REG = (0x1 << PIN_NUM);
        MCAL_GPIO_ENABLE_W1TS_REG  = (0x1 << PIN_NUM);
    }
    else{MCAL_GPIO_ENABLE_W1TC_REG  = (0x1 << PIN_NUM);}
}

void gpio_write_pin(int pin_num, PIN_LEVEL level)
{
    if (pin_num < 0 || pin_num >= 34 || MCAL_IO_MUX_REG_ADDR[pin_num] == 0UL)
    {
        return;
    }

    // atomic set/clear using W1TS and W1TC
    if (pin_num < 32)
    {
        uint32_t mask = (1UL << pin_num);
        if (level == HIGH) { MCAL_GPIO_OUT_W1TS_REG = mask; }
        else               { MCAL_GPIO_OUT_W1TC_REG = mask; }
    }
    else
    {
        uint32_t mask = (1UL << (pin_num - 32));
        if (level == HIGH) { MCAL_GPIO_OUT1_W1TS_REG = mask; }
        else               { MCAL_GPIO_OUT1_W1TC_REG = mask; }
    }
}

void gpio_toggle_level(int pin_num)
{
    if (pin_num < 0 || pin_num >= 34 || MCAL_IO_MUX_REG_ADDR[pin_num] == 0UL)
    {
        return;
    }

    // check current bit in OUT register, then flip using W1TC/W1TS
    if (pin_num < 32)
    {
        uint32_t mask = (1UL << pin_num);
        if (MCAL_GPIO_OUT_REG & mask) { MCAL_GPIO_OUT_W1TC_REG = mask; }
        else                          { MCAL_GPIO_OUT_W1TS_REG = mask; }
    }
    else
    {
        uint32_t mask = (1UL << (pin_num - 32));
        if (MCAL_GPIO_OUT1_REG & mask) { MCAL_GPIO_OUT1_W1TC_REG = mask; }
        else                           { MCAL_GPIO_OUT1_W1TS_REG = mask; }
    }
}

PIN_LEVEL gpio_read_level(int pin_num)
{
    if (pin_num < 0 || pin_num >= (int)MCAL_GPIO_MAX_PINS || MCAL_IO_MUX_REG_ADDR[pin_num] == 0UL)
    {
        return LOW;
    }

    // read current voltage state from IN register
    if (pin_num < 32)
    {
        return (MCAL_GPIO_IN_REG & (1UL << pin_num)) ? HIGH : LOW;
    }
    else
    {
        return (MCAL_GPIO_IN1_REG & (1UL << (pin_num - 32))) ? HIGH : LOW;
    }
}
