#include <stdint.h>
#include <string.h>
//#include "freertos/FreeRTOS.h"
//#include "freertos/task.h"
#include "gpio_interface.h"
#include "timer_interface.h"

#define AUDIO_GPIO          19
#define CH1_GPIO            15  
#define CH2_GPIO            18    
#define BR_PERIOD           20000U   // bit period in us
#define BR_HALF_PERIOD      (BR_PERIOD/2U) 
#define DISPLAY_PERIOD      300000U
#define DISPLAY_HALF_P      (DISPLAY_PERIOD/2U)
#define HIGH_TONE_HZ        2000U
#define LOW_TONE_HZ         1250U
#define START_BYTE          240U    // 11110000
#define END_BYTE            15U     // 00001111
#define PREAMBLE_BYTE       170U    // 10101010

typedef enum {
    NRZ = 0,
    MANCHESTER ,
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

static void set_display_level(int level, uint32_t duration, uint64_t *next_edge ){
switch (level)
 {   
    case 1:  //ch1= 3.3v , ch2 = 0, reading = 3.3v
        gpio_write_pin(CH1_GPIO , 1);
        gpio_write_pin(CH2_GPIO , 0);
        *next_edge += duration;
        timer_wait_until(*next_edge);

    break;
    case 0: //ch1=0 , ch2= 0 , reading =0
        gpio_write_pin(CH1_GPIO , 0);
        gpio_write_pin(CH2_GPIO , 0);
        *next_edge += duration;
        timer_wait_until(*next_edge);
    break;
    case -1: //ch1=0 , ch2= 3.3 , reading =-3.3v
        gpio_write_pin(CH1_GPIO , 0);
        gpio_write_pin(CH2_GPIO , 1);
        *next_edge += duration;
        timer_wait_until(*next_edge);
    break;
}

}

static void display_bit(int bit, line_code_type mode, uint64_t *next_edge){
switch (mode)
    {
        case NRZ:
            if (bit) { 
            set_display_level(1 , DISPLAY_PERIOD , next_edge);
            }
            else { 
            set_display_level(0 , DISPLAY_PERIOD , next_edge);

             }
            break;

            case P_NRZ:
            if (bit) { 
            set_display_level(1 , DISPLAY_PERIOD , next_edge);
            }
            else { 
            set_display_level(-1 , DISPLAY_PERIOD , next_edge);
             }
            break;


        case MANCHESTER:
            if (bit)
            {
            set_display_level(1 , DISPLAY_HALF_P , next_edge);
            set_display_level(-1 , DISPLAY_HALF_P , next_edge);
            }
            else
            {
            set_display_level(-1 , DISPLAY_HALF_P , next_edge);
            set_display_level(1 , DISPLAY_HALF_P , next_edge);
                
            }
            break;

            case BIPOLAR:
            if(bit){ //
            static int toggle = 0;
                if(toggle){
            set_display_level(1 , DISPLAY_PERIOD , next_edge);
                }
                else{
            set_display_level(-1 , DISPLAY_PERIOD , next_edge);
                }
            
            toggle = (toggle == 0)? 1:0 ;
            }
            else{
            set_display_level(0 , DISPLAY_PERIOD , next_edge);

            }

            break;
    }


}

static void send_bit(int bit, line_code_type mode, uint64_t *next_edge)
{
    switch (mode)
    {
        case NRZ: //actually polar nrz 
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
            break;
            case P_NRZ: break;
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

static void display_byte(uint8_t frame_byte, line_code_type mode, uint64_t *next_edge)
{
    for (int i = 7; i >= 0; i--)
    {
        uint8_t bit = (frame_byte >> i) & 1U;
        display_bit(bit, mode, next_edge);
    }
}


static void transmit(const char *text, line_code_type mode)
{
    uint64_t current_edge = timer_get_us();
    send_byte((uint8_t)PREAMBLE_BYTE , mode , &current_edge);
    send_byte((uint8_t)PREAMBLE_BYTE , mode , &current_edge);

    send_byte((uint8_t)236 , mode , &current_edge);
    send_byte((uint8_t)161 , mode , &current_edge);


     for(int i = 21 ;i>0 ; i--){

    for (size_t i = 0; i < strlen(text); i++)
    {
       // send_byte(START_BYTE, mode, &current_edge);
        send_byte((uint8_t)text[i], mode, &current_edge);
        //send_byte(END_BYTE, mode, &current_edge);
    }

    gpio_write_pin(AUDIO_GPIO, LOW);
}
}
static void display(const char *text, line_code_type mode)
{
    uint64_t current_edge = timer_get_us();

     for(int i = 21 ;i>0 ; i--){
    for (size_t i = 0; i < strlen(text); i++)
    {
       // display_byte(START_BYTE, mode, &current_edge);
        display_byte((uint8_t)text[i], mode, &current_edge);
        //display_byte(END_BYTE, mode, &current_edge);
    }

    gpio_write_pin(CH1_GPIO, LOW);
    gpio_write_pin(CH2_GPIO, LOW);

}
}



void app_main(void)
{
    gpio_init_pin(AUDIO_GPIO, OUTPUT, DRV_20MA);
    gpio_init_pin(CH1_GPIO, OUTPUT, DRV_20MA);
    gpio_init_pin(CH2_GPIO, OUTPUT, DRV_20MA);
    

    timer_init();

    char message[] = "G30";

    while (1)
    {
        
        transmit(message, NRZ);
       //display(message , NRZ);
       //display(message , MANCHESTER);
    timer_delay_us(1000000U);

       // vTaskDelay(pdMS_TO_TICKS(2000));
       //timer_delay_us(5000U);
    }
}
