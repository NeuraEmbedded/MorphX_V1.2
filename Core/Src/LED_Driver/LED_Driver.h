
/*
 * LED_Driver.h
 *
 *  Created on: Jan 18, 2024
 *      Author: Sugam Patel
 */

#ifndef LED_DRIVER_INC_LED_DRIVER_H_
#define LED_DRIVER_INC_LED_DRIVER_H_

#include "AD5686.h"
#include "string.h"
#include "stdbool.h"
#include "stm32h7xx_hal.h"
#include "Driver_Config.h"
#include "hardware_layer.h"

#define TOTAL_NUM_LEDS 8
#define MAX_BRIGHTNESS_VAL 65535
#define MIN_BRIGHTNESS_VAL 0

#define LED1 0
#define LED2 1
#define LED3 2
#define LED4 3
#define LED5 4
#define LED6 5
#define LED7 6 //dark
#define LED8 7 //dark


/**
 * @brief Structure defining the DAC handle for controlling DAC-related peripherals.
 *
 * This structure encapsulates the necessary information for handling a DAC (Digital-to-Analog Converter).
 * It includes pointers to the GPIO port, SPI peripheral, and the pin associated with the chip select (CS)
 * functionality. This handle allows for organized and efficient management of DAC-related configurations.
 *
 * @note Ensure that the provided pointers and values are correctly initialized before using this handle.
 *
 * @param cs_port Pointer to the GPIO port used for chip select (CS) control.
 * @param hspi Pointer to the SPI peripheral associated with the DAC.
 * @param cs_pin The specific pin on the GPIO port used for chip select (CS).
 */

typedef struct {

	SPI_HandleTypeDef *hspi ;
	GPIO_TypeDef *cs_port ;
	uint32_t cs_pin;

} DAC_Handle;

/**
 * @brief Structure defining the handle for controlling a clock-related LED.
 *
 * This structure encapsulates the necessary information for handling a clock-related LED.
 * It includes pointers to the GPIO port and the pin associated with the LED.
 * This handle enables organized and efficient management of clock-related LED configurations.
 *
 * @note Ensure that the provided pointers and values are correctly initialized before using this handle.
 *
 * @param led_port Pointer to the GPIO port used for controlling the clock-related LED.
 * @param led_pin The specific pin on the GPIO port used for controlling the clock-related LED.
 */

typedef struct {
	uint8_t ch_num;
	GPIO_TypeDef *led_port ;
	uint32_t led_pin;
	DAC_Handle h_dac;
}LED_Handle;


typedef struct{
	int32_t brightness_val[TOTAL_NUM_LEDS]; /* Define current ( brightness) of LEDs */
	bool	state[TOTAL_NUM_LEDS]; /*	 ON or OFF state 	*/
	int8_t flags[TOTAL_NUM_LEDS]; /* flags which LEDs need to change */

}LED_Buf;


stat_t cs_enable (DAC_Handle *dac_handle);
stat_t cs_disable (DAC_Handle *dac_handle);
stat_t led_on(LED_Handle *hclk);
stat_t led_off(LED_Handle *hclk);
stat_t led_state_set(LED_Handle* h_led, bool led_state);
stat_t led_toggle(LED_Handle *hclk);
stat_t led_set_brightness( LED_Handle *h_led, uint16_t value);

stat_t darkfield_led_state_set(uint8_t led_index,bool led_state);
stat_t darkfield_led_set_brightness(uint8_t led_index,uint16_t value);
char get_ledtype(uint8_t led_num);


#endif /* LED_DRIVER_INC_LED_DRIVER_H_ */
