/*
 * LED_Driver.c
 *
 *  Created on: Jan 18, 2024
 *      Author: Sugam Patel
 */

#include "LED_Driver.h"
#include "util.h"

uint8_t led_channel[15] = {1, 2, 4, 1, 2, 4, 1, 2, 4, 1, 2, 4, 1, 2, 4};
/*buffer to store last dark ring data*/
uint16_t dark_brihgtness[2] = {0};

extern TIM_HandleTypeDef htim4;

/*@brief get the type led in char
 * @param LED_Handle pointer
 * */

char get_ledtype(uint8_t led_num)
{
	char ret_value;
	switch (led_num)
	{
	case 0:
		ret_value = 'X';
		break;
	case 1:
		ret_value = 'Y';
		break;

	case 2:
		ret_value = 'Z';
		break;

	case 3:
		ret_value = 'U';
		break;

	case 4:
		ret_value = 'V';
		break;

	case 5:
		ret_value = 'W';
		break;
	case 6:
		ret_value = 'A';
		break;
	case 7:
		ret_value = 'B';
		break;
	default:
		ret_value = 'E';
		break;
	}

	return ret_value;
}

/**
 * @brief Enable the Chip Select (CS) signal for the DAC.
 *
 * This function is responsible for enabling the Chip Select (CS) signal for the Digital-to-Analog Converter (DAC).
 *
 * @param dac_handle Pointer to the DAC_Handle structure representing the DAC instance.
 */

stat_t cs_enable(DAC_Handle *dac_handle)
{

	return (GPIO_Write_Pin(dac_handle->cs_port, dac_handle->cs_pin, PIN_LOW));
}

/**
 * @brief Disables the current source for a DAC.
 *
 * This function is responsible for disabling the current source associated
 * with the given DAC handle. It ensures that the DAC is no longer generating
 * a current output.
 *
 * @param dac_handle Pointer to the DAC_Handle structure for the target DAC.
 */

stat_t cs_disable(DAC_Handle *dac_handle)
{

	return (GPIO_Write_Pin(dac_handle->cs_port, dac_handle->cs_pin, PIN_HIGH));
}

/**
 * @brief Turns on the LED controlled by the specified clock handle.
 *
 * This function is responsible for activating the LED associated with the
 * given clock handle. It ensures that the LED is in the "on" state, typically
 * by configuring the necessary hardware settings.
 *
 * @param hclk Pointer to the CLK_Handle structure for the relevant clock.
 */

stat_t led_on(LED_Handle *h_led)
{

	return (GPIO_Write_Pin(h_led->led_port, h_led->led_pin, PIN_HIGH));
}

/**
 * @brief Turns off the LED controlled by the specified clock handle.
 *
 * This function is responsible for deactivating the LED associated with the
 * given clock handle. It ensures that the LED is in the "off" state, typically
 * by configuring the necessary hardware settings.
 *
 * @param hclk Pointer to the CLK_Handle structure for the relevant clock.
 */

stat_t led_off(LED_Handle *h_led)
{

	return (GPIO_Write_Pin(h_led->led_port, h_led->led_pin, PIN_LOW));
}

/*
 * Set the LED state based on the led_state parameter
 */

stat_t led_state_set(LED_Handle *h_led, bool led_state)
{

	if (led_state == true)
	{
		return (led_on(h_led));
	}
	else
	{
		return (led_off(h_led));
	}
}

/**
 * @brief Toggles the state of the LED controlled by the specified clock handle.
 *
 * This function is responsible for changing the state of the LED associated
 * with the given clock handle. If the LED is currently on, it will be turned
 * off, and vice versa. This is achieved by toggling the relevant hardware settings.
 *
 * @param hclk Pointer to the CLK_Handle structure for the relevant clock.
 */

stat_t led_toggle(LED_Handle *h_led)
{
	return (GPIO_Toggle_Pin(h_led->led_port, h_led->led_pin));
}

/**
 * @brief Sets the brightness level for a specific channel of a DAC.
 *
 * This function allows you to configure the brightness of a specific channel
 * controlled by the given LED  handle. The brightness is determined by the provided
 * value, typically ranging from 0 to 65535 (16-bit). The specific action is based
 * on the given command, such as adjusting the brightness directly or applying a
 * specific command to control the brightness.
 *
 * @param LED_Handle Pointer to the LED_Handle structure for the target LED.
 * @param value The brightness value to be set for the specified channel.
 */

stat_t led_set_brightness(LED_Handle *h_led, uint16_t value)
{
	stat_t status;
	DAC_Command command = OUTPUT_DAC;
	value = constrain(value, MIN_BRIGHTNESS_VAL, MAX_BRIGHTNESS_VAL);

	uint8_t data[3] = {(command << 4) | ((led_channel[h_led->ch_num]) & 0xF),
					   (value >> 8) & 0xFF,
					   value & 0xFF};

	(value > 0) ? led_on(h_led) : led_off(h_led); /* set LED state */

	if ((status = Reconfig_SPI_CKPH(h_led->h_dac.hspi, SPI_POLARITY_LOW, SPI_PHASE_2EDGE) != STAT_OK))
	{
		Error_loop(status); // CPOL:- HIGH CPOH:- 2 EDGE
	}

	cs_enable(&h_led->h_dac);
	// TODO : receheck this api
	// SPI_Transmit(h_led->h_dac.hspi, data,3);
	HAL_SPI_Transmit(h_led->h_dac.hspi, data, sizeof(data), 100);
	cs_disable(&h_led->h_dac);

	return status;
}

char command_dark[20] = {0};

/* turn ON or OFF dark field LED  */
stat_t darkfield_led_state_set(uint8_t led_index, bool led_state)
{
	uint8_t status = STAT_OK;
	//static char command[20] = {0};
	int len = 0;
	memset(command_dark, '\0', sizeof(command_dark));
	if (led_index == 6)
	{

		if (led_state == 1)
		{
#if(NEW_DARK_FIELD_BOARD == 1)
			uint32_t darkFieldMapvalue = (dark_brihgtness[0]*100)/65000;
			TIM4->CCR3 = darkFieldMapvalue;
#else
			len = snprintf(command_dark, sizeof(command_dark) ,"%u A\r\n", dark_brihgtness[0]); // Convert to string
#endif
		}
		else
		{
			uint16_t brightness = 0;
#if(NEW_DARK_FIELD_BOARD == 1)
			TIM4->CCR3 = brightness;
#else
			len = snprintf(command_dark,sizeof(command_dark) ,"%u A\r\n", brightness); // Convert to string
#endif
		}
	}

	else if (led_index == 7)
	{

		if (led_state == 1)
		{
#if(NEW_DARK_FIELD_BOARD == 1)
			uint32_t darkFieldMapvalue = (dark_brihgtness[1]*100)/65000;
			TIM4->CCR4 = darkFieldMapvalue;
#else
			len = snprintf(command_dark, sizeof(command_dark),"%u B\r\n", dark_brihgtness[1]); // Convert to string
#endif

		}
		else
		{
			uint16_t brightness = 0;
#if(NEW_DARK_FIELD_BOARD == 1)
			TIM4->CCR4 = brightness;
#else
			len = snprintf(command_dark,sizeof(command_dark), "%u B\r\n", brightness); // Convert to string
#endif
		}
	}
#if(NEW_DARK_FIELD_BOARD == 0)
	if(HAL_UART_Transmit_IT(&huart9, (uint8_t *)command_dark, len) != HAL_OK){
			status = STAT_ERROR;
			//Error_Handler();
		}
#endif
	/*send data to uart9*/
//	status = send_data_darkfield(command_dark, len);

	return status;
}

stat_t darkfield_led_set_brightness(uint8_t led_index, uint16_t value)
{
	uint8_t status = STAT_OK;

	int len =0;
	memset(command_dark, '\0', sizeof(command_dark));
	if (led_index == 6)
	{
		dark_brihgtness[0] = value;//cm.gn.target[6];
#if(NEW_DARK_FIELD_BOARD == 1)
		uint32_t darkFieldMapvalue = (dark_brihgtness[0]*100)/65000;
		TIM4->CCR3 = darkFieldMapvalue;
#else
		len = snprintf(command_dark, sizeof(command_dark),"%u A\r\n", dark_brihgtness[0]); // Convert to string
#endif
	}

	else if (led_index == 7)
	{
		dark_brihgtness[1] = value;//cm.gn.target[7];
#if(NEW_DARK_FIELD_BOARD == 1)
		uint32_t darkFieldMapvalue = (dark_brihgtness[1]*100)/65000;
		TIM4->CCR4 = darkFieldMapvalue;
#else
		len = snprintf(command_dark,sizeof(command_dark), "%u B\r\n", dark_brihgtness[1]); // Convert to string
#endif
	}

#if(NEW_DARK_FIELD_BOARD == 0)

	if(HAL_UART_Transmit_IT(&huart9, (uint8_t *)command_dark, len) != HAL_OK){
			status = STAT_ERROR;
			//Error_Handler();
		}
#endif
	/* send data to Uart9 */
//	status = send_data_darkfield(command_dark, strlen(command_dark));
	return status;
}
