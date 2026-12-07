/*
 * AD5686.h
 *
 *  Created on: Jan 18, 2024
 *      Author: Sugam Patel
 */

#ifndef LED_DRIVER_INC_AD5686_H_
#define LED_DRIVER_INC_AD5686_H_

/**
 * @brief Enumeration defining commands for DAC control.
 *
 * This enumeration lists various commands used for controlling a DAC (Digital-to-Analog Converter).
 * Each command represents a specific operation, such as writing input data, updating the DAC,
 * configuring the DAC output, enabling/disabling power, initiating a software reset, enabling
 * daisy chain mode, and enabling readback.
 */

typedef enum {

	NO_OPERATION   =  0X00,
	WRITE_INPUT    =  0X01,
	UPDATE_DAC     =  0X02,
	OUTPUT_DAC     =  0X03,
	POWER_DAC      =  0X04,
	SOFTWARE_RESET =  0X06,
	DAISY_CHAIN_EN =  0X08,
	READBACK_EN    =  0X09

} DAC_Command;


#endif /* LED_DRIVER_INC_AD5686_H_ */
