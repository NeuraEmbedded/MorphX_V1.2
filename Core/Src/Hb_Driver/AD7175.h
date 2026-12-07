/*
 * AD7175.h
 *
 *  Created on: May 24, 2024
 *      Author: Sugam Patel
 */

#ifndef SRC_DRIVERS_INC_AD7175_H_
#define SRC_DRIVERS_INC_AD7175_H_

#include "AD7175_Reg.h"
#include "stm32h7xx_hal.h"
#include "stdlib.h"
#include "stdio.h"
#include "string.h"
#include "stm32h7xx_ll_exti.h"
#include "stm32h7xx_ll_system.h"

#define AD7175_CRC_POLYNOMIAL 0x07 // x^8 + x^2 + x +1 (MSB first)
#define AD7175_CRC_CHECK_CODE 0xF3

#define POINTS_PER_BUFFER 2048

typedef struct {
    uint32_t high_ref[POINTS_PER_BUFFER];
    uint32_t high_sample[POINTS_PER_BUFFER];
    uint32_t low_ref[POINTS_PER_BUFFER];
    uint32_t low_sample[POINTS_PER_BUFFER];
    int high_ref_count;
    int high_sample_count;
    int low_ref_count;
    int low_sample_count;
} Hb_DataBuffers;

// ADC handle structure definition
typedef struct
{
    GPIO_TypeDef *cs_port;       // Chip Select (CS) GPIO port
    uint32_t cs_pin;             // Chip Select (CS) GPIO pin number
    SPI_HandleTypeDef *hspi;     // Pointer to the SPI handle for communication

} ADC_Handle;

void ADC_init(ADC_Handle *handle);
void ADC_initreg(ADC_Handle *handle);
uint32_t ADC_readreg(ADC_Handle *handle, register_enum_t address);
void ADC_writereg(ADC_Handle *handle, register_enum_t address, uint32_t pdata);
void ADCcs_enable(ADC_Handle *handle);
void ADCcs_disable(ADC_Handle *handle);
void ADC_set_mode_reg(ADC_Handle *handle,ADCMODE_Reg_t *h_mode);
uint16_t ADC_ID(ADC_Handle *handle);
uint16_t ADC_get_ID(ADC_Handle *handle);
void ADC_reset(ADC_Handle *handle);
STATUS_Reg_t ADC_get_status(ADC_Handle *handle);
void ADC_set_adcmode_reg(ADC_Handle *handle, ADCMODE_Reg_t h_mode);
void ADC_set_ifmode_reg(ADC_Handle *handle);
void ADC_set_regcheck_reg(ADC_Handle *handle, REGCHECK_Reg_t h_regcheck);
void ADC_set_data_reg(ADC_Handle *handle, DATA_Reg_t h_data);
void ADC_set_gpiocon_reg(ADC_Handle *handle, GPIOCON_Reg_t *h_gpiocon);
void ADC_set_id_reg(ADC_Handle *handle, ID_Reg_t h_id);
void ADC_set_ch_reg(ADC_Handle *handle, uint8_t channel, CH_Reg_t *h_ch);
void ADC_set_setupcon_reg(ADC_Handle *handle, uint8_t channel, SETUPCON_Reg_t *h_setupcon);
void ADC_set_filtcon_reg(ADC_Handle *handle, uint8_t channel, FILTCON_Reg_t *h_filtcon);
void ADC_set_offset_reg(ADC_Handle *handle, uint8_t channel, OFFSET_Reg_t *h_offset);
void ADC_set_gain_reg(ADC_Handle *handle, uint8_t channel, GAIN_Reg_t *h_gain);

uint8_t calculate_crc8(uint32_t data);
void store_data(Hb_DataBuffers *hbuf,uint32_t data);
float GetCurrentFromADC(uint32_t adc_code);
#endif /* SRC_DRIVERS_INC_AD7175_H_ */
