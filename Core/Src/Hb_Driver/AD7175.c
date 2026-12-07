/*
 * AD7175.c
 *
 *  Created on: May 24, 2024
 *      Author: Sugam Patel
 */

#include "main.h"
#include "AD7175.h"
#include "stdbool.h"
#include "hardware_layer.h"
uint16_t id;
extern bool *led_state;
extern uint8_t current_channel;

void ADCcs_enable(ADC_Handle *handle)
{

	GPIO_Write_Pin(handle->cs_port, handle->cs_pin, PIN_LOW);
}

void ADCcs_disable(ADC_Handle *handle)
{
	GPIO_Write_Pin(handle->cs_port, handle->cs_pin, PIN_HIGH);
}

void ADC_writereg(ADC_Handle *handle, register_enum_t address, uint32_t pdata)
{

	//	CRC_8_init();

	COMMS_Reg_t command;
	command.RA = ADC_registers[address].addr;
	command.RW = 0;
	command.WEN = 0;

	uint8_t len = ADC_registers[address].size;

	uint8_t txdata[len + 2];

	memset(txdata, 0, sizeof(txdata));

	txdata[0] = command.value;

	for (uint8_t i = len; i > 0; i--)
	{
		txdata[i] = pdata & 0xFF;
		pdata >>= 8;
	}

	uint32_t crc_data = 0;

	for (uint8_t i = 0; i <= len; i++)
	{
		crc_data <<= 8;
		crc_data |= txdata[i];
	}
	uint8_t crc = calculate_crc8(crc_data);
	txdata[len + 1] = crc;

	ADCcs_enable(handle);
	//delay_us(1);
	//SPI_Transmit(handle->hspi, txdata, sizeof(txdata));
	//SPI_data_transmit(handle->hspi, txdata, sizeof(txdata));
	//delay_us(1);
	HAL_SPI_Transmit(handle->hspi, txdata, sizeof(txdata), 100);
	ADCcs_disable(handle);
}

 uint64_t crc_check =0;
uint32_t ADC_readreg(ADC_Handle *handle, register_enum_t address)
{

	static uint32_t previous_value = 0;


	COMMS_Reg_t command;
	command.RA = ADC_registers[address].addr;
	command.RW = 1;
	command.WEN = 0;

	uint8_t len = ADC_registers[address].size;

	uint8_t txdata[len + 2]; // +1 for command
	uint8_t rxdata[len + 2]; // +1 for command, +1 for CRC

	memset(txdata, 0, sizeof(txdata));
	txdata[0] = command.value;
	uint32_t data = 0;

	ADCcs_enable(handle);
	/* TODO: add a Hardware layer API to transmit and receive */


	HAL_SPI_TransmitReceive(handle->hspi, txdata, rxdata, len + 2, 100);
	ADCcs_disable(handle);

	uint8_t received_crc = rxdata[len + 1];

	for (uint8_t i = 1; i <= len; i++)
	{
		data <<= 8;
		data |= rxdata[i];
	}
	uint32_t crc_data = (command.value << (len * 8)) | data;
	uint8_t calculated_crc = calculate_crc8(crc_data);

	if (calculated_crc != received_crc)
	{
		crc_check++;
		return previous_value;

	}

	else
	{
		previous_value = data;
		return data;
	}
}

uint16_t ADC_ID(ADC_Handle *handle)
{

	uint16_t id = ADC_readreg(handle, ID);
	return id;
}
void ADC_init(ADC_Handle *handle)
{

	__HAL_SPI_DISABLE(handle->hspi);
	Set_SPI3_ClockPin_Pull(GPIO_PULLUP);

	handle->hspi->Instance = SPI3;
	handle->hspi->Init.Mode = SPI_MODE_MASTER;
	handle->hspi->Init.Direction = SPI_DIRECTION_2LINES;
	handle->hspi->Init.DataSize = SPI_DATASIZE_8BIT;
	handle->hspi->Init.CLKPolarity = SPI_POLARITY_HIGH;
	handle->hspi->Init.CLKPhase = SPI_PHASE_2EDGE;
	handle->hspi->Init.NSS = SPI_NSS_SOFT;
	handle->hspi->Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
	HAL_SPI_Init(handle->hspi);

	if (HAL_SPI_Init(handle->hspi) != HAL_OK)
	{
		Error_Handler();
	}

	HAL_GPIO_WritePin(handle->cs_port, handle->cs_pin, GPIO_PIN_SET);
	ADC_set_ifmode_reg(handle);
	// ADC_writereg(handle, IFMODE, 0x0008);
	ADC_writereg(handle, ADCMODE, 0x8024);
	ADC_writereg(handle, GPIOCON, 0x080C);
	ADC_writereg(handle, CH0, 0x8001);
	//		ADC_writereg(handle, CH1, 0x8043);
	ADC_writereg(handle, SETUPCON0, 0x1320);
	ADC_writereg(handle, FILTCON0, 0x0507);

	LL_EXTI_InitTypeDef exti_initstruct;

	exti_initstruct.Line_0_31 = LL_EXTI_LINE_11;
	exti_initstruct.LineCommand = ENABLE;
	exti_initstruct.Mode = LL_EXTI_MODE_IT;
	exti_initstruct.Trigger = LL_EXTI_TRIGGER_FALLING;

	LL_EXTI_Init(&exti_initstruct);
	LL_SYSCFG_SetEXTISource(LL_SYSCFG_EXTI_PORTC, LL_SYSCFG_EXTI_LINE11);

	NVIC_DisableIRQ(EXTI15_10_IRQn);
	LL_EXTI_DisableIT_0_31(LL_EXTI_LINE_11);
	LL_EXTI_ClearFlag_0_31(LL_EXTI_LINE_11);

	NVIC_SetPriority(EXTI15_10_IRQn, 7);
}

void ADC_reset(ADC_Handle *handle)
{

	uint8_t reset_data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

	ADCcs_enable(handle);
	// SPI_Transmit(handle->hspi, reset_data, sizeof(reset_data));
	// TODO: hw layer api
	HAL_SPI_Transmit(handle->hspi, reset_data, 8, 100);
	ADCcs_disable(handle);
}

uint8_t ADC_status(ADC_Handle *handle)
{
	uint8_t value = ADC_readreg(handle, STATUS);
	return value;
}

void ADC_set_mode_reg(ADC_Handle *handle, ADCMODE_Reg_t *h_mode)
{

	h_mode->CLOCKSEL = INTERNAL_OSC;
	h_mode->DELAY = DELAY_16us;
	h_mode->MODE = STANDBY;
	h_mode->REF_EN = 1;
	h_mode->SING_CYC = 0;
	h_mode->HIDE_DELAY = 0;

	ADC_writereg(handle, ADCMODE, h_mode->value);
}

void ADC_set_ifmode_reg(ADC_Handle *handle)
{

	IFMODE_Reg_t *h_ifmode = {0};

	h_ifmode->CRC_EN = CRC_CHECKSUM_ENABLED;
	h_ifmode->CONTREAD = 0;
	h_ifmode->DATA_STAT = 0;
	h_ifmode->DOUT_RESET = 0;
	h_ifmode->ALT_SYNC = 0;
	h_ifmode->IOSTRENGTH = 0;
	h_ifmode->WL16 = 0;

	ADC_writereg(handle, IFMODE, h_ifmode->value);
}

void ADC_set_gpiocon_reg(ADC_Handle *handle, GPIOCON_Reg_t *h_gpiocon)
{

	h_gpiocon->GP_DATA0 = 0;
	h_gpiocon->GP_DATA1 = 0;
	h_gpiocon->OP_EN0 = 1;
	h_gpiocon->OP_EN1 = 1;
	h_gpiocon->IP_EN0 = 0;
	h_gpiocon->IP_EN1 = 1;
	h_gpiocon->ERR_DAT = 0;
	h_gpiocon->ERR_EN = ERR_INPUT;
	h_gpiocon->SYNC_EN = 1;
	h_gpiocon->MUX_IO = 0;

	ADC_writereg(handle, GPIOCON, h_gpiocon->value);
}

void ADC_set_ch_reg(ADC_Handle *handle, uint8_t channel, CH_Reg_t *h_ch)
{

	h_ch->CH_EN = 1;
	h_ch->SETUP_SEL = SETUP_0;
	h_ch->AINPOS = AINPOS_AIN0;
	h_ch->AINNEG = AINNEG_AIN1;

	ADC_writereg(handle, CH0 + channel, h_ch->value);
}

void ADC_set_setupcon_reg(ADC_Handle *handle, uint8_t channel, SETUPCON_Reg_t *h_setupcon)
{

	ADC_writereg(handle, SETUPCON0 + channel, h_setupcon->value);
}

void ADC_set_filtcon_reg(ADC_Handle *handle, uint8_t channel, FILTCON_Reg_t *h_filtcon)
{

	h_filtcon->ODR = ODR_10000;
	h_filtcon->ORDER = ORDER_SINC3;
	h_filtcon->ENHFILT = ENHFILT_27SPS_47dB;
	h_filtcon->ENHFILTEN = 1;
	h_filtcon->SINC3_MAP = 0;

	ADC_writereg(handle, FILTCON0 + channel, h_filtcon->value);
}

void ADC_set_offset_reg(ADC_Handle *handle, uint8_t channel, OFFSET_Reg_t *h_offset)
{

	h_offset->OFFSET = 0xABCDEF;

	ADC_writereg(handle, OFFSET0 + channel, h_offset->value);
}

void ADC_set_gain_reg(ADC_Handle *handle, uint8_t channel, GAIN_Reg_t *h_gain)
{

	h_gain->GAIN = 0x654321;

	ADC_writereg(handle, GAIN0 + channel, h_gain->value);
}

uint8_t calculate_crc8(uint32_t data)
{

	uint32_t polynomial = 0x107;		// x^8 + x^2 + x + 1 (0x107 when including the implicit leading bit)
	uint64_t crc = (uint64_t)data << 8; // Left shift data by 8 bits (append 8 zeros at the end)

	for (int i = 39; i >= 8; i--)
	{
		if (crc & ((uint64_t)1 << i))
		{											// If the MSB is set
			crc ^= (uint64_t)polynomial << (i - 8); // Align polynomial and XOR
		}
	}

	return (uint8_t)crc; // The result is the CRC-8 checksum
}

void CRC_8_init()
{

	CRC->CR |= CRC_CR_RESET;
	CRC->POL = 0x107;
	CRC->CR = 2 << CRC_CR_POLYSIZE_Pos;
	CRC->INIT |= 0XFF;
}

void shift_left(uint8_t *array, int length)
{
	if (length > 1)
	{
		uint8_t temp = array[0]; // Store the first element
		for (int i = 0; i < length - 1; i++)
		{
			array[i] = array[i + 1]; // Shift elements to the left
		}
		array[length - 1] = temp; // Move the first element to the last position
	}
}

void adc_calibration(ADC_Handle *handle,CALIBRATION_MODES mode){

	ADCMODE_Reg_t h_adc = {0};
	STATUS_Reg_t h_status = {0};
	h_adc.value = ADC_readreg(handle, ADCMODE);

	switch(mode){
	case INTERNAL_ZERO_SCALE: h_adc.MODE = INTERNAL_OFFSET_CALIB;
	break;

	case SYSTEM_ZERO_SCALE: h_adc.MODE = SYSTEM_OFFSET_CALIB;
	break;

	case SYSTEM_FULL_SCALE: h_adc.MODE = SYSTEM_GAIN_CALIB;
	break;

	}

	ADC_writereg(handle, ADCMODE, h_adc.value);

	do{
		h_status.value = ADC_readreg(handle, STATUS);
	}
	while(h_status.RDY);

}

float ADC_to_voltage(int32_t adc_code) {
    float vin = ((float)(adc_code - 8388608.0f) / 8388608.0f) * 2.5f;
    return vin; // volts
}

float GetTemperatureFromADC(int32_t adc_code) {
    float vin = ADC_to_voltage(adc_code);        // Convert ADC to voltage
    return (vin / 0.000477f) - 273.15f;
}

float GetCurrentFromADC(uint32_t adc_code) {
    // Convert ADC code to input voltage
    float vin = ((float)adc_code / 16777215.0f) * 2.5f;

    // Use Ohm's Law: I = V / R
    return (vin / 25.0f)*1000.f; // Current in Amperes
}



