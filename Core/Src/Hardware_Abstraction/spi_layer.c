#include "hardware_layer.h"

int spi_error = 0;

void SPI_ClearBusyState(SPI_HandleTypeDef *hspi) {
    // Disable SPI
    __HAL_SPI_DISABLE(hspi);

    // Abort any ongoing transfers
    HAL_SPI_Abort(hspi);

    // Clear any error flags
    __HAL_SPI_CLEAR_OVRFLAG(hspi);
    __HAL_SPI_CLEAR_FREFLAG(hspi);

    // Reset the state to ready
    hspi->State = HAL_SPI_STATE_READY;

    // Re-enable SPI
    __HAL_SPI_ENABLE(hspi);
}

/* This API generally used by TMC5160 to send and receieve data */
uint8_t SPI_Transmit(SPI_HandleTypeDef *hspi, uint8_t* pData,uint16_t size){

	uint8_t rec_data[5];
	 HAL_StatusTypeDef status ;
	// Transmit and receive data
	 //TODO: need to re-check and optimize this part of code
//	do{
//		status = HAL_SPI_TransmitReceive(hspi, pData, rec_data, size, HAL_MAX_DELAY);
//	}while(status != HAL_OK);

	// osSemaphoreAcquire(motorSpiSemaphoreId, 0); //TODO : confirm this timeout
	 status = HAL_SPI_TransmitReceive(hspi, pData, rec_data, size, HAL_MAX_DELAY);
	 if(status != HAL_OK){
		 SPI_ClearBusyState(hspi); //some time code get stuck here (SPI BUSY State)
		 //for debug only
		 spi_error++;
	 }
//	 osSemaphoreRelease(motorSpiSemaphoreId);

	return rec_data[0];
}

/* SPI interface API for HB connected ADC, only used to transmit data */
stat_t SPI_data_transmit(SPI_HandleTypeDef *hspi, uint8_t *pData, uint16_t size){
	return (HAL_SPI_Transmit(hspi, pData, size, HAL_MAX_DELAY));
}

stat_t Reconfig_SPI_CKPH( SPI_HandleTypeDef* hspi,uint32_t CLKPolarity, uint32_t CLKPhase  ){

	hspi->Init.CLKPolarity = CLKPolarity;
	hspi->Init.CLKPhase 	= CLKPhase;

	if(HAL_SPI_Init(hspi) != HAL_OK){
		return STAT_ERROR;
	}

	return STAT_OK;

}

void Set_SPI3_ClockPin_Pull(uint32_t Pull)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  GPIO_InitStruct.Pin = GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = Pull;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF6_SPI3;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
}
