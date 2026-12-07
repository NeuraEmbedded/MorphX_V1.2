#include "hardware_layer.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stm32h7xx_hal.h"             // Main HAL header
#include "stm32h7xx_hal_cortex.h"      // Optional but makes macro visible
stat_t GPIO_Write_Pin(GPIO_TypeDef *GPIO_Port, uint16_t GPIO_Pin, GPIO_PinState PinState){
	HAL_GPIO_WritePin(GPIO_Port, GPIO_Pin, PinState);
	return STAT_OK;
}

stat_t GPIO_Toggle_Pin(GPIO_TypeDef *GPIO_Port, uint16_t GPIO_Pin){
	HAL_GPIO_TogglePin(GPIO_Port, GPIO_Pin);
	return STAT_OK;
}


stat_t camera_enable(){
	HAL_NVIC_EnableIRQ(CAM_IRQn);
	return STAT_OK;
}

stat_t camera_disable(){
	taskENTER_CRITICAL();
	HAL_NVIC_DisableIRQ(CAM_IRQn);
	__HAL_GPIO_EXTI_CLEAR_IT(CAMERA_INPUT_Pin);
	NVIC_ClearPendingIRQ(CAM_IRQn);
	taskEXIT_CRITICAL();
	return STAT_OK;
}
