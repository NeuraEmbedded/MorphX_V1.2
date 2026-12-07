#ifndef _HARDWARE_LAYER_H_
#define _HARDWARE_LAYER_H_
#include "main.h"
#include "global.h"

void delay_us(uint32_t us);
stat_t GPIO_Write_Pin(GPIO_TypeDef *GPIO_Port, uint16_t GPIO_Pin, GPIO_PinState PinState); /* pin write */
stat_t GPIO_Toggle_Pin(GPIO_TypeDef *GPIO_Port, uint16_t GPIO_Pin); /*Toggle pin*/
uint8_t SPI_Transmit(SPI_HandleTypeDef *hspi, uint8_t* pData,uint16_t size); //mostly used for motor driver
stat_t SPI_data_transmit(SPI_HandleTypeDef *hspi, uint8_t *pData, uint16_t size); // use only to transmit data
stat_t Reconfig_SPI_CKPH( SPI_HandleTypeDef* hspi,uint32_t CLKPolarity, uint32_t CLKPhase );
void Set_SPI3_ClockPin_Pull(uint32_t Pull);
stat_t log_print(char *data);
stat_t send_data_darkfield(char *data, uint8_t len);
uint8_t sending_data_calculate_crc8(const char *data, uint16_t len);
uint32_t get_send_command_index(); /*function used to assign global send command index*/
stat_t camera_disable();
stat_t camera_enable();
stat_t storeLastCmd(char data[], int len, int sendCmdIdx);
#endif /* _HARDWARE_LAYER_H_ */
