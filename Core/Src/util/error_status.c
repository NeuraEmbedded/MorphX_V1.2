/*
 * error_status.c
 *
 *  Created on: 13-Jul-2023
 *      Author: Ajith Pinninti
 */

#ifndef SRC_UTIL_ERROR_STATUS_C_
#define SRC_UTIL_ERROR_STATUS_C_

#include "error_status.h"
#include "stm32h7xx.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
extern USBD_HandleTypeDef hUsbDeviceHS;

void Error_loop(uint32_t Error_num){
	 USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef*)hUsbDeviceHS.pClassData;

	__disable_irq();
	  while (1)
	  {
		  uint8_t status;
		  status = hcdc->TxState;
		  UNUSED(status);
	  }

}

#endif /* SRC_UTIL_ERROR_STATUS_C_ */
