/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "cmsis_os2.h"
#include "usb_device.h"
#include "Driver_Config.h"

/*
#include "system_controller.h"
#include "global.h"
//#include "Driver_Config.h"
#include "Motion_Parameters_Config.h"
#include "main_task.h"
#include "TMC5160.h"
#include "LED_Driver.h"
*/


/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define TMC4361A_NRST_Pin GPIO_PIN_3
#define TMC4361A_NRST_GPIO_Port GPIOE

#define MD3_DIAG1_SWP_Pin GPIO_PIN_4
#define MD3_DIAG1_SWP_GPIO_Port GPIOE

//#define MD4_DIAG0_SWN_Pin GPIO_PIN_5
//#define MD4_DIAG0_SWN_GPIO_Port GPIOE
//#define MD4_DIAG1_SWP_Pin GPIO_PIN_6
//#define MD4_DIAG1_SWP_GPIO_Port GPIOE

#define MD4_DIAG0_SWN_Pin GPIO_PIN_12
#define MD4_DIAG0_SWN_GPIO_Port GPIOD
#define MD4_DIAG1_SWP_Pin GPIO_PIN_13
#define MD4_DIAG1_SWP_GPIO_Port GPIOD

#define UART_DE_Pin GPIO_PIN_8
#define UART_DE_GPIO_Port GPIOF

//#define MD3_DIAG0_SWN_Pin GPIO_PIN_9
//#define MD3_DIAG0_SWN_GPIO_Port GPIOF
#define MD3_DIAG0_SWN_Pin GPIO_PIN_3
#define MD3_DIAG0_SWN_GPIO_Port GPIOC


#define MD2_DIAG0_SWN_Pin GPIO_PIN_11
#define MD2_DIAG0_SWN_GPIO_Port GPIOF
#define MD2_DIAG1_SWP_Pin GPIO_PIN_10
#define MD2_DIAG1_SWP_GPIO_Port GPIOF

#define MD1_DIAG1_SWP_Pin GPIO_PIN_5
#define MD1_DIAG1_SWP_GPIO_Port GPIOC
#define MD1_DIAG0_SWN_Pin GPIO_PIN_3
#define MD1_DIAG0_SWN_GPIO_Port GPIOC

#define HBRIDGE_IN_1_Pin  GPIO_PIN_6
#define HBRIDGE_IN_1_Port GPIOC
#define HBRIDGE_IN_2_Pin  GPIO_PIN_14
#define HBRIDGE_IN_2_Port GPIOF

#define GAIN0_Pin GPIO_PIN_0
#define GAIN0_GPIO_Port GPIOC
#define GAIN1_Pin GPIO_PIN_1
#define GAIN1_GPIO_Port GPIOC

#define DA_CS_Pin GAIN1_Pin
#define DA_CS_GPIO_Port GAIN1_GPIO_Port

#define HB_LED_CLK_Pin GPIO_PIN_9
#define HB_LED_CLK_GPIO_Port GPIOF

#define HB_ADC_CS_Pin GPIO_PIN_7
#define HB_ADC_CS_GPIO_Port GPIOC

#define X_MOT_CS_Pin GPIO_PIN_1
#define X_MOT_CS_GPIO_Port GPIOA
#define Y_MOT_CS_Pin GPIO_PIN_2
#define Y_MOT_CS_GPIO_Port GPIOA
#define Z_MOT_CS_Pin GPIO_PIN_3
#define Z_MOT_CS_GPIO_Port GPIOA
#define U_MOT_CS_Pin GPIO_PIN_4
#define U_MOT_CS_GPIO_Port GPIOA
#define M_SPI_SCK_Pin GPIO_PIN_5
#define M_SPI_SCK_GPIO_Port GPIOA
#define M_SPI_MISO_Pin GPIO_PIN_6
#define M_SPI_MISO_GPIO_Port GPIOA
#define M_SPI_MOSI_Pin GPIO_PIN_7
#define M_SPI_MOSI_GPIO_Port GPIOA
#define CAMERA_OUTPUT_Pin GPIO_PIN_0
#define CAMERA_OUTPUT_GPIO_Port GPIOB
#define CAMERA_INPUT_Pin GPIO_PIN_1
#define CAMERA_INPUT_GPIO_Port GPIOB
//#define MD2_DIAG0_SWN_Pin GPIO_PIN_11
//#define MD2_DIAG0_SWN_GPIO_Port GPIOF
//#define MD1_DIAG1_SWP_Pin GPIO_PIN_14
//#define MD1_DIAG1_SWP_GPIO_Port GPIOF
//#define MD1_DIAG0_SWN_Pin GPIO_PIN_15
//#define MD1_DIAG0_SWN_GPIO_Port GPIOF

//LED section
#define LED_CLK_1_Pin GPIO_PIN_10 //9
#define LED_CLK_1_GPIO_Port GPIOE
#define LED_CLK_2_Pin GPIO_PIN_11
#define LED_CLK_2_GPIO_Port GPIOE
#define LED_CLK_3_Pin GPIO_PIN_12
#define LED_CLK_3_GPIO_Port GPIOE
#define LED_CLK_4_Pin GPIO_PIN_13
#define LED_CLK_4_GPIO_Port GPIOE
#define LED_CLK_5_Pin GPIO_PIN_14
#define LED_CLK_5_GPIO_Port GPIOE
#define LED_CLK_6_Pin GPIO_PIN_15
#define LED_CLK_6_GPIO_Port GPIOE

#define TMC4361A_HOMREF_Pin GPIO_PIN_10
#define TMC4361A_HOMREF_GPIO_Port GPIOB

#define TMC4361A_STDBY_CLK_Pin GPIO_PIN_11
#define TMC4361A_STDBY_CLK_GPIO_Port GPIOB

#define TMC4361A_CS_Pin GPIO_PIN_12
#define TMC4361A_CS_GPIO_Port GPIOB

#define MD1_DRV_ENN_Pin GPIO_PIN_8
#define MD1_DRV_ENN_GPIO_Port GPIOD
#define MD2_DRV_ENN_Pin GPIO_PIN_9
#define MD2_DRV_ENN_GPIO_Port GPIOD
#define MD3_DRV_ENN_Pin GPIO_PIN_10
#define MD3_DRV_ENN_GPIO_Port GPIOD
#define MD4_DRV_ENN_Pin GPIO_PIN_11
#define MD4_DRV_ENN_GPIO_Port GPIOD

#define MD1_REFL_Pin GPIO_PIN_6
#define MD1_REFL_GPIO_Port GPIOG
#define MD1_REFR_Pin GPIO_PIN_7
#define MD1_REFR_GPIO_Port GPIOG
#define MD2_REFL_Pin GPIO_PIN_8
#define MD2_REFL_GPIO_Port GPIOG

#define MD2_REFR_Pin GPIO_PIN_9
#define MD2_REFR_GPIO_Port GPIOG
#define MD3_REFL_Pin GPIO_PIN_10
#define MD3_REFL_GPIO_Port GPIOG
#define MD3_REFR_Pin GPIO_PIN_11
#define MD3_REFR_GPIO_Port GPIOG
#define MD4_REFL_Pin GPIO_PIN_12
#define MD4_REFL_GPIO_Port GPIOG
#define MD4_REFR_Pin GPIO_PIN_13
#define MD4_REFR_GPIO_Port GPIOG
//#define

#define LED_DAC_CS1_Pin GPIO_PIN_8
#define LED_DAC_CS1_GPIO_Port GPIOC
#define LED_DAC_CS2_Pin GPIO_PIN_9
#define LED_DAC_CS2_GPIO_Port GPIOC

#define MC_CLK_EXT_Pin GPIO_PIN_8
#define MC_CLK_EXT_GPIO_Port GPIOA

#define EXT_SPI_SCK_Pin GPIO_PIN_10
#define EXT_SPI_SCK_GPIO_Port GPIOC
#define EXT_SPI_MISO_Pin GPIO_PIN_11
#define EXT_SPI_MISO_GPIO_Port GPIOC
#define EXT_SPI_MOSI_Pin GPIO_PIN_12
#define EXT_SPI_MOSI_GPIO_Port GPIOC

#define MD1_SD_MODE_Pin GPIO_PIN_0
#define MD1_SD_MODE_GPIO_Port GPIOD
#define MD2_SD_MODE_Pin GPIO_PIN_1
#define MD2_SD_MODE_GPIO_Port GPIOD
#define MD3_SD_MODE_Pin GPIO_PIN_2
#define MD3_SD_MODE_GPIO_Port GPIOD
#define MD4_SD_MODE_Pin GPIO_PIN_3
#define MD4_SD_MODE_GPIO_Port GPIOD

#define MD1_SPI_MODE_Pin GPIO_PIN_4
#define MD1_SPI_MODE_GPIO_Port GPIOD
#define MD2_SPI_MODE_Pin GPIO_PIN_5
#define MD2_SPI_MODE_GPIO_Port GPIOD
#define MD3_SPI_MODE_Pin GPIO_PIN_6
#define MD3_SPI_MODE_GPIO_Port GPIOD
#define MD4_SPI_MODE_Pin GPIO_PIN_7
#define MD4_SPI_MODE_GPIO_Port GPIOD

#define TMC4361A_INTR_Pin GPIO_PIN_4
#define TMC4361A_INTR_GPIO_Port GPIOB
#define TMC4361A_TARGETREACH_Pin GPIO_PIN_7
#define TMC4361A_TARGETREACH_GPIO_Port GPIOB

#define TMC4361A_START_Pin GPIO_PIN_0
#define TMC4361A_START_GPIO_Port GPIOA
#define TMC4361A_NFREEZE_Pin GPIO_PIN_15
#define TMC4361A_NFREEZE_GPIO_Port GPIOA

#define LED1_Pin GPIO_PIN_0
#define LED1_GPIO_Port GPIOE
#define LED2_Pin GPIO_PIN_1
#define LED2_GPIO_Port GPIOE
/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
