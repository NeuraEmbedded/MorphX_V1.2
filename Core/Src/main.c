/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "usb_device.h"
#include "main_task.h"
#include <Hb_Driver.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/*
 *  USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

FDCAN_HandleTypeDef hfdcan2;

SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi2;
SPI_HandleTypeDef hspi3;

UART_HandleTypeDef huart7;
UART_HandleTypeDef huart9;

/* Definitions for defaultTask */
/* Definitions for defaultTask */
osThreadId_t defaultTaskThread;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) DEFAULT_PRIORITY,
};

/* USER CODE BEGIN PV */
TIM_HandleTypeDef htim14;
/* Definitions for instant_position */
osThreadId_t t_instantCommandThread;
const osThreadAttr_t instant_command_attributes = {
  .name = "instant_command",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) INSTANT_PRIORITY,
};
/* Definitions for command_rx_handler_task */
osThreadId_t t_commandRecThread;
const osThreadAttr_t command_rx_handler_task_attributes = {
  .name = "Command_Receiver_handler_Task",
  .stack_size = 384 * 4,
  .priority = (osPriority_t) CMD_REC_PRIORITY,
};
/* Definitions for command_processing_task */
osThreadId_t t_commandProcessingThread;
const osThreadAttr_t command_processing_task_attributes = {
  .name = "command_processing_task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) CMD_PRO_PRIORITY,
};
/* Definitions for motion_planner */
osThreadId_t t_motionPlannerThread;
const osThreadAttr_t motion_planner_attributes = {
  .name = "motion_planner",
  .stack_size = 512 * 4, //384
  .priority = (osPriority_t) MOTION_PLAN_PRIORITY,
};
/* Definitions for homing_task */
osThreadId_t t_homingThread;
const osThreadAttr_t homing_task_attributes = {
  .name = "homing_task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) HOMING_PRIORITY,
};
/* Definitions for led_control */
osThreadId_t t_ledContrlThread;
const osThreadAttr_t led_control_attributes = {
  .name = "led_control",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) LED_PRIORITY,
};
/* Definitions for hb_control */
osThreadId_t t_hbControlThread;
const osThreadAttr_t hb_control_attributes = {
  .name = "hb_control",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) HB_PRIORITY,
};
/* Definitions for axis_position */
osThreadId_t t_axisPositionThread;
const osThreadAttr_t axis_position_attributes = {
  .name = "axis_position",
  .stack_size = 384 * 4,
  .priority = (osPriority_t) AXIS_POS_PRIORITY,
};
/* Definitions for tx_data */
osThreadId_t t_sendDataThread;
const osThreadAttr_t tx_data_attributes = {
  .name = "tx_data",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) SEND_DATA_PRIORITY,
};
/* Definitions for peripheral_check */
osThreadId_t t_peripheralCheckThread;
const osThreadAttr_t peripheral_check_attributes = {
  .name = "peripheral_check",
  .stack_size = 384 * 4,
  .priority = (osPriority_t) PERIPH_PRIORITY,
};
/* Definitions for transmissionSemaphore */
osSemaphoreId_t transmissionSemaphoreId;
const osSemaphoreAttr_t transmissionSemaphore_attributes = {
  .name = "transmissionSemaphore"
};

/* TMC5160 SPI transaction semaphore */
osSemaphoreId_t motorSpiSemaphoreId;
const osSemaphoreAttr_t motorSpiSemaphore_attributes = {
		.name = "motorSpiSemaphore"
};

stat_t status_code; // allocate a variable for the ritorno macro
/* Define memory pool ID */
// Memory pool ID variable
osMemoryPoolId_t cmdRec_memoryPool;

// Memory pool attributes
const osMemoryPoolAttr_t cmdRec_memoryPoolAttr = {
    .name = "commandRec_memPool",
    .attr_bits = 0,
    .cb_mem = NULL,
    .cb_size = 0,
    .mp_mem = NULL,
    .mp_size = 0
};

// Memory pool ID variable
osMemoryPoolId_t cmdProcess_memoryPool;

// Memory pool attributes
const osMemoryPoolAttr_t cmdProcess_memoryPoolAttr = {
    .name = "commandPro_memPool",
    .attr_bits = 0,
    .cb_mem = NULL,
    .cb_size = 0,
    .mp_mem = NULL,
    .mp_size = 0
};


/* RTOS Message queue attributes */
// Static allocation for deterministic memory usage and performance
static uint8_t instant_cmd_cb_memory[QUEUE_CB_SIZE] __attribute__((aligned(8)));
static uint8_t instant_cmd_queue_memory[INSTANT_CMD_QUEUE_COUNT * INSTANT_CMD_SIZE] __attribute__((aligned(8)));

// Queue attributes
const osMessageQueueAttr_t instantCmdMsgQueue_Attr = {
    .name = "InstantCmdQueue",
    .attr_bits = 0U,                     // Default behavior
    .cb_mem = instant_cmd_cb_memory,     // Static control block memory
    .cb_size = sizeof(instant_cmd_cb_memory),
    .mq_mem = instant_cmd_queue_memory,  // Static queue memory
    .mq_size = sizeof(instant_cmd_queue_memory)
};

// Queue handle declaration
osMessageQueueId_t q_instantCommandQueueId;

/* Data receive command queue */
static uint8_t recQueue_cb_mem[QUEUE_CB_SIZE] __attribute__((aligned(8)));
static uint8_t recQueue_memory[QUEUE_MSG_COUNT * QUEUE_MSG_SIZE] __attribute__((aligned(8)));

osMessageQueueAttr_t receiverCommandMsgQueue_Attr = {
    .name = "receiverCommandMsgQueue",
    .attr_bits = 0U,
    .cb_mem = recQueue_cb_mem,
    .cb_size = sizeof(recQueue_cb_mem),
    .mq_mem = recQueue_memory,
    .mq_size = sizeof(recQueue_memory)
};

// Receiver msg queue creation
osMessageQueueId_t q_ReceivingCommandQueueId;

/* Command process message queue - stores pointers */
static uint8_t commandProcess_cb_mem[QUEUE_CB_SIZE] __attribute__((aligned(8)));
static uint8_t commandProcess_memory[QUEUE_MSG_COUNT * QUEUE_MSG_SIZE] __attribute__((aligned(8)));

osMessageQueueAttr_t commandProcessMsgQueue_Attr = {
    .name = "commandProcessMsgQueue",
    .attr_bits = 0,
    .cb_mem = commandProcess_cb_mem,
    .cb_size = sizeof(commandProcess_cb_mem),
    .mq_mem = commandProcess_memory,
    .mq_size = sizeof(commandProcess_memory)
};
osMessageQueueId_t q_commandProcessQueueId;

/* Motor movement message Queue */
static uint8_t motionControl_cb_mem[QUEUE_CB_SIZE] __attribute__((aligned(8)));
static uint8_t motionControl_memory[QUEUE_MSG_COUNT * MOTION_QUEUE_MSG_SIZE] __attribute__((aligned(8)));

osMessageQueueAttr_t motionControlMsgQueue_Attr = {
    .name = "motionControlMsgQueue",
    .attr_bits = 0U,
    .cb_mem = motionControl_cb_mem,
    .cb_size = sizeof(motionControl_cb_mem),
    .mq_mem = motionControl_memory,
    .mq_size = sizeof(motionControl_memory)
};
osMessageQueueId_t q_motionControlQueueId;

/* Home position Message Queue */
static uint8_t homeMsgQueue_cb_mem[QUEUE_CB_SIZE] __attribute__((aligned(8)));
static uint8_t homeMsgQueue_memory[QUEUE_MSG_COUNT * HOME_QUEUE_MSG_SIZE] __attribute__((aligned(8)));

osMessageQueueAttr_t homeMsgQueue_Attr = {
    .name = "homeMsgQueue",
    .attr_bits = 0U,
    .cb_mem = homeMsgQueue_cb_mem,
    .cb_size = sizeof(homeMsgQueue_cb_mem),
    .mq_mem = homeMsgQueue_memory,
    .mq_size = sizeof(homeMsgQueue_memory)
};
osMessageQueueId_t q_homePositionQueueId;

/* LED control Message Queue */
static uint8_t ledControlMsgQueue_cb_mem[QUEUE_CB_SIZE] __attribute__((aligned(8)));
static uint8_t ledControlMsgQueue_memory[QUEUE_MSG_COUNT * LED_QUEUE_MSG_SIZE] __attribute__((aligned(8)));

osMessageQueueAttr_t ledControlMsgQueue_Attr = {
    .name = "ledControlMsgQueue",
    .attr_bits = 0U,
    .cb_mem = ledControlMsgQueue_cb_mem,
    .cb_size = sizeof(ledControlMsgQueue_cb_mem),
    .mq_mem = ledControlMsgQueue_memory,
    .mq_size = sizeof(ledControlMsgQueue_memory)
};
osMessageQueueId_t q_ledControlQueueId;

/* HB control message control Queue */
static uint8_t hbControlMsgQueue_cb_mem[QUEUE_CB_SIZE] __attribute__((aligned(8)));
static uint8_t hbControlMsgQueue_memory[QUEUE_MSG_COUNT * HB_QUEUE_MSG_SIZE] __attribute__((aligned(8)));

osMessageQueueAttr_t hbControlMsgQueue_Attr = {
    .name = "HBControlMsgQueue",
    .attr_bits = 0U,
    .cb_mem = hbControlMsgQueue_cb_mem,
    .cb_size = sizeof(hbControlMsgQueue_cb_mem),
    .mq_mem = hbControlMsgQueue_memory,
    .mq_size = sizeof(hbControlMsgQueue_memory)
};
osMessageQueueId_t q_hbControlQueueId;

/* Axis position send message Queue */
static uint8_t axisPositionMsgQueue_cb_mem[QUEUE_CB_SIZE] __attribute__((aligned(8)));
static uint8_t axisPositionMsgQueue_memory[QUEUE_MSG_COUNT * AXIS_POS_QUEUE_MSG_SIZE] __attribute__((aligned(8)));

osMessageQueueAttr_t axisPositionMsgQueue_Attr = {
    .name = "axisPositionMsgQueue",
    .attr_bits = 0U,
    .cb_mem = axisPositionMsgQueue_cb_mem,
    .cb_size = sizeof(axisPositionMsgQueue_cb_mem),
    .mq_mem = axisPositionMsgQueue_memory,
    .mq_size = sizeof(axisPositionMsgQueue_memory)
};
osMessageQueueId_t q_axisPositionQueueId;

/* Send data message queue */
static uint8_t sendDataMsgQueue_cb_mem[QUEUE_CB_SIZE] __attribute__((aligned(8)));
static uint8_t sendDataMsgQueue_memory[QUEUE_MSG_COUNT * SEND_DATA_QUEUE_MSG_SIZE] __attribute__((aligned(8)));

osMessageQueueAttr_t sendDataMsgQueue_Attr = {
    .name = "sendDataMsgQueue",
    .attr_bits = 0U,
    .cb_mem = sendDataMsgQueue_cb_mem,
    .cb_size = sizeof(sendDataMsgQueue_cb_mem),
    .mq_mem = sendDataMsgQueue_memory,
    .mq_size = sizeof(sendDataMsgQueue_memory)
};
osMessageQueueId_t q_sendDataQueueId;

/* Peripheral Check Msg Queue */
static uint8_t peripheralCheckMsgQueue_cb_mem[QUEUE_CB_SIZE] __attribute__((aligned(8)));
static uint8_t peripheralCheckMsgQueue_memory[QUEUE_MSG_COUNT * PERIPHERAL_QUEUE_MSG_SIZE] __attribute__((aligned(8)));

osMessageQueueAttr_t peripheralCheckMsgQueue_Attr = {
    .name = "peripheralCheckMsgQueue",
    .attr_bits = 0U,
    .cb_mem = peripheralCheckMsgQueue_cb_mem,
    .cb_size = sizeof(peripheralCheckMsgQueue_cb_mem),
    .mq_mem = peripheralCheckMsgQueue_memory,
    .mq_size = sizeof(peripheralCheckMsgQueue_memory)
};
osMessageQueueId_t q_peripheralCheckQueueId;



/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_FDCAN2_Init(void);
static void MX_SPI1_Init(void);
static void MX_SPI2_Init(void);
static void MX_SPI3_Init(void);
static void MX_UART7_Init(void);
static void MX_UART9_Init(void);
static void MX_TIM23_Init(void);
static void MX_TIM4_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
TIM_HandleTypeDef htim23;
TIM_HandleTypeDef htim4;

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */
  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */


	HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_FDCAN2_Init();
  MX_SPI1_Init();
  MX_SPI2_Init();
  MX_SPI3_Init();
  MX_UART7_Init();
#if(NEW_DARK_FIELD_BOARD == 1)
  MX_TIM4_Init();
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);
#else
  MX_UART9_Init();
#endif
  MX_TIM23_Init();

  /* USER CODE BEGIN 2 */

//  HAL_TIM_PWM_Start(&htim23, TIM_CHANNEL_4);

  HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(HB_ADC_CS_GPIO_Port, HB_ADC_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(LED_DAC_CS1_GPIO_Port, LED_DAC_CS1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(LED_DAC_CS2_GPIO_Port, LED_DAC_CS2_Pin, GPIO_PIN_SET);
//  HAL_GPIO_WritePin(DA_CS_GPIO_Port, DA_CS_Pin, GPIO_PIN_SET);

  /*
   * Disabling all the drivers
   */

  HAL_GPIO_WritePin(MD1_DRV_ENN_GPIO_Port, MD1_DRV_ENN_Pin, GPIO_PIN_SET);  // DRV_ENN
  HAL_GPIO_WritePin(MD2_DRV_ENN_GPIO_Port, MD2_DRV_ENN_Pin, GPIO_PIN_SET);  // DRV_ENN
  HAL_GPIO_WritePin(MD3_DRV_ENN_GPIO_Port, MD3_DRV_ENN_Pin, GPIO_PIN_SET); // DRV_ENN
  HAL_GPIO_WritePin(MD4_DRV_ENN_GPIO_Port, MD4_DRV_ENN_Pin, GPIO_PIN_SET); // DRV_ENN

  /* activating motor driver 1 */

  HAL_GPIO_WritePin(MD1_SD_MODE_GPIO_Port, MD1_SD_MODE_Pin, GPIO_PIN_RESET); // SD_MODE
  HAL_GPIO_WritePin(MD1_SPI_MODE_GPIO_Port, MD1_SPI_MODE_Pin, GPIO_PIN_SET); // SPI_MODE
  HAL_GPIO_WritePin(MD1_DRV_ENN_GPIO_Port, MD1_DRV_ENN_Pin, GPIO_PIN_RESET); // DRV_ENN

  /* Activating Motor driver 2 */

  HAL_GPIO_WritePin(MD2_SD_MODE_GPIO_Port, MD2_SD_MODE_Pin, GPIO_PIN_RESET); // SD_MODE
  HAL_GPIO_WritePin(MD2_SPI_MODE_GPIO_Port, MD2_SPI_MODE_Pin, GPIO_PIN_SET); // SPI_MODE
  HAL_GPIO_WritePin(MD2_DRV_ENN_GPIO_Port, MD2_DRV_ENN_Pin, GPIO_PIN_RESET); // DRV_ENN

  /* activating Motor Driver 3 */

  HAL_GPIO_WritePin(MD3_SD_MODE_GPIO_Port, MD3_SD_MODE_Pin, GPIO_PIN_RESET);  // SD_MODE
  HAL_GPIO_WritePin(MD3_SPI_MODE_GPIO_Port, MD3_SPI_MODE_Pin, GPIO_PIN_SET);  // SPI_MODE
  HAL_GPIO_WritePin(MD3_DRV_ENN_GPIO_Port, MD3_DRV_ENN_Pin, GPIO_PIN_RESET); // DRV_ENN

  /* activating Motor Driver 4 */

  HAL_GPIO_WritePin(MD4_SD_MODE_GPIO_Port, MD4_SD_MODE_Pin, GPIO_PIN_RESET);    // SD_MODE ( controlled by TMC4361A)
  HAL_GPIO_WritePin(MD4_SPI_MODE_GPIO_Port, MD4_SPI_MODE_Pin, GPIO_PIN_SET);  // SPI_MODE
  HAL_GPIO_WritePin(MD4_DRV_ENN_GPIO_Port, MD4_DRV_ENN_Pin, GPIO_PIN_RESET);  // DRV_ENN



  /* initialize the machine */


  /* USER CODE END 2 */
  /* Initialize canonical machine */
  canonical_machine_init();


//  spectro_init(&ADC_1);


  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* creation of transmissionSemaphore */
  transmissionSemaphoreId = osSemaphoreNew(1, 1, &transmissionSemaphore_attributes);
  configASSERT(transmissionSemaphoreId != NULL);

  /*creating SPi semaphore for Stepper motor*/
  motorSpiSemaphoreId = osSemaphoreNew(1, 1, &motorSpiSemaphore_attributes);
  configASSERT(motorSpiSemaphoreId != NULL);
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* Create message queues with proper error handling */
  /* Create message queues with proper error handling */

  q_instantCommandQueueId = osMessageQueueNew(INSTANT_CMD_QUEUE_COUNT, INSTANT_CMD_SIZE, &instantCmdMsgQueue_Attr);
  if (q_instantCommandQueueId == NULL) {
      // Set debug indicator
      HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
      Error_Handler();
  }

  q_ReceivingCommandQueueId = osMessageQueueNew(QUEUE_MSG_COUNT, QUEUE_MSG_SIZE, &receiverCommandMsgQueue_Attr);
  if (q_ReceivingCommandQueueId == NULL) {
      HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
      Error_Handler();
  }

  q_commandProcessQueueId = osMessageQueueNew(QUEUE_MSG_COUNT, QUEUE_MSG_SIZE, &commandProcessMsgQueue_Attr);
  if (q_commandProcessQueueId == NULL) {
      HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
      Error_Handler();
  }

  q_motionControlQueueId = osMessageQueueNew(QUEUE_MSG_COUNT, MOTION_QUEUE_MSG_SIZE, &motionControlMsgQueue_Attr);
  if (q_motionControlQueueId == NULL) {
      HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
      Error_Handler();
  }

  q_homePositionQueueId = osMessageQueueNew(QUEUE_MSG_COUNT, HOME_QUEUE_MSG_SIZE, &homeMsgQueue_Attr);
  if (q_homePositionQueueId == NULL) {
      HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
      Error_Handler();
  }

  q_ledControlQueueId = osMessageQueueNew(QUEUE_MSG_COUNT, LED_QUEUE_MSG_SIZE, &ledControlMsgQueue_Attr);
  if (q_ledControlQueueId == NULL) {
      HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
      Error_Handler();
  }

  q_hbControlQueueId = osMessageQueueNew(QUEUE_MSG_COUNT, HB_QUEUE_MSG_SIZE, &hbControlMsgQueue_Attr);
  if (q_hbControlQueueId == NULL) {
      HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
      Error_Handler();
  }

  q_axisPositionQueueId = osMessageQueueNew(QUEUE_MSG_COUNT, AXIS_POS_QUEUE_MSG_SIZE, &axisPositionMsgQueue_Attr);
  if (q_axisPositionQueueId == NULL) {
      HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
      Error_Handler();
  }

  q_sendDataQueueId = osMessageQueueNew(QUEUE_MSG_COUNT, SEND_DATA_QUEUE_MSG_SIZE, &sendDataMsgQueue_Attr);
  if (q_sendDataQueueId == NULL) {
      HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
      Error_Handler();
  }

  q_peripheralCheckQueueId = osMessageQueueNew(QUEUE_MSG_COUNT, PERIPHERAL_QUEUE_MSG_SIZE, &peripheralCheckMsgQueue_Attr);
  if (q_peripheralCheckQueueId == NULL) {
      HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
      Error_Handler();
  }

  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */

  defaultTaskThread = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);
  if(defaultTaskThread == NULL)
	  Error_Handler();
  osDelay(50);
  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* Create the thread(s) */
  /* creation of homing_task */
  t_homingThread = osThreadNew(home_position_Task, NULL, &homing_task_attributes);
  if(t_homingThread == NULL)
	  Error_Handler();
  osDelay(50);
  /* creation of led_control */
  t_ledContrlThread = osThreadNew(led_control_Task, NULL, &led_control_attributes);
  if(t_ledContrlThread == NULL)
	  Error_Handler();
  osDelay(50);
  /* creation of hb_control */
  t_hbControlThread = osThreadNew(hb_control_Task, NULL, &hb_control_attributes);
  if(t_hbControlThread == NULL)
	  Error_Handler();
  osDelay(50);
  /* creation of axis_position */
  t_axisPositionThread = osThreadNew(axis_position_Task, NULL, &axis_position_attributes);
  if(t_axisPositionThread == NULL)
	  Error_Handler();
  osDelay(50);
  /* creation of tx_data */
  t_sendDataThread = osThreadNew(tx_data_Task, NULL, &tx_data_attributes);
  if(t_sendDataThread == NULL)
	  Error_Handler();
  osDelay(50);

    /* creation of command_rx_handler_task */
    t_commandRecThread = osThreadNew(command_receiver_handler_Task, NULL, &command_rx_handler_task_attributes);
    if(t_commandRecThread == NULL)
  	  Error_Handler();

    osDelay(50);

    /* creation of command_processing_task */
    t_commandProcessingThread = osThreadNew(Command_Processing_Task, NULL, &command_processing_task_attributes);
    if(t_commandProcessingThread == NULL)
  	  Error_Handler();

    osDelay(50);

    /* creation of motion_planner */
    t_motionPlannerThread = osThreadNew(motion_control_Task, NULL, &motion_planner_attributes);
    if(t_motionPlannerThread == NULL)
  	  Error_Handler();

    osDelay(50);

    /* creation of instant_position */
    t_instantCommandThread = osThreadNew(Instant_Position_Task, NULL, &instant_command_attributes);
    if(t_instantCommandThread == NULL)
  	  Error_Handler();

    osDelay(50);

    /* creation of peripheral_check */
    t_peripheralCheckThread = osThreadNew(peripheral_check_Task, NULL, &peripheral_check_attributes);
    if(t_peripheralCheckThread == NULL)
  	  Error_Handler();

    osDelay(50);

  // During initialization
  cmdRec_memoryPool = osMemoryPoolNew(MAX_COMMANDS, MAX_CHAR_PER_COMMAND, &cmdRec_memoryPoolAttr);
  if (cmdRec_memoryPool == NULL) {
      // Handle error
      Error_Handler();
  }
  cmdProcess_memoryPool = osMemoryPoolNew(MAX_COMMANDS, MAX_CHAR_PER_COMMAND, &cmdProcess_memoryPoolAttr);
  if (cmdProcess_memoryPool == NULL) {
      // Handle error
      Error_Handler();
  }


  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */


  /* Start scheduler */
  if (osKernelStart() != osOK) {
      Error_Handler();
  }

  /* We should never get here as control is now taken by the scheduler */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_SMPS_2V5_SUPPLIES_LDO);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSI
                              |RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_RCC_MCOConfig(RCC_MCO1, RCC_MCO1SOURCE_HSI, RCC_MCODIV_1);
}

/**
  * @brief FDCAN2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN2_Init(void)
{

  /* USER CODE BEGIN FDCAN2_Init 0 */

  /* USER CODE END FDCAN2_Init 0 */

  /* USER CODE BEGIN FDCAN2_Init 1 */

  /* USER CODE END FDCAN2_Init 1 */
  hfdcan2.Instance = FDCAN2;
  hfdcan2.Init.FrameFormat = FDCAN_FRAME_FD_NO_BRS;
  hfdcan2.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan2.Init.AutoRetransmission = DISABLE;
  hfdcan2.Init.TransmitPause = DISABLE;
  hfdcan2.Init.ProtocolException = DISABLE;
  hfdcan2.Init.NominalPrescaler = 1;
  hfdcan2.Init.NominalSyncJumpWidth = 1;
  hfdcan2.Init.NominalTimeSeg1 = 2;
  hfdcan2.Init.NominalTimeSeg2 = 2;
  hfdcan2.Init.DataPrescaler = 1;
  hfdcan2.Init.DataSyncJumpWidth = 1;
  hfdcan2.Init.DataTimeSeg1 = 1;
  hfdcan2.Init.DataTimeSeg2 = 1;
  hfdcan2.Init.MessageRAMOffset = 0;
  hfdcan2.Init.StdFiltersNbr = 0;
  hfdcan2.Init.ExtFiltersNbr = 0;
  hfdcan2.Init.RxFifo0ElmtsNbr = 0;
  hfdcan2.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan2.Init.RxFifo1ElmtsNbr = 0;
  hfdcan2.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan2.Init.RxBuffersNbr = 0;
  hfdcan2.Init.RxBufferSize = FDCAN_DATA_BYTES_8;
  hfdcan2.Init.TxEventsNbr = 0;
  hfdcan2.Init.TxBuffersNbr = 0;
  hfdcan2.Init.TxFifoQueueElmtsNbr = 0;
  hfdcan2.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  hfdcan2.Init.TxElmtSize = FDCAN_DATA_BYTES_8;
  if (HAL_FDCAN_Init(&hfdcan2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN2_Init 2 */

  /* USER CODE END FDCAN2_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 0x0;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  hspi1.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi1.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi1.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi1.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi1.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi1.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 0x0;
  hspi2.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  hspi2.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi2.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi2.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi2.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi2.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi2.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi2.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi2.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi2.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief SPI3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI3_Init(void)
{

  /* USER CODE BEGIN SPI3_Init 0 */

  /* USER CODE END SPI3_Init 0 */

  /* USER CODE BEGIN SPI3_Init 1 */

  /* USER CODE END SPI3_Init 1 */
  /* SPI3 parameter configuration*/
  hspi3.Instance = SPI3;
  hspi3.Init.Mode = SPI_MODE_MASTER;
  hspi3.Init.Direction = SPI_DIRECTION_2LINES;
  hspi3.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi3.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi3.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi3.Init.NSS = SPI_NSS_SOFT;
  hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi3.Init.CRCPolynomial = 0x0;
  hspi3.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  hspi3.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi3.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi3.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi3.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi3.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi3.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi3.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi3.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi3.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI3_Init 2 */

  /* USER CODE END SPI3_Init 2 */

}

/**
  * @brief UART7 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART7_Init(void)
{

  /* USER CODE BEGIN UART7_Init 0 */

  /* USER CODE END UART7_Init 0 */

  /* USER CODE BEGIN UART7_Init 1 */

  /* USER CODE END UART7_Init 1 */
  huart7.Instance = UART7;
  huart7.Init.BaudRate = 115200;
  huart7.Init.WordLength = UART_WORDLENGTH_8B;
  huart7.Init.StopBits = UART_STOPBITS_1;
  huart7.Init.Parity = UART_PARITY_NONE;
  huart7.Init.Mode = UART_MODE_TX_RX;
  huart7.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart7.Init.OverSampling = UART_OVERSAMPLING_16;
  huart7.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart7.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart7.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart7) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart7, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart7, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart7) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART7_Init 2 */

  /* USER CODE END UART7_Init 2 */

}

/**
  * @brief UART9 Initialization Function
  * @param None
  * @retval None
  */

#if(NEW_DARK_FIELD_BOARD == 1)

static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 34;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 99;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

}
#else
static void MX_UART9_Init(void)
{

  /* USER CODE BEGIN UART9_Init 0 */

  /* USER CODE END UART9_Init 0 */

  /* USER CODE BEGIN UART9_Init 1 */

  /* USER CODE END UART9_Init 1 */
  huart9.Instance = UART9;
  huart9.Init.BaudRate = 115200;
  huart9.Init.WordLength = UART_WORDLENGTH_8B;
  huart9.Init.StopBits = UART_STOPBITS_1;
  huart9.Init.Parity = UART_PARITY_NONE;
  huart9.Init.Mode = UART_MODE_TX_RX;
  huart9.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart9.Init.OverSampling = UART_OVERSAMPLING_16;
  huart9.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart9.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart9.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart9) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart9, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart9, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart9) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART9_Init 2 */

  /* USER CODE END UART9_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
#endif
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(TMC4361A_NRST_GPIO_Port, TMC4361A_NRST_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(UART_DE_GPIO_Port, UART_DE_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GAIN0_Pin|GAIN1_Pin|DA_CS_Pin
                          |LED_DAC_CS1_Pin|LED_DAC_CS2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, X_MOT_CS_Pin|Y_MOT_CS_Pin|Z_MOT_CS_Pin|U_MOT_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, LED_CLK_1_Pin|LED_CLK_2_Pin|LED_CLK_3_Pin|LED_CLK_4_Pin|LED_CLK_5_Pin|LED_CLK_6_Pin
                          |LED1_Pin|LED2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, TMC4361A_HOMREF_Pin|TMC4361A_CS_Pin|TMC4361A_START_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, MD1_DRV_ENN_Pin|MD2_DRV_ENN_Pin|MD3_DRV_ENN_Pin|MD4_DRV_ENN_Pin
                          |MD1_SD_MODE_Pin|MD2_SD_MODE_Pin
                          |MD3_SD_MODE_Pin|MD4_SD_MODE_Pin|MD1_SPI_MODE_Pin|MD2_SPI_MODE_Pin
                          |MD3_SPI_MODE_Pin|MD4_SPI_MODE_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(HB_ADC_CS_GPIO_Port, HB_ADC_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(TMC4361A_NFREEZE_GPIO_Port, TMC4361A_NFREEZE_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : TMC4361A_NRST_Pin LED_CLK_1_Pin LED_CLK_2_Pin LED_CLK_3_Pin
                           LED_CLK_4_Pin LED1_Pin LED2_Pin */
  GPIO_InitStruct.Pin = TMC4361A_NRST_Pin|LED_CLK_1_Pin|LED_CLK_2_Pin|LED_CLK_3_Pin|LED_CLK_5_Pin|LED_CLK_6_Pin
                          |LED_CLK_4_Pin|LED1_Pin|LED2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : MD3_DIAG1_SWP_Pin MD4_DIAG0_SWN_Pin MD4_DIAG1_SWP_Pin */
  GPIO_InitStruct.Pin = MD4_DIAG0_SWN_Pin|MD4_DIAG1_SWP_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = MD3_DIAG1_SWP_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : UART_DE_Pin */
  GPIO_InitStruct.Pin = UART_DE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(UART_DE_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : MD3_DIAG0_SWN_Pin MD2_DIAG1_SWP_Pin MD2_DIAG0_SWN_Pin MD1_DIAG1_SWP_Pin
                           MD1_DIAG0_SWN_Pin */
  GPIO_InitStruct.Pin = MD2_DIAG1_SWP_Pin|MD2_DIAG0_SWN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  //MD1
  GPIO_InitStruct.Pin = MD1_DIAG1_SWP_Pin|MD1_DIAG0_SWN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
  //MD3 DIAG0
  GPIO_InitStruct.Pin = MD3_DIAG0_SWN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : GAIN0_Pin DA_CS_Pin HB_LED_CLK_Pin HB_ADC_CS_Pin
                           LED_DAC_CS1_Pin */
  GPIO_InitStruct.Pin = GAIN0_Pin|DA_CS_Pin|HB_ADC_CS_Pin
                          |LED_DAC_CS1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  //HB LED CLK
//  	  GPIO_InitStruct.Pin = HB_LED_CLK_Pin;
//    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
//    GPIO_InitStruct.Pull = GPIO_NOPULL;
//    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
//    HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pins : GAIN1_Pin LED_DAC_CS2_Pin */
  GPIO_InitStruct.Pin = GAIN1_Pin|LED_DAC_CS2_Pin|HBRIDGE_IN_1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = HBRIDGE_IN_2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(HBRIDGE_IN_2_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : X_MOT_CS_Pin Y_MOT_CS_Pin Z_MOT_CS_Pin U_MOT_CS_Pin */
  GPIO_InitStruct.Pin = X_MOT_CS_Pin|Y_MOT_CS_Pin|Z_MOT_CS_Pin|U_MOT_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : CAMERA_OUTPUT_Pin */
  GPIO_InitStruct.Pin = CAMERA_OUTPUT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(CAMERA_OUTPUT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : CAMERA_INPUT_Pin */
  GPIO_InitStruct.Pin = CAMERA_INPUT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(CAMERA_INPUT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : TMC4361A_HOMREF_Pin TMC4361A_CS_Pin TMC4361A_START_Pin TMC4361A_NFREEZE_Pin */
  GPIO_InitStruct.Pin = TMC4361A_HOMREF_Pin|TMC4361A_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  //TMC4361A START and NFREEZ pin
  GPIO_InitStruct.Pin = TMC4361A_START_Pin|TMC4361A_NFREEZE_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : TMC4361A_STDBY_CLK_Pin TMC4361A_INTR_Pin TMC4361A_TARGETREACH_Pin */
  GPIO_InitStruct.Pin = TMC4361A_STDBY_CLK_Pin|TMC4361A_INTR_Pin|TMC4361A_TARGETREACH_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : MD1_DRV_ENN_Pin MD2_DRV_ENN_Pin MD3_DRV_ENN_Pin MD4_DRV_ENN_Pin
                           LED_CLK_5_Pin LED_CLK_6_Pin MD1_SD_MODE_Pin MD2_SD_MODE_Pin
                           MD3_SD_MODE_Pin MD4_SD_MODE_Pin MD1_SPI_MODE_Pin MD2_SPI_MODE_Pin
                           MD3_SPI_MODE_Pin MD4_SPI_MODE_Pin */
  GPIO_InitStruct.Pin = MD1_DRV_ENN_Pin|MD2_DRV_ENN_Pin|MD3_DRV_ENN_Pin|MD4_DRV_ENN_Pin
                          |MD1_SD_MODE_Pin|MD2_SD_MODE_Pin
                          |MD3_SD_MODE_Pin|MD4_SD_MODE_Pin|MD1_SPI_MODE_Pin|MD2_SPI_MODE_Pin
                          |MD3_SPI_MODE_Pin|MD4_SPI_MODE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : MD1_REFL_Pin MD1_REFR_Pin MD2_REFL_Pin MD2_REFR_Pin
                           MD3_REFL_Pin MD3_REFR_Pin MD4_REFL_Pin MD4_REFR_Pin */
  GPIO_InitStruct.Pin = MD1_REFL_Pin|MD1_REFR_Pin|MD2_REFL_Pin|MD2_REFR_Pin
                          |MD3_REFL_Pin|MD3_REFR_Pin|MD4_REFL_Pin|MD4_REFR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

//  GPIO_InitStruct.Pin = DA_CS_Pin;
//  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
//  GPIO_InitStruct.Pull = GPIO_NOPULL;
//  HAL_GPIO_Init(DA_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : MC_CLK_EXT_Pin */
  GPIO_InitStruct.Pin = MC_CLK_EXT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF0_MCO;
  HAL_GPIO_Init(MC_CLK_EXT_GPIO_Port, &GPIO_InitStruct);

  HAL_NVIC_SetPriority(EXTI1_IRQn, 5, 0); //Camera Interrupt Priority
}

/* USER CODE BEGIN 4 */

/*hb led CLK timer*/
/**
  * @brief TIM23 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM23_Init(void)
{

  /* USER CODE BEGIN TIM23_Init 0 */

  /* USER CODE END TIM23_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM23_Init 1 */

  /* USER CODE END TIM23_Init 1 */
  htim23.Instance = TIM23;
  htim23.Init.Prescaler = 249;
  htim23.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim23.Init.Period = 490;
  htim23.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim23.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim23) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim23, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 245;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim23, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM23_Init 2 */

  /* USER CODE END TIM23_Init 2 */
  HAL_TIM_MspPostInit(&htim23);

}


int def_count = 0;
uint8_t start_test = 0;
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  uint8_t activate_flag = 0;
  uint8_t first_time = 1;

  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  for(;;)
  {
	 def_count++;
//	 if(first_time == 1){
//		 first_time = 0;
//		    osDelay(5000);
//		    activate_flag = 1;
//	 }
//
//    if(activate_flag){
//    	activate_flag = 0;
//    	start_test = 1;
//    }
	 osDelay(1000);
    osThreadYield();
  }
  /* USER CODE END 5 */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
	  /* Blink LED2 to indicate */

  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
