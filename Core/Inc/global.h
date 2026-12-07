#ifndef GLOBAL_H
#define GLOBAL_H

#include "main.h"
//#include "system_controller.h"

/*Global RTOS Thread Message ID, Thread id and Semaphore*/
extern osThreadId_t t_instantCommandThread;
extern osThreadId_t t_commandRecThread;
extern osThreadId_t t_commandProcessingThread;
extern osThreadId_t t_motionPlannerThread;
extern osThreadId_t t_homingThread;
extern osThreadId_t t_ledContrlThread;
extern osThreadId_t t_hbControlThread;
extern osThreadId_t t_axisPositionThread;
extern osThreadId_t t_sendDataThread;
extern osThreadId_t t_peripheralCheckThread;

extern osSemaphoreId_t transmissionSemaphoreId;
extern osSemaphoreId_t motorSpiSemaphoreId;

extern osMessageQueueId_t q_instantCommandQueueId;
extern osMessageQueueId_t q_ReceivingCommandQueueId;
extern osMessageQueueId_t q_commandProcessQueueId;
extern osMessageQueueId_t q_motionControlQueueId;
extern osMessageQueueId_t q_homePositionQueueId;
extern osMessageQueueId_t q_ledControlQueueId;
extern osMessageQueueId_t q_hbControlQueueId;
extern osMessageQueueId_t q_axisPositionQueueId;
extern osMessageQueueId_t q_sendDataQueueId;
extern osMessageQueueId_t q_peripheralCheckQueueId;

extern osMemoryPoolId_t cmdRec_memoryPool;
extern osMemoryPoolId_t cmdProcess_memoryPool;

/*global machine variable*/
//extern cmSingleton_t cm;				// canonical machine controller singleton

/* Peripheral handler */
extern SPI_HandleTypeDef hspi1;
extern SPI_HandleTypeDef hspi2;
extern SPI_HandleTypeDef hspi3;
extern UART_HandleTypeDef huart7;
extern UART_HandleTypeDef huart9;

/* Global buffer to transmit data */
extern char global_string_buff[]; /* global buffer to transmit data */
extern char global_position_buff[]; /* global buffer to send axis position data while axis movement*/
extern char global_axis_move_position_buffer[];
extern char global_camera_position_buff[];
extern char global_status_buff[];
extern char global_hb_string_buf[];
extern volatile uint32_t global_send_cmd_index;
extern volatile uint32_t global_camera_frame_index;

#define bitRead(value, bit) (((value) >> (bit)) & 0x01)

#endif /* GLOBAL_H */
