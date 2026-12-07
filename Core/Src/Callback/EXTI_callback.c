/*
 * EXTI_callback.c
 *
 */
#include "callback.h"
#include "hardware_layer.h"
int irqCount = 0;
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if(GPIO_Pin == CAMERA_INPUT_Pin)
    {
    	HAL_NVIC_DisableIRQ(CAM_IRQn);
        // Keep ISR as short as possible
        const uint8_t command = SEND_CAMERA_POS;

        // Send to queue (CMSIS-RTOS v2 style)
    	if (osMessageQueuePut(q_instantCommandQueueId, &command, 0, 0) != osOK) {
    	    // Failed to send item to the queue
    		//Error_Handler();
    		irqCount++;
    	}
    	/* sending notification to instant command Handler to process the commands */
    	osThreadFlagsSet(t_instantCommandThread, 0x01);

    }
}

