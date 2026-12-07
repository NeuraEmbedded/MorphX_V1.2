
/*
 * Process the data recevied from the Host
 * ( calling from USB ISR )
 */
#include "callback.h"
#include "system_controller.h"

void HOST_Data_Processing(uint8_t* Buf, uint32_t length){

	if (length > (MAX_CHAR_PER_COMMAND-1) ) return ;/* don't process the data at all */

	Buf[length] = '\0';
	if( Instant_Command_Processing((char *)Buf) == STAT_OK){

		memset(Buf,'\0',length);

		return;
	}

	/* Add null character to terminate string */
	if (osMessageQueuePut(q_ReceivingCommandQueueId, Buf, 0, 0) != osOK) {
	    // Failed to send item to the queue
	    // Handle error
	  //  Error_Handler(); //debug
		char tmp[] = "ERROR Receive command queue full \r\n";
		sc_notify_data_send_task(tmp, strlen(tmp));
	}

	/* sending notification to commandHandler to process the commands */
	osThreadFlagsSet(t_commandRecThread, 0x01);
	memset(Buf, '\0', length);
}


/* Dark Field transfer complete call back */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart){
	/* data sent is only for debug Purpose */
	//char tmp[] = "uart call \r\n";
	//sc_notify_data_send_task(tmp, 11);
}
