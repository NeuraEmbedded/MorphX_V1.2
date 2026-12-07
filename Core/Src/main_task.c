#include "Motion_Parameters_Config.h"
#include "main_task.h"
#include <util.h>
/* Variable used in RTOS task */

uint32_t WCIdx = 0; //variable used to store wrong command index data

int ipt = 0;
int crh = 0;
int cpt = 0;
int mct = 0;
int hpt = 0;
int lct = 0;
int hbct = 0;
int apt = 0;
int pht= 0;
int sdt = 0;


/* Forward declarations for helper functions */
static bool perform_homing_sequence(TMC5160STEPPER *stepper, float feedrate);
static bool perform_second_homing_pass(TMC5160STEPPER *stepper, float feedrate);
static void send_homing_completed_response(TMC5160STEPPER *stepper);
static void send_homing_failed_response(TMC5160STEPPER *stepper);

/**
* @brief Function implementing the instant_position thread. this task is either notify from USB isr function instant command process
*  function or can be called from camera frame interrupt.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Instant_Position_Task */
void Instant_Position_Task(void *argument)
{
    uint8_t command = 0;
    uint32_t timeout = 10;

    for (;;)
    {
    	ipt++;
        // Wait indefinitely for flag
        if (osThreadFlagsWait(0x01, osFlagsWaitAny, timeout) == 0x01)
        {
            // Read queue until empty
            while (osMessageQueueGet(q_instantCommandQueueId, &command, NULL, 0) == osOK)
            {
            	//uint8_t status =  STAT_ERROR;
            	//for Debug
                switch (command)
                {
                    case H4_COMMAND:
                            sc_Hb_send_status();
                        break;

                    case AXIS_X:
                    case AXIS_Y:
                    case AXIS_Z:
                    case AXIS_U:
                    case AXIS_V:
                    case AXIS_W:
                        sc_get_axis_position(command); //shift to gcode parser
                        break;

                    case CAMERA_TRIG_ACTIVATE:
                        sc_cam_trig_activate();
                        sc_send_camera_command_reply(CAMERA_TRIG_ACTIVATE);
                        break;

                    case CAMERA_TRIG_DEACTIVATE:
                        sc_cam_trig_deactivate();
                        sc_send_camera_command_reply(CAMERA_TRIG_DEACTIVATE);
                        break;

                    case SEND_CAMERA_POS:
                        sc_send_camera_pos();
                        break;

                    case ALL_AXIS:
                        sc_get_position();
                        break;

                    case RX_INCORRECT_CMD:
                        sc_resend_incorrect_cmd(WCIdx);
                        break;

                    case SOLENOID_ON:
                    	solenoid_on();
                    	break;

                    case SOLENOID_OFF:
                    	solenoid_off();
                    	break;


                    default:
                        // Unknown command; optionally log or ignore
                        break;
                }


            }
        }
        osThreadYield();
    }
}

/* USER CODE BEGIN Command_Receiver_handler_Task */
/**
* @brief Function implementing the command_rx_handler_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Command_Receiver_handler_Task */
void command_receiver_handler_Task(void *pvParameters) {
	uint32_t timeout = 10;
    char Rec_Buf[MAX_CHAR_PER_COMMAND] = {0};
//    uint32_t timeout = 1U; // Timeout in milliseconds
    char *token;

    for (;;) {
    	crh++;
        /* Wait for notification from UART ISR using CMSIS-RTOS V2 notification API */
        if (osThreadFlagsWait(0x01, osFlagsWaitAny, timeout) == 0x01) {
            /* Process all available messages in the queue */
            while (osMessageQueueGetCount(q_ReceivingCommandQueueId) > 0) {
                if (osMessageQueueGet(q_ReceivingCommandQueueId, Rec_Buf, NULL, 0) == osOK) {
                    /* Use critical section to prevent interruption during command processing */
                    osKernelLock();

                    /* Split command based on carriage return */
                    token = strtok((char *)Rec_Buf, "\r\n");

                    while (token != NULL) {
                        /* Allocate only the required memory for each command */
                        size_t cmdLength = strlen(token);
                        char *command = (char *)osMemoryPoolAlloc(cmdRec_memoryPool, 0);
                        if (command != NULL) {
                            /* Copy command string */
                            memcpy(command, token, cmdLength);
                            command[cmdLength] = '\0';

                            /* Send command to processing queue */
                            osStatus mStat= osMessageQueuePut(q_commandProcessQueueId, &command, 0, 0);
                            if (mStat != osOK) {
                            	char errorData[] = "Command Buffer is full\r\n";
                            	sc_notify_data_send_task(errorData, 24);
                                //log_print("Command Buffer is full\r\n"); //for debug only
                                /* Free memory if queue is full */
                                osMemoryPoolFree(cmdRec_memoryPool, command);
                            }
                        } else {
                        	char errorData[] = "Memory allocation failed\r\n";
                        	sc_notify_data_send_task(errorData, 26);
                            //log_print("Memory allocation failed\r\n"); //for debug only
                        }

                        /* Get next token */
                        token = strtok(NULL, "\r\n");

                    }

                    osKernelUnlock();
                }
            }

            /* Notify command processing task using CMSIS-RTOS V2 API */
            osThreadFlagsSet(t_commandProcessingThread, 0x01);

        } else {
            /* Yield processor to other tasks if no notification received */
            osThreadYield();
        }
    }
}

/* USER CODE BEGIN Header_command_processing_Task */
/**
* @brief Function implementing the command_processing_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_command_processing_Task */
/**
 * Command processing task - receives commands from the command buffer queue,
 * processes them and forwards to the motion planner
 * Updated to use CMSIS-RTOS V2 API with improved efficiency
 */
void Command_Processing_Task(void *pvParameters)
{
    stat_t status;
    char cmd_pro[MAX_CHAR_PER_COMMAND] = {0};
    char *cmd = cmd_pro;
	char* command;
    uint32_t timeout = 10; // 10 ms

    for (;;)
    {
    	cpt++;
        /* Wait for notification using CMSIS-RTOS V2 API */
        if (osThreadFlagsWait(0x01, osFlagsWaitAny, timeout) == 0x01)
        {
            /* Process all available messages in the queue */
            while (osMessageQueueGetCount(q_commandProcessQueueId) > 0)
            {
                if (osMessageQueueGet(q_commandProcessQueueId, &command, NULL, 0) == osOK)
                {
                    /* Process the command directly without unnecessary copying */
                    status = gc_gcode_parser(command);

                    if (status != STAT_OK)
                    {
                        if (status == STAT_ERROR)
                        {
                        	//unable to move stepper
                        	char tmp[] = "GCODE ERROR \r\n";
                        	sc_notify_data_send_task(tmp, strlen(tmp));
                        	//Error_Handler(); //for debug only
                        }else if(status == STAT_MESSAGE_QUEUE_FULL){
                        	//message Queue full
                        	//able to brive motor but due to message queue
                        	//unable to notify axis position thread
                        	//log report
                        	char tmp[] = "GCODE ERROR MSGQFULL \r\n";
                        	sc_notify_data_send_task(tmp, strlen(tmp));
                        }
                    }


                    /* Free memory and notify the motion planner */
                    osMemoryPoolFree(cmdRec_memoryPool, command);

                }
            }
        }
        osThreadYield();
    }
}

/* USER CODE BEGIN Header_motion_control_Task */
/**
* @brief Function implementing the motion_planner thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_motion_control_Task */
void motion_control_Task(void *argument)
{
  /* USER CODE BEGIN motion_control_Task */
  /* Infinite loop */
	uint32_t moving_axes = 0; // how many axis need to move
	MovBuf mvbuf = {0};
  for(;;)
  {
	  mct++;
	  /* Wait for notification using CMSIS-RTOS V2 API */
	 	         if (osThreadFlagsWait(0x01, osFlagsWaitAny, 10) == 0x01)
	 	         {
	 	             /* Process all available messages in the queue */
	 	             while (osMessageQueueGetCount(q_motionControlQueueId) > 0)
	 	             {
	 	                 if (osMessageQueueGet(q_motionControlQueueId, &mvbuf, NULL, 0) == osOK){
	 	                	// Count active axes (use bit manipulation for better efficiency)
	 	                	for (uint32_t index = 0; index < MAX_SIMUL_AXIS; index++) {
	 	                	    moving_axes += (mvbuf.flags[index] >= 0); // Implicit conversion from boolean to int
	 	                	}

	 	                	// Skip if no axes to move
	 	                	if (moving_axes == 0) {
	 	                	    continue;
	 	                	}

	 	                	// Execute movement
	 	                	if (DriverMotors(mvbuf) != STAT_OK) {
	 	                		char errorBuff[] = "G90 G1 Movement not happened \r\n";
	 	                	    sc_notify_data_send_task(errorBuff, strlen(errorBuff));
	 	                	}

	 	                 }
	 	             }
	 	         }
      osThreadYield();
  }
  /* USER CODE END motion_control_Task */
}

/* USER CODE BEGIN Header_home_position_Task */
/**
* @brief Function implementing the homing_task thread.
* @param argument: Not used
* @retval None
*/
/* Process the homing of all the axes */

/* Global variables - assuming these are defined elsewhere */

void home_position_Task(void *argument)
{
    HomeBuf homebuf;
    TMC5160STEPPER *stepper;
    uint8_t waiting_homing_queue;
    //SW_MODE_Register SWMODE_REG = {0};

    /* Task initialization */
    osStatus_t status;
    uint32_t flags;

    for (;;)
    {
    	hpt++;
        /* Wait for notification with timeout - CMSIS-RTOS V2 style */
        flags = osThreadFlagsWait(0x00000001U, osFlagsWaitAny, 10);

        if ((flags & osFlagsError) == 0) // No error occurred
        {
            /* Get number of messages in the queue */
            waiting_homing_queue = osMessageQueueGetCount(q_homePositionQueueId);

            /* Process all pending homing requests */
            while (waiting_homing_queue--)
            {
                status = osMessageQueueGet(q_homePositionQueueId, &homebuf, NULL, 0);

                if (status == osOK)
                {
                    uint16_t axis = homebuf.homing_axis_num;
                    float feedrate = homebuf.feedrate;
                    stepper = cm.steppers[axis];

                    /* Suspend motion planning during homing */
                    osThreadSuspend(t_motionPlannerThread);

                    /* Begin homing sequence */
                    if (perform_homing_sequence(stepper, feedrate))
                    {
                        /* Send homing completion response */
                        send_homing_completed_response(stepper);
                    }
                    else
                    {
                        /* Handle homing failure */
                        send_homing_failed_response(stepper);
                    }

                    /* Resume motion planning */
                    osThreadResume(t_motionPlannerThread);
                }
            }
        }
        osThreadYield();
    }

}

/* Performs the homing sequence for a stepper motor */
static bool perform_homing_sequence(TMC5160STEPPER *stepper, float feedrate)
{
    SW_MODE_Register SWMODE_REG = {0};
    int32_t cur_vel = 0;
    uint32_t homing_status = 0;
    //bool homing_successful = false;

    /* Configure endstop detection based on homing direction */
    SWMODE_REG.value = readRegister(stepper, SW_MODE);
    SWMODE_REG.fields.swap_lr = stepper->Motion.HomeDir;
    /* enable END Stop for Home detection */
    SWMODE_REG.fields.stop_r_enable = true;
    SWMODE_REG.fields.stop_l_enable = true;
    writeRegister(stepper, SW_MODE, SWMODE_REG.value);

    /* Reset position counters */
    setCurrentPosition(stepper, 0, false);
    setTargetPosition(stepper, 0);

    /* Wait for motor to stop completely */
    uint32_t start_time = osKernelGetTickCount();
    do {
        cur_vel = getCurrentSpeed(stepper);

        /* Timeout protection */
        if ((osKernelGetTickCount() - start_time) > HOMING_TIME) {
            break;
        }
        osThreadYield(); /* Allow other tasks to run while waiting */
    } while (cur_vel != 0);

    /* Reset position counters again after stopping */
    setCurrentPosition(stepper, 0, false);
    setTargetPosition(stepper, 0);

    /* Move to home position */
    int32_t move_direction = stepper->Motion.HomeDir ? -1 : 1;
    setRampSpeeds(stepper, (int32_t)(feedrate * 0.70), feedrate);
    MoveTo(stepper, move_direction * stepper->Motion.MaxPos);
    run(stepper);

    /* Wait for endstop trigger or maximum position reached */
    start_time = osKernelGetTickCount();
    do {
        /* Check appropriate endstop based on home direction */
        homing_status = (stepper->Motion.HomeDir == 1) ?
                        getLefttReferenceStatus(stepper) :
                        getRightReferenceStatus(stepper);

        /* Check if we've reached target position without endstop trigger */
        if (getCurrentPosition(stepper) == (int32_t)getTargetPosition(stepper)) {
            break;
        }

        /* Timeout protection */
        if ((osKernelGetTickCount() - start_time) > HOMING_TIME) {
            return false; /* Homing failed - timeout */
        }
        osThreadYield(); /* Allow other tasks to run while waiting */
    } while (homing_status == 0);

    /* Reset coordinates after endstop detection */
    setTargetPosition(stepper, 0);
    setCurrentPosition(stepper, 0, true);
    stepper->Motion.CurrentPos = 0;

#ifdef TWO_STEP_HOMING
    /* Optional second homing pass for improved accuracy
     * */
    if (!perform_second_homing_pass(stepper, feedrate)) {
        return false;
    }
#endif

    /* Set final position and disable endstops */
    setTargetPosition(stepper, 0);
    setCurrentPosition(stepper, 0, true);
    stepper->Motion.CurrentPos = 0;

    SWMODE_REG.value = readRegister(stepper, SW_MODE);

    /*enable and disable END STOP from here*/
    #if USE_LEFT_ENDSTOP
    SWMODE_REG.fields.stop_l_enable = true;
	#else
	    SWMODE_REG.fields.stop_l_enable = false;
	#endif

	#if USE_RIGHT_ENDSTOP
	    SWMODE_REG.fields.stop_r_enable = true;
	#else
	    SWMODE_REG.fields.stop_r_enable = false;
	#endif

    writeRegister(stepper, SW_MODE, SWMODE_REG.value);

    /* Mark homing as complete */
    stepper->Status.Homed = true;

    return true;
}

#ifdef TWO_STEP_HOMING
/* Performs a second, more precise homing pass */
static bool perform_second_homing_pass(TMC5160STEPPER *stepper, float feedrate)
{
    uint32_t homing_status = 0;
    /* Move away from endstop */
    uint32_t dummy = getRightReferenceStatus(stepper);
    int32_t backoff_direction = stepper->Motion.HomeDir ? 1 : -1;
    setRampSpeeds(stepper, (int32_t)(feedrate * 0.70), feedrate);
    if(stepper->init.Axis == AXIS_Z){
    MoveTo(stepper, backoff_direction * BACKOFF_DISTANCE * 10000); //re check the back off distance for z only
    }else{
    	 MoveTo(stepper, (backoff_direction * BACKOFF_DISTANCE * stepper->Config.Steps_Per_mm)/*10000*/); //2mm
    }
    run(stepper);

    /* Wait for move to complete */
    uint32_t start_time = osKernelGetTickCount();
    while (ismoving(stepper) != 0) {
        if ((osKernelGetTickCount() - start_time) > 5000) {
            return false; /* Failed - timeout */
        }
        osThreadYield();
    }

    /* Reset position */
    setCurrentPosition(stepper, 0, false);
    setTargetPosition(stepper, 0);

    /* Perform second homing pass at slower speed */
    setRampSpeeds(stepper, (int32_t)((feedrate / 8) * 0.70), (feedrate / 8));
    int32_t move_direction = stepper->Motion.HomeDir ? -1 : 1;
    MoveTo(stepper, move_direction * stepper->Motion.MaxPos);
    run(stepper);

    /* Wait for endstop */
    start_time = osKernelGetTickCount();
    do {
        homing_status = (stepper->Motion.HomeDir == 1) ?
                        getLefttReferenceStatus(stepper) :
                        getRightReferenceStatus(stepper);

        if (getCurrentPosition(stepper) == (int32_t)getTargetPosition(stepper)) {
            break;
        }

        if ((osKernelGetTickCount() - start_time) > HOMING_TIME) {
            return false; /* Failed - timeout */
        }
        osThreadYield();
    } while (homing_status == 0);

    return true;
}
#endif

/* Helper function to safely access register functions */
//TODO : can be use to read register
static inline void safe_register_access(void (*func)(void), osThreadId_t *mutex_holder)
{
    /* CMSIS-OS2 mutex handling for register access */
    static osMutexId_t register_mutex = NULL;

    /* Create mutex if it doesn't exist */
    if (register_mutex == NULL) {
        const osMutexAttr_t mutex_attr = {
            "RegisterMutex",          // Name
            osMutexRecursive,         // Attr_bits
            NULL,                     // Memory for control block
            0U                        // Size for control block
        };
        register_mutex = osMutexNew(&mutex_attr);
    }

    /* Acquire mutex, execute function, release mutex */
    if (osMutexAcquire(register_mutex, osWaitForever) == osOK) {
        func();
        osMutexRelease(register_mutex);
    }
}

/* Sends homing completion response via UART */
static void send_homing_completed_response(TMC5160STEPPER *stepper)
{
	/*send notification to data send task handler */
    char type;
    uint16_t axis_type = stepper->init.Axis;
    uint32_t cmdIdx = 0;
    char dataBuffer[20] = {0};

    /* Determine axis letter */
    if (axis_type == AXIS_X) {
        type = 'X';
    } else if (axis_type == AXIS_Y) {
        type = 'Y';
    } else if (axis_type == AXIS_Z) {
        type = 'Z';
    } else if (axis_type == AXIS_U){
    	type = 'U';
    } else if (axis_type == AXIS_V){
    	type = 'V';
    } else{
    	type = '?';
    }
    /* Format response message */
    // reply Format should be like this "G28 AXIS_NAME CMD_IDX CRC \r\n"
    cmdIdx = get_send_command_index();
    int len  = sprintf(dataBuffer, "G28 %c %lu", type, cmdIdx);
    if (len > 0) {
        /* Calculate CRC */
        uint8_t crc = sending_data_calculate_crc8(dataBuffer, len);
        len += sprintf(dataBuffer + len," %u \r\n", crc);

        /* Store and send command */
        storeLastCmd(dataBuffer, len, cmdIdx);

        /* send notification to dataSend task handler */
        /*notify send data task handler */
        if(sc_notify_data_send_task(dataBuffer, len) != STAT_OK){
        	Error_Handler(); /*Debug purpose*/
        }

    }
}

/* Sends homing failure response */
static void send_homing_failed_response(TMC5160STEPPER *stepper)
{
	/* send notification to send data task handler */
    char type;
    uint16_t axis_type = stepper->init.Axis;
    char dataBuffer[20] = {0};
    /* Determine axis letter */
    if (axis_type == AXIS_X) {
        type = 'X';
    } else if (axis_type == AXIS_Y) {
        type = 'Y';
    } else if (axis_type == AXIS_Z) {
        type = 'Z';
    } else {
        type = '?'; /* Unknown axis */
    }

    uint32_t cmdIdx = get_send_command_index();
    /* Format error response */
    int len = sprintf(dataBuffer, "G28 %c ERROR %lu", type, cmdIdx);

    if (len > 0) {
        /* Calculate CRC */
        uint8_t crc = sending_data_calculate_crc8(dataBuffer, len);
       len +=  sprintf(dataBuffer + len, " %u \r\n", crc);

        /* Store and send command */
        storeLastCmd(dataBuffer, len, cmdIdx);

        /*notify send data task handler */
        if(sc_notify_data_send_task(dataBuffer, len) != STAT_OK){
        	Error_Handler(); /*Debug purpose*/
        }
    }
}


/* USER CODE BEGIN Header_led_control_Task */
/**
* @brief Function implementing the led_control thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_led_control_Task */
void led_control_Task(void *argument)
{
  /* USER CODE BEGIN led_control_Task */
  /* Infinite loop */
	LED_Buf led_buf = {0};
  for(;;)
  {
	  lct++;
	  /* Wait for notification using CMSIS-RTOS V2 API */
	 	         if (osThreadFlagsWait(0x01, osFlagsWaitAny, 10) == 0x01)
	 	         {
	 	             /* Process all available messages in the queue */
	 	             while (osMessageQueueGetCount(q_ledControlQueueId) > 0)
	 	             {
	 	                 if (osMessageQueueGet(q_ledControlQueueId, &led_buf, NULL, 0) == osOK){
	 	                	 //TODO : check the which axis position data is to be send get current position and send data via USB
	 	                	uint8_t last_set_led = 0; // Track last updated LED
	 	                	uint8_t taskType = 0;
	 	                	uint32_t cmdIdx = 0;
	 	                	for (uint8_t led_index = LED1; led_index < TOTAL_NUM_LEDS; led_index++) {
	 	                	    // Skip if LED flag is not set
	 	                	    if (led_buf.flags[led_index] == -1) {
	 	                	        continue;
	 	                	    }

	 	                	    // Record last updated LED
	 	                	    last_set_led = led_index;

	 	                	    // Determine if this is a darkfield LED (6 or 7)
	 	                	    bool is_darkfield = (led_index == 6 || led_index == 7);

	 	                	    // Set state or brightness based on brightness value
	 	                	    if (led_buf.brightness_val[led_index] <= -1) {
	 	                	        // Set LED state
	 	                	    	taskType = 1;
	 	                	        if (is_darkfield) {
	 	                	            darkfield_led_state_set(led_index, led_buf.state[led_index]);
	 	                	        } else {
	 	                	            led_state_set(&cm.LEDs[led_buf.flags[led_index]], led_buf.state[led_index]);
	 	                	        }
	 	                	    } else {
	 	                	        // Set LED brightness
	 	                	        if (is_darkfield) {
	 	                	            darkfield_led_set_brightness(led_index, led_buf.brightness_val[led_index]);
	 	                	        } else {
	 	                	            led_set_brightness(&cm.LEDs[led_index], led_buf.brightness_val[led_index]);
	 	                	        }
	 	                	    }
	 	                	}

	 	                	//reply part
	 	                	char temp[20] = {0};
	 	                	char led = get_ledtype(last_set_led);
	 	                	int len = 0;
	 	                   /* Atomic operation for thread safety */
	 	                     cmdIdx = get_send_command_index();
	 	                	if(taskType == 1){
	 	                		//led state
		 	                	 len = sprintf(temp, "L2 %c %lu", led, cmdIdx);

	 	                	}else{
	 	                		//led brightness
		 	                	len = sprintf(temp, "L1 %c %lu", led, cmdIdx);
	 	                	}
	 	                	uint8_t crc = sending_data_calculate_crc8(temp, len);
	 	                	len += sprintf(temp + len, " %u \r\n", crc);

	 	                	/* store send command */
	 	                	storeLastCmd(temp, len, cmdIdx);
	 	                	//get last updated LED and send data to send task handler
	 	                	if(osMessageQueuePut(q_sendDataQueueId, &temp, 0, 0) != osOK){
	 	                		//failed to add in a message queue
	 	                		//TODO : handle this routine
	 	                		Error_Handler(); //debug purpose need to send log report from here
	 	                	}
	 	                	//send notification to send data buffer
	 	                	osThreadFlagsSet(t_sendDataThread, 0x01);
	 	                 }
	 	             }
	 	         }
      osThreadYield();
  }
  /* USER CODE END led_control_Task */
}

/* USER CODE BEGIN Header_hb_control_Task */
/**
* @brief Function implementing the hb_control thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_hb_control_Task */
void hb_control_Task(void *argument)
{
  /* USER CODE BEGIN hb_control_Task */
  /* Infinite loop */
	Hb_Buf hb_buf = {0};
  for(;;)
  {
	  hbct++;
	  /* Wait for notification using CMSIS-RTOS V2 API */
	 	         if (osThreadFlagsWait(0x01, osFlagsWaitAny, 10) == 0x01)
	 	         {
	 	             /* Process all available messages in the queue */
	 	             while (osMessageQueueGetCount(q_hbControlQueueId) > 0)
	 	             {
	 	                 if (osMessageQueueGet(q_hbControlQueueId, &hb_buf, NULL, 0) == osOK){
	 	                	 //TODO : check the which axis position data is to be send get current position and send data via USB
	 						Hb_Process_Command(&hb_buf);
	 	                 }
	 	             }
	 	         }

	  osThreadYield();
  }
  /* USER CODE END hb_control_Task */
}

/* USER CODE BEGIN Header_axis_position_Task */
/**
* @brief Function implementing the axis_position thread.
* @param argument: Not used
* @retval None
*/

/* need to implement ik the sc  controller environmenrt use for on;ly for the tevsting purpose only */
// Temporary function declare
char getAxis(uint8_t axistype){
	char retVal;
	switch(axistype){
	case 0:
		retVal = 'X';
		break;
	case 1:
		retVal = 'Y';
		break;
	case 2 :
		retVal = 'Z';
		break;
	default :
		retVal = 'E'; /* handle the errorl case */
		break;
	}

	return retVal;
}

/* USER CODE BEGIN Header_axis_position_Task */
/**
* @brief Function implementing the axis_position thread.
* @param argument: Not used
* @retval None
*/

int position_send = 0;
void axis_position_Task(void *argument)
{
  /* USER CODE BEGIN axis_position_Task */
  /* Infinite loop */
  AxisPos_Buf axisPosBuf = {0};
  GCODE_UNIT cur_pos = 0, target_pos = 0;
  uint32_t osTickFreq = osKernelGetTickFreq();
  char temp[30] = {0}; // Single buffer reused for all operations
  const uint32_t POSITION_UPDATE_INTERVAL = 250; // Configurable update interval
  uint8_t safeOut = 0;
  for(;;)
  {
	  apt++;
    /* Wait for notification using CMSIS-RTOS V2 API */
    if (osThreadFlagsWait(0x01, osFlagsWaitAny, 10) == 0x01)
    {
      /* Process all available messages in the queue */
      while (osMessageQueueGetCount(q_axisPositionQueueId) > 0)
      {
        if (osMessageQueueGet(q_axisPositionQueueId, &axisPosBuf, NULL, 0) == osOK)
        {
#if (SEND_CUR_AXIS_POSITION == 1)
          if(axisPosBuf.flag == 1)
          {
        	  axisPosBuf.flag = 0; //reset
            /* Get axis name once */
            char axisName = getAxis(axisPosBuf.axis);
            taskENTER_CRITICAL();
            target_pos = getTargetPosition(cm.steppers[axisPosBuf.axis]);
            taskEXIT_CRITICAL();
            do {
            	position_send++;
              /* Get current position once per iteration */
            	taskENTER_CRITICAL();
            	cur_pos = getCurrentPosition(cm.steppers[axisPosBuf.axis]);
            	taskEXIT_CRITICAL();
              /* Calculate timestamp once */
              uint32_t tick = (osKernelGetTickCount()) * (1000 / osTickFreq); // Use cached osTickFreq

              /* Atomic operation for thread safety */
              uint32_t cmdIdx = get_send_command_index();

              /* Clear buffer instead of creating new ones */
              memset(temp, 0, sizeof(temp));

              /* Format data once */
              int len = sprintf(temp, "M114 %c %ld %lu %lu", axisName, cur_pos, tick, cmdIdx);
              uint8_t crc = sending_data_calculate_crc8(temp, len);
              len += sprintf(temp + len, " %u \r\n", crc);

              /* store send command */
              storeLastCmd(temp, len, cmdIdx);
              /* Send data once */
              if(osMessageQueuePut(q_sendDataQueueId, temp, 0, 0) != osOK)
              {
                /* Log error but don't crash in production */
                #ifdef DEBUG
                Error_Handler();
                #endif
                char errorTmpp[] = "ERROR send data queue full \r\n";
                sc_notify_data_send_task(errorTmpp, strlen(errorTmpp));
              }

              /* Notify send thread */
              osThreadFlagsSet(t_sendDataThread, 0x01);

              /* Only check again after delay - avoid tight polling */
              Delay_ms(POSITION_UPDATE_INTERVAL);

              //also check if receive 0
              //for debug only
              // prevent unnecessary execution if stuck
              if(cur_pos == 0){
            	  safeOut++;
            	  if(safeOut > 1){
            		  safeOut = 0;
            		  break;
            	  }
              }

            } while(cur_pos != target_pos);
          }
#endif
        }
      }
    }

    osThreadYield();
  }
  /* USER CODE END axis_position_Task */
}

/* USER CODE BEGIN Header_tx_data_Task */
/**
* @brief Function implementing the tx_data thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_tx_data_Task */
void tx_data_Task(void *argument)
{
  /* USER CODE BEGIN tx_data_Task */
  /* Infinite loop */
	uint8_t txDataBuffer[MAX_MESSAGE_LEN] = {0};
  for(;;)
  {
	  sdt++;
	  /* Wait for notification using CMSIS-RTOS V2 API */
	         if (osThreadFlagsWait(0x01, osFlagsWaitAny, 10) == 0x01)
	         {
	             /* Process all available messages in the queue */
	             while (osMessageQueueGetCount(q_sendDataQueueId) > 0)
	             {
	                 if (osMessageQueueGet(q_sendDataQueueId, txDataBuffer, NULL, 0) == osOK)
	                 {
	                	 /* call the log_Print function to transmit data */
	                	 log_print((char *)txDataBuffer);
	                 }
	             }
	         }
	          osThreadYield();
  }
  /* USER CODE END tx_data_Task */
}

extern uint8_t start_test;
int qcount = 0;
/* USER CODE BEGIN Header_peripheral_check_Task */
/**
* @brief Function implementing the peripheral_check thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_peripheral_check_Task */
void peripheral_check_Task(void *argument)
{
  /* USER CODE BEGIN peripheral_check_Task */
  /* Infinite loop */
	Peri_Buf periBuf = {0};
  for(;;)
  {
	  pht++;

	  /* Wait for notification using CMSIS-RTOS V2 API */

	 	         if (osThreadFlagsWait(0x01, osFlagsWaitAny, 10) == 0x01)
	 	         {
	 	             /* Process all available messages in the queue */
	 	             while (osMessageQueueGetCount(q_peripheralCheckQueueId) > 0)
	 	             {
	 	                 if (osMessageQueueGet(q_peripheralCheckQueueId, &periBuf, NULL, 0) == osOK){
	 	                	 //TODO : create a function to check peripheral after some interval
	 	                	 sc_process_peripehral(periBuf);
	 	                 }
	 	             }
	 	         }
	 	         //debug purpose only
//	 	         if(start_test == 1){
//	 	         char tempCmd = SEND_CAMERA_POS;
//	 	         qcount = osMessageQueueGetCount(q_instantCommandQueueId);
//
//	 	         if( osMessageQueuePut(q_instantCommandQueueId, &tempCmd, 0, 0) != osOK){
//	 	        	 Error_Handler();
//	 	         }
//	 	         osThreadFlagsSet(t_instantCommandThread, 0x01);
// 	        	 HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
//	 	         }else{
//	 	        	 osDelay(1000);
//	 	         }
      osThreadYield();
  }
  /* USER CODE END peripheral_check_Task */
}
