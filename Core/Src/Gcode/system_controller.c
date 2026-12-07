#include "system_controller.h"
#include "motion.h"
#include "util.h"
#include <TMCStepper.h>
#include <LED_Driver.h>
#include <Hb_Driver.h>
#include "cJSON.h"

extern volatile uint8_t hb_data_send_status_flag;
extern uint32_t WCIdx;
extern sendCmd_t sendBuffer[];
__attribute__((section(".noinit"), used)) volatile uint32_t magic_variable;
/***********************************************************************************
 **** GENERIC STATIC FUNCTIONS AND VARIABLES ***************************************
 ***********************************************************************************/


/***********************************
 * Model State Getters and Setters *
 ***********************************/
uint32_t sc_get_linenum(GCodeState_t *gcode_state) { return gcode_state->linenum; }
uint8_t sc_get_motion_mode(GCodeState_t *gcode_state) { return gcode_state->motion_mode; }
uint8_t sc_get_distance_mode(GCodeState_t *gcode_state) { return gcode_state->distance_mode; }
uint8_t sc_get_block_delete_switch() { return cm.gmx.block_delete_switch; }
// uint8_t sc_get_runtime_busy() { return (mp_get_runtime_busy());}
float sc_get_feed_rate(GCodeState_t *gcode_state) { return gcode_state->feed_rate; }
void sc_set_motion_mode(GCodeState_t *gcode_state, uint8_t motion_mode) { gcode_state->motion_mode = motion_mode; }
// void sc_set_spindle_mode(GCodeState_t *gcode_state, uint8_t spindle_mode) { gcode_state->spindle_mode = spindle_mode;}
// void sc_set_spindle_speed_parameter(GCodeState_t *gcode_state, float speed) { gcode_state->spindle_speed = speed;}
// void sc_set_tool_number(GCodeState_t *gcode_state, uint8_t tool) { gcode_state->tool = tool;}

void sc_set_model_linenum(uint32_t linenum){
	cm.gm.linenum = linenum; // you must first set the model line number,
							 //	nv_add_object((const char_t *)"n");	// then add the line number to the nv list
	}

/***********************************************************************************
 * CRITICAL HELPERS
 * Core functions supporting the canonical machining functions

 ***********************************************************************************/

/*
 * sc_deferred_write_callback() - write any changed G10 values back to persistence
 *
 *	Only runs if there is G10 data to write, there is no movement, and the serial queues are quiescent
 *	This could be made tighter by issuing an XOFF or ~CTS beforehand and releasing it afterwards.
 */

stat_t sc_deferred_write_callback()
{
	if ((cm.cycle_state == CYCLE_OFF) && (cm.deferred_write_flag == true))
	{
#ifdef __AVR
		if (xio_isbusy())
			return (STAT_OK); // don't write back if serial RX is not empty
#endif
		cm.deferred_write_flag = false;
		nvObj_t nv;
		for (uint8_t i = 1; i <= COORDS; i++)
		{
			for (uint8_t j = 0; j < AXES; j++)
			{
				sprintf((char *)nv.token, "g%2d%c", 53 + i, ("xyzabc")[j]);
				nv.index = nv_get_index((const char_t *)"", nv.token);
				nv.value = cm.offset[i][j];
				nv_persist(&nv); // Note: only writes values that have changed
			}
		}
	}
	return (STAT_OK);
}
/* Send the valid motions to queue
 *
 * movementBuf has a structure with
 * target poistions
 * target flags
 *
 * it'll fill the current motion parameter to the structure which is going to be used by motion planner
 *
 *  */
stat_t sc_set_movement_buffer(GCODE_UNIT target[], GCODE_UNIT flags[])
{
    MovBuf movementBuf = {0};
 //   uint32_t timeout_ticks = osKernelGetTickFreq() / 2;  // 500ms timeout
    uint8_t axis_limit = 0;

    // Initialize only necessary part of the flags
    for (uint8_t i = 0; i < MAX_SIMUL_AXIS; ++i) {
        movementBuf.flags[i] = -1;
    }

    for (uint8_t axis = AXIS_X; axis < MAX_MOTOR_DRIVERS && axis_limit < MAX_SIMUL_AXIS; ++axis) {
        if (flags[axis] != 1 || cm.a[axis].axis_mode == AXIS_DISABLED) {
            continue;
        }

        if (cm.a[axis].axis_mode == AXIS_STANDARD || cm.a[axis].axis_mode == AXIS_INHIBITED) {
            movementBuf.mv.feedrate = cm.gm.feed_rate;
            movementBuf.mv.distancemode = cm.gm.distance_mode;
            movementBuf.mv.target[axis] = cm.gn.target[axis];

            movementBuf.flags[axis_limit++] = axis;
        }
    }

    if (axis_limit > 0) {
        if (osMessageQueueGetSpace(q_motionControlQueueId) > 0) {
            osMessageQueuePut(q_motionControlQueueId, &movementBuf, 0, 0);
            osThreadFlagsSet(t_motionPlannerThread, 0x01);
        } else {
        	/* send fail log report */
        	//TODO : log error report
           // log_error("Motion queue full: failed to enqueue movement.");
            return STAT_MOVEMEMENT_BUFFER_FULL;
        }
    }

    return STAT_OK;
}

/*************************************************************************
 * CANONICAL MACHINING FUNCTIONS
 *	Values are passed in pre-unit_converted state (from gn structure)
 *	All operations occur on gm (current model state)
 *
 * These are organized by section number (x.x.x) in the order they are
 * found in NIST RS274 NGCv3
 ************************************************************************/

/******************************************
 * Initialization and Termination (4.3.2) *
 ******************************************/
/*
 * canonical_machine_init() - Config init cfg_init() must have been run beforehand
 */

void canonical_machine_init()
{
	// If you can assume all memory has been zeroed by a hard reset you don't need this code:
	//	memset(&cm, 0, sizeof(cm));					// do not reset canonicalMachineSingleton once it's been initialized
	memset(&cm.gm, 0, sizeof(GCodeState_t)); // clear all values, pointers and status
	memset(&cm.gn, 0, sizeof(GCodeInput_t));
	memset(&cm.gf, 0, sizeof(GCodeInput_t));
	memset(&cm.homed, 0, sizeof(uint8_t) * AXES);
	memset(&cm.steppers, 0, sizeof(TMC5160STEPPER *) * AXES);

	if (MAX_MOTOR_DRIVERS > AXES)
	{

		send_Error(NULL, "trying to use more than supported number of stepper axis");
	}

	cm.steppers[AXIS_X] = AXIS_X_ENABLE ? TMC5160Stepper(X_MOT_CS_GPIO_Port, X_MOT_CS_Pin, AXIS_X, false) : NULL;
	cm.steppers[AXIS_Y] = AXIS_Y_ENABLE ? TMC5160Stepper(Y_MOT_CS_GPIO_Port, Y_MOT_CS_Pin, AXIS_Y, false) : NULL;
	cm.steppers[AXIS_Z] = AXIS_Z_ENABLE ? TMC5160Stepper(Z_MOT_CS_GPIO_Port, Z_MOT_CS_Pin, AXIS_Z, false) : NULL;
	cm.steppers[AXIS_U] = AXIS_U_ENABLE ? TMC5160Stepper(U_MOT_CS_GPIO_Port, U_MOT_CS_Pin, AXIS_U, false) : NULL;
	cm.steppers[AXIS_V] = AXIS_V_ENABLE ? TMC5160Stepper(HB_ADC_CS_GPIO_Port, HB_ADC_CS_Pin, AXIS_V,false) : NULL;
	//	cm.steppers[AXIS_W] = AXIS_W_ENABLE ? TMC5160Stepper(W_MOT_CS_GPIO_Port, W_MOT_CS_Pin, AXIS_W) : NULL;
	//	cm.steppers[AXIS_A] = AXIS_A_ENABLE ? TMC5160Stepper(A_MOT_CS_GPIO_Port, A_MOT_CS_Pin, AXIS_A) : NULL;
	//	cm.steppers[AXIS_B] = AXIS_B_ENABLE ? TMC5160Stepper(B_MOT_CS_GPIO_Port, B_MOT_CS_Pin, AXIS_B) : NULL;
	//	cm.steppers[AXIS_C] = AXIS_C_ENABLE ? TMC5160Stepper(C_MOT_CS_GPIO_Port, C_MOT_CS_Pin, AXIS_C) : NULL;

	/******************************************/

	cm.units_mode = MILLIMETERS; // G21
	cm.gm.feed_rate = 2;		 // 2mm as default;

	for (uint16_t axis = AXIS_X; axis < MAX_MOTOR_DRIVERS; axis++)
	{
		if (cm.steppers[axis] == NULL)
		{
			continue;
		}
		cm.steppers[axis]->init.Axis = axis;
		if (TMC5160_begin(cm.steppers[axis]) != STAT_OK)
		{
			uint8_t error = 0;
			error = error + 1;
			UNUSED(error);
			//				Error_Handler();
		}
	}
	/*
	 *
	 */

	/*
	 * Write a programe to enale all the motors
	 */
	for (uint8_t i = 0; i < MAX_MOTOR_DRIVERS; i++)
	{
		if (cm.steppers[i] == NULL)
		{
			continue; /* Leave disbled axis */
		}
		cm.a[i].axis_mode = AXIS_STANDARD; /* currently activating all (need to change to configured) */
		cm.homed[i] = true;				   /* Homing all without condition( Need to Change )*/ //TODO: need to disable

		cm.a[i].feedrate_max = 2; //	2mm/sec
		cm.a[i].travel_max = cm.steppers[i]->Motion.MaxPos;
		cm.a[i].travel_min = cm.steppers[i]->Motion.MinPos;

		/*
		 * setting units to mm
		 */
	}

	canonical_machine_init_assertions(); // establish assertions

	ACTIVE_MODEL = MODEL; // setup initial Gcode model pointer

	// set g code defaults
	sc_set_distance_mode(cm.distance_mode);

	cm.gmx.block_delete_switch = true;

	// never start a machine in a motion mode
	cm.gm.motion_mode = MOTION_MODE_CANCEL_MOTION_MODE;

	// reset request flags
	cm.feedhold_requested = false;
	cm.queue_flush_requested = false;
	cm.cycle_start_requested = false;

	// signal that the machine is ready for action
	cm.machine_state = MACHINE_READY;
	cm.combined_state = COMBINED_READY;

	/*
	 * LED Controlling intialization
	 */

	DAC_Handle h_DAC1 = {HB_SPI_HANDLERPtr, LED_DAC_CS1_GPIO_Port, LED_DAC_CS1_Pin};
	DAC_Handle h_DAC2 = {HB_SPI_HANDLERPtr, LED_DAC_CS2_GPIO_Port, LED_DAC_CS2_Pin};

	memcpy(&cm.LEDs[LED1].h_dac, &h_DAC1, sizeof(DAC_Handle));
	cm.LEDs[LED1].ch_num = LED1;
	cm.LEDs[LED1].led_port = LED_CLK_1_GPIO_Port;
	cm.LEDs[LED1].led_pin = LED_CLK_1_Pin;

	memcpy(&cm.LEDs[LED2].h_dac, &h_DAC1, sizeof(DAC_Handle));
	cm.LEDs[LED2].ch_num = LED2;
	cm.LEDs[LED2].led_port = LED_CLK_2_GPIO_Port;
	cm.LEDs[LED2].led_pin = LED_CLK_2_Pin;

	memcpy(&cm.LEDs[LED3].h_dac, &h_DAC1, sizeof(DAC_Handle));
	cm.LEDs[LED3].ch_num = LED3;
	cm.LEDs[LED3].led_port = LED_CLK_3_GPIO_Port;
	cm.LEDs[LED3].led_pin = LED_CLK_3_Pin;

	memcpy(&cm.LEDs[LED4].h_dac, &h_DAC2, sizeof(DAC_Handle));
	cm.LEDs[LED4].ch_num = LED4;
	cm.LEDs[LED4].led_port = LED_CLK_4_GPIO_Port;
	cm.LEDs[LED4].led_pin = LED_CLK_4_Pin;

	memcpy(&cm.LEDs[LED5].h_dac, &h_DAC2, sizeof(DAC_Handle));
	cm.LEDs[LED5].ch_num = LED5;
	cm.LEDs[LED5].led_port = LED_CLK_5_GPIO_Port;
	cm.LEDs[LED5].led_pin = LED_CLK_5_Pin;

	memcpy(&cm.LEDs[LED6].h_dac, &h_DAC2, sizeof(DAC_Handle));
	cm.LEDs[LED6].ch_num = LED6;
	cm.LEDs[LED6].led_port = LED_CLK_6_GPIO_Port;
	cm.LEDs[LED6].led_pin = LED_CLK_6_Pin;

	for (uint8_t channel = LED1; channel <= TOTAL_NUM_LEDS; channel++)
	{ /* turning of all clocks */
		GPIO_Write_Pin(cm.LEDs[channel].led_port, cm.LEDs[channel].led_pin, PIN_LOW);
	}

	/* set DARKFIELD LED */
	// send default state of dark field LED Ring (OFF state)
//	darkfield_led_state_set(cm.LEDs[LED6].ch_num, 0);
//	darkfield_led_set_brightness(cm.LEDs[LED6].ch_num, 0);
//
//	darkfield_led_state_set(cm.LEDs[LED7].ch_num, 0);
//	darkfield_led_set_brightness(cm.LEDs[LED7].ch_num, 0);

}

/*
 * canonical_machine_init_assertions()
 * canonical_machine_test_assertions() - test assertions, return error code if violation exists
 */

void canonical_machine_init_assertions(void)
{
	cm.magic_start = MAGICNUM;
	cm.magic_end = MAGICNUM;
	cm.gmx.magic_start = MAGICNUM;
	cm.gmx.magic_end = MAGICNUM;

	//	arc.magic_start = MAGICNUM;
	//	arc.magic_end = MAGICNUM;
}

/*
stat_t canonical_machine_test_assertions(void)
{
	if ((cm.magic_start 	!= MAGICNUM) || (cm.magic_end 	  != MAGICNUM)) return (STAT_CANONICAL_MACHINE_ASSERTION_FAILURE);
	if ((cm.gmx.magic_start != MAGICNUM) || (cm.gmx.magic_end != MAGICNUM)) return (STAT_CANONICAL_MACHINE_ASSERTION_FAILURE);
	if ((arc.magic_start 	!= MAGICNUM) || (arc.magic_end    != MAGICNUM)) return (STAT_CANONICAL_MACHINE_ASSERTION_FAILURE);
	return (STAT_OK);
}


 * sc_soft_alarm() - alarm state; send an exception report and stop processing input
 * sc_clear() 	   - clear soft alarm
 * sc_hard_alarm() - alarm state; send an exception report and shut down machine


stat_t sc_soft_alarm(stat_t status)
{
	rpt_exception(status);					// send alarm message
	cm.machine_state = MACHINE_ALARM;
	return (status);						// NB: More efficient than inlining rpt_exception() call.
}*/

stat_t sc_clear(nvObj_t *nv) // clear soft alarm
{
	if (cm.cycle_state == CYCLE_OFF)
	{
		cm.machine_state = MACHINE_PROGRAM_STOP;
	}
	else
	{
		cm.machine_state = MACHINE_CYCLE;
	}
	return (STAT_OK);
}

/*
stat_t sc_hard_alarm(stat_t status)
{
	// stop the motors and the spindle
	stepper_init();							// hard stop
	sc_spindle_control(SPINDLE_OFF);

	// disable all MCode functions
//	gpio_set_bit_off(SPINDLE_BIT);			//++++ this current stuff is temporary
//	gpio_set_bit_off(SPINDLE_DIR);
//	gpio_set_bit_off(SPINDLE_PWM);
//	gpio_set_bit_off(MIST_COOLANT_BIT);		//++++ replace with exec function
//	gpio_set_bit_off(FLOOD_COOLANT_BIT);	//++++ replace with exec function

	rpt_exception(status);					// send shutdown message
	cm.machine_state = MACHINE_SHUTDOWN;
	return (status);
}
*/

/**************************
 * Representation (4.3.3) *
 **************************/

/**************************************************************************
 * Representation functions that affect the Gcode model only (asynchronous)
 *
 *	sc_select_plane()			- G17,G18,G19 select axis plane
 *	sc_set_units_mode()			- G20, G21
 *	sc_set_distance_mode()		- G90, G91
 *	sc_set_coord_offsets()		- G10 (delayed persistence)
 *
 *	These functions assume input validation occurred upstream.
 */

stat_t sc_set_distance_mode(uint8_t mode)
{
	cm.gm.distance_mode = mode; // 0 = absolute mode, 1 = incremental
	return (STAT_OK);
}

/*
 * sc_set_position() - set the position of a single axis in the model, planner and runtime
 *
 *	This command sets an axis/axes to a position provided as an argument.
 *	This is useful for setting origins for homing, probing, and other operations.
 *
 *  !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
 *	!!!!! DO NOT CALL THIS FUNCTION WHILE IN A MACHINING CYCLE !!!!!
 *  !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
 *
 *	More specifically, do not call this function if there are any moves in the planner or
 *	if the runtime is moving. The system must be quiescent or you will introduce positional
 *	errors. This is true because the planned / running moves have a different reference frame
 *	than the one you are now going to set. These functions should only be called during
 *	initialization sequences and during cycles (such as homing cycles) when you know there
 *	are no more moves in the planner and that all motion has stopped.
 *	Use sc_get_runtime_busy() to be sure the system is quiescent.
 */

void sc_set_position(uint8_t axis, float position)
{
	cm.gmx.position[axis] = position;
	cm.gm.target[axis] = position;
}

/**
 * @brief  get the current position of all axis.
 *
 * @return        STAT_OK if success in getting current position, STAT_ERROR if failed.
 *
 * @note   give notification to axis movement task to get current position
 *
 * @note	depreciated as this function is now used directly from Instant command processing Routine
 */
stat_t sc_get_position(void){
	/* get position of all axis */
	// data format "M114 AXIS_NAME CUR_POS TICK SEND_CMD CRC \r\n"
	for(int axis=0; axis<MAX_MOTOR_DRIVERS; axis++){
		sc_get_axis_position(axis);
	}

	return STAT_OK;
}

/**
 * @brief  check if the axis is moving
 *
 * @return        STAT_OK if success in getting axis motion status , STAT_ERROR if failed.
 *
 * @note
 */
stat_t sc_get_axis_is_moving(void)
{
	//data format : AXIS_NAME MOVING_STATUS
	size_t len = 0;
	char movStatusBuff[20] = {0};
	/* command send index */
	uint32_t cmdIdx = get_send_command_index();
	for (uint8_t axis = AXIS_X; axis < AXES; axis++)
	{
		//		float position = cm.gm.target[axis] - sc_get_active_coord_offset(axis);
		uint8_t is_moving = !(isvelzero(cm.steppers[axis]));
		len += sprintf(movStatusBuff + len, "%c:%c %ld", "XYZABC"[axis], "IB"[is_moving], cmdIdx);

	}
	//add crc
	uint8_t crc = sending_data_calculate_crc8(movStatusBuff, len);
	len += sprintf(movStatusBuff + len, " %d \r\n", crc);
	//store command
	storeLastCmd(movStatusBuff, len, cmdIdx);
	//TODO: send this position Buffer to data send task handler and notify it
	if(osMessageQueuePut(q_sendDataQueueId, movStatusBuff, 0, 0) != osOK){
		Error_Handler(); //debug
		return STAT_MESSAGE_QUEUE_FULL;
	}
	osThreadFlagsSet(t_sendDataThread, 0x01);

	return STAT_OK;
}
/**
 *	 @brief		get the current position of requested axis.
 *
 *	@param		axis info.
 * 	@return     STAT_OK if success in getting current position, STAT_ERROR if failed.
 *
 * 	@note   give notification to axis movement task to get current position
 */
stat_t sc_get_axis_position(uint8_t axis){
	/* get current axis position */
		vTaskSuspendAll();
		GCODE_UNIT position = getCurrentPosition_mm(cm.steppers[axis]);
		xTaskResumeAll();

		// Create a local buffer for formatting
	    char local_buf[30];
	    char axis_type;
	    int len = 0;
	    uint32_t tick = 0;
	    uint32_t cmdIdx = 0;
	    uint32_t crc = 0;
	    // Determine axis type
	    if (axis == AXIS_X) axis_type = 'X';
	    else if (axis == AXIS_Y) axis_type = 'Y';
	    else if (axis == AXIS_Z) axis_type = 'Z';
	    else if (axis == AXIS_U) axis_type = 'U';
	    else if (axis == AXIS_V) axis_type = 'V';

	    // Get tick and format everything into local buffer
	    tick = getKernelTickCount(); //this function return tick in ms
	    cmdIdx = get_send_command_index();

	    //"M114 AXIS_NAME CUR_POS TICK CMD_IDX CRC \r\n"

	    len = sprintf(local_buf, "M114 %c %ld %ld %ld", axis_type, position, tick, cmdIdx);
	    //calculate crc
	    crc = sending_data_calculate_crc8(local_buf, len);
	    len += sprintf(local_buf + len , " %ld \r\n", crc);

	    //Store last send command
	    storeLastCmd(local_buf, len, cmdIdx);

	    //send data to the send data task
	    if(osMessageQueuePut(q_sendDataQueueId, local_buf, 0, 0) != osOK){
	    	//Error_Handler(); //for debug only
	    }
	    // Notify task thread
		//__DSB(); // Data Synchronization Barrier
	    osThreadFlagsSet(t_sendDataThread, 0x01);

	    return STAT_OK;
}

/******************************************
 ****** Camera interface functions *******
 ******************************************/

/**
 *	 @brief		trigger interrupt for camera interface
 *
 *	@param		none.
 * 	@return     STAT_OK if triggered else return STAT_ERROR.
 *
 * 	@note   this function also Reset the global variable which store current camera frame.
 */
stat_t sc_cam_trig_activate()
{
	camera_enable();
	global_camera_frame_index = 0; //restart camera frame index
	__DSB(); // data sync barrier
	return STAT_OK;
}

/**
 *	 @brief		disable camera trigger interrupt for camera interface.
 *
 *	@param		none.
 * 	@return     STAT_OK if deactivated else return STAT_ERROR.
 *
 * 	@note   this function also Reset the global variable which store current camera frame.
 */
stat_t sc_cam_trig_deactivate()
{
	camera_disable();
	global_camera_frame_index = 0; //restart camera frame index
	__DSB(); //data sync barrier
	return STAT_OK;
}


void ClearMessageQueue(osMessageQueueId_t queue_id) {
    osStatus_t status;
    uint8_t dummy[sizeof(MovBuf)]; // Adjust this to your message size
    while (osMessageQueueGetCount(queue_id) > 0) {
        status = osMessageQueueGet(queue_id, dummy, NULL, 0);
        if (status != osOK) {
            break; // Stop if something goes wrong
        }
    }
}


/**
 *	 @brief		send camera current axis position with its current frame value.
 *
 *	@param		none.
 * 	@return     STAT_OK if get correct position else return STAT_ERROR.
 *
 * 	@note   send the current position and data current frame value, this function is called from camera ISR callback function
 * 			send notification to axis position task.
 */
/*TODO : need to check the code flow for this function as it is critical for machine working with software interface*/
//temporaray
uint32_t camera_error_count = 0;
stat_t sc_send_camera_pos(){
	uint8_t status = STAT_ERROR;
	//send axis position of all the axis with tick and camera frame index value
	//data format : "M114 AXIS_NAME CUR_POS TICK CAMER_FRAME SEND_CMD_IDX CRC \r\n"

	//get tick value
	char tempBuff[50] = {0};
	int tmpLen = 0;
	uint32_t cmdIdx = 0;
	uint32_t tick = getKernelTickCount();
	//increment camera frame

	//Critical section for global index
	osKernelLock();
		uint32_t frame = global_camera_frame_index++;
	osKernelUnlock();

	memset(global_camera_position_buff, '\0', MAX_MESSAGE_LEN);
	for(uint8_t axis= AXIS_X; axis < MAX_MOTOR_DRIVERS; axis++){
		//osKernelLock();
		GCODE_UNIT position = getCurrentPosition(cm.steppers[axis]);
		//osKernelUnlock();
		cmdIdx = get_send_command_index();
		int len = 0;
		len = sprintf(tempBuff, "M114 %c %ld %ld %ld %ld", "XYZUVW"[axis], position, tick, frame, cmdIdx);
		//add crc
		uint8_t crc = sending_data_calculate_crc8(tempBuff, len);
		len += sprintf(tempBuff + len, " %d \r\n", crc);

		//store command
		 storeLastCmd(tempBuff, len, cmdIdx);

		memcpy(global_camera_position_buff + tmpLen, tempBuff, len);
		tmpLen = strlen(global_camera_position_buff);
	}

	/*get the data format now send data to message queue of send data task*/
	if(osMessageQueuePut(q_sendDataQueueId, global_camera_position_buff, 0, 0) != osOK){
		//Error_Handler(); //for debug
		//clear message buffer
		ClearMessageQueue(q_sendDataQueueId);
		camera_error_count++;
		char errBuff[] = "ERROR MSG QUEUE POS \r\n";
		sc_notify_data_send_task(errBuff, strlen(errBuff));
	}
	/*Noltify send data thread*/
	osThreadFlagsSet(t_sendDataThread, 0x01);
	HAL_NVIC_EnableIRQ(CAM_IRQn);
	return status;
}

/******************** Custom configuration function *********************/
stat_t sc_set_motor_current()
{
	stat_t status = STAT_OK;
	for (uint8_t axis = 0; axis < MAX_MOTOR_DRIVERS; axis++)
	{
		//vTaskSuspendAll();
		if (cm.gf.target[axis])
		{
			// set initial currents and delay
			setRunHoldCurrent(cm.steppers[axis], cm.gn.target[axis], cm.gn.idle_value);
		}
		//xTaskResumeAll();
	}

	return status;
}

/*
 * Set the microstepping value to every axis basedon the user command
 *
 */
stat_t sc_set_steps_per_mm()
{
	stat_t status = STAT_OK;
	// trap zero feed rate condition

	for (uint8_t axis = 0; axis < MAX_MOTOR_DRIVERS; axis++)
	{
		if (cm.gf.target[axis])
		{

			cm.steppers[axis]->Config.Steps_Per_mm = (uint32_t)cm.gn.target[axis];
		}
		else
		{
			/* No need any operation on that axis */
		}
	}

	return (status);
}

/*
 *
 * Set min and max position of axis
 *
 * If value greater than existed maximum position it'll set new max position
 * if value less than existed maximum position
 *
 */
stat_t sc_set_minmax_pos()
{
	stat_t status = STAT_OK;

	for (uint8_t axis = 0; axis < MAX_MOTOR_DRIVERS; axis++)
	{
		if (cm.gf.target[axis])
		{ /* If flag exists */

			if (cm.gn.selection == 1)
			{ // minimum

				cm.steppers[axis]->Motion.MinPos = cm.gn.target[axis];
			}
			else if (cm.gn.selection == 0)
			{ // maximum
				cm.steppers[axis]->Motion.MaxPos = cm.gn.target[axis];
			}
		}
	}
	return status;
}
/*
 * Setting up the maximum Amax in the 6 point ramp
 */

stat_t sc_set_amax()
{
	stat_t status = STAT_OK;

	for (uint8_t axis = 0; axis < MAX_MOTOR_DRIVERS; axis++)
	{

		if (cm.gf.target[axis])
		{

			cm.steppers[axis]->Ramp.AMAX = cm.gn.target[axis];
			status = setAccelerations(cm.steppers[axis], cm.steppers[axis]->Ramp.AMAX * cm.steppers[axis]->Config.Steps_Per_mm, cm.steppers[axis]->Ramp.DMAX * cm.steppers[axis]->Config.Steps_Per_mm,
									  cm.steppers[axis]->Ramp.A1 * cm.steppers[axis]->Config.Steps_Per_mm, cm.steppers[axis]->Ramp.D1 * cm.steppers[axis]->Config.Steps_Per_mm);
		}
	}

	return status;
}

/*
 *
 * Setting up the max deacceleration in the 6 point Ramp
 */

stat_t sc_set_dmax()
{
	stat_t status = STAT_OK;

	for (uint8_t axis = 0; axis < MAX_MOTOR_DRIVERS; axis++)
	{

		if (cm.gf.target[axis])
		{

			cm.steppers[axis]->Ramp.DMAX = cm.gn.target[axis];
			status = setAccelerations(cm.steppers[axis], cm.steppers[axis]->Ramp.AMAX * cm.steppers[axis]->Config.Steps_Per_mm, cm.steppers[axis]->Ramp.DMAX * cm.steppers[axis]->Config.Steps_Per_mm,
									  cm.steppers[axis]->Ramp.A1 * cm.steppers[axis]->Config.Steps_Per_mm, cm.steppers[axis]->Ramp.D1 * cm.steppers[axis]->Config.Steps_Per_mm);
		}
	}

	return status;
}

stat_t sc_set_A1()
{
	stat_t status = STAT_OK;

	for (uint8_t axis = 0; axis < MAX_MOTOR_DRIVERS; axis++)
	{
		if (cm.gf.target[axis])
		{

			cm.steppers[axis]->Ramp.A1 = cm.gn.target[axis];
			status = setAccelerations(cm.steppers[axis], cm.steppers[axis]->Ramp.AMAX * cm.steppers[axis]->Config.Steps_Per_mm, cm.steppers[axis]->Ramp.DMAX * cm.steppers[axis]->Config.Steps_Per_mm,
									  cm.steppers[axis]->Ramp.A1 * cm.steppers[axis]->Config.Steps_Per_mm, cm.steppers[axis]->Ramp.D1 * cm.steppers[axis]->Config.Steps_Per_mm);
		}
	}

	return status;
}

/*
 * Setup the D1 parameter in 6 point RAMP
 */
stat_t sc_set_D1()
{
	stat_t status = STAT_OK;

	for (uint8_t axis = 0; axis < MAX_MOTOR_DRIVERS; axis++)
	{

		if (cm.gf.target[axis])
		{

			cm.steppers[axis]->Ramp.D1 = cm.gn.target[axis];
			status = setAccelerations(cm.steppers[axis], cm.steppers[axis]->Ramp.AMAX * cm.steppers[axis]->Config.Steps_Per_mm, cm.steppers[axis]->Ramp.DMAX * cm.steppers[axis]->Config.Steps_Per_mm,
									  cm.steppers[axis]->Ramp.A1 * cm.steppers[axis]->Config.Steps_Per_mm, cm.steppers[axis]->Ramp.D1 * cm.steppers[axis]->Config.Steps_Per_mm);
		}
	}

	return status;
}

/*
 * Setup the Shaft direction for the motors
 *
 *
 */
stat_t sc_change_shaft()
{
	stat_t status = STAT_OK;

	for (uint8_t axis = 0; axis < MAX_MOTOR_DRIVERS; axis++)
	{

		if (cm.gf.target[axis])
		{

			cm.steppers[axis]->Motion.ShaftDir = cm.gn.target[axis];
			setRerverShaft(cm.steppers[axis]);
		}
	}

	return status;
}

/*
 * It'll change the homing direction
 */
stat_t sc_change_homing_direction()
{

	stat_t status = STAT_OK;

	for (uint8_t axis = 0; axis < MAX_MOTOR_DRIVERS; axis++)
	{

		if (cm.gf.target[axis])
		{

			cm.steppers[axis]->Motion.HomeDir = (cm.gn.target[axis] == 1) ? 1 : 0;
		}
	}

	return status;
}

stat_t sc_get_firmware()
{
	// M115: Get Firmware Version and Capabilities, see https://www.reprap.org/wiki/G-code#M115:_Get_Firmware_Version_and_Capabilities.
	//	static const char m115_response[] PROGMEM = "FIRMWARE_NAME:TinyG, FIRMWARE_URL:https%%3A//github.com/synthetos/TinyG, FIRMWARE_VERSION:%0.2f, FIRMWARE_BUILD:%0.2f, HARDWARE_PLATFORM:%0.2f, HARDWARE_VERSION:%0.2f\n";
	//	fprintf_P(stderr, m115_response, cs.fw_version, cs.fw_build, cs.hw_platform, cs.hw_version);
	return (STAT_OK);
}

/********************************
 * Machining Attributes (4.3.5) *
 ********************************/
/*
 * sc_set_feed_rate() - F parameter (affects MODEL only)
 *
 * Normalize feed rate to mm/min or to minutes if in inverse time mode
 */

stat_t sc_set_feed_rate(float feed_rate)
{

	cm.gm.feed_rate = feed_rate; // in mm
	return (STAT_OK);
}

/*
 * sc_straight_feed() - G1
 */
stat_t sc_straight_feed(GCODE_UNIT target[], GCODE_UNIT flags[])
{
	// trap zero feed rate condition
	if (fp_ZERO(cm.gm.feed_rate))
	{
		return (STAT_GCODE_FEEDRATE_NOT_SPECIFIED);
	}
	cm.gm.motion_mode = MOTION_MODE_STRAIGHT_FEED;

	return (sc_set_movement_buffer(target, flags)); /* add to movment buffer queue with motion values and flags */
}

/***********************
 *
 * LED control functions
 *
 * *********************
 */
/**
 * @brief  Set the LED current based on target values
 *
 * @param  None
 * @return stat_t Status of the operation (STAT_OK or STAT_ERROR)
 *
 * @note   This function processes target values for LEDs, prepares the LED buffer,
 *         and notifies the LED control task handler.
 * @retval STAT_OK if successful, STAT_ERROR if queue operation failed
 */
stat_t sc_set_led_current(void)
{
    /* Initialize LED buffer with zeros */
    LED_Buf led_buf = {0};

    /* Process each LED channel */
    for (uint8_t axis = 0; axis < TOTAL_NUM_LEDS; axis++)
    {
        /* Initialize flags to -1 (inactive) */
        led_buf.flags[axis] = -1;

        /* Check if this LED has a target value */
        if (cm.gf.target[axis])
        {
            /* Set LED brightness from target value */
            led_buf.brightness_val[axis] = cm.gn.target[axis];

            /* Set LED state to active */
            led_buf.state[axis] = true;

            /* Flag this axis for update */
            led_buf.flags[axis] = axis;
        }
    }

    /* Send LED configuration to the control queue */
    if (osMessageQueuePut(q_ledControlQueueId, &led_buf, 0, 0) != osOK)
    {
        /* Return error if queue operation failed */
        return STAT_ERROR;
    }

    /* Notify LED control task that new data is available */
    osThreadFlagsSet(t_ledContrlThread, 0x01);

    return STAT_OK;
}

/**
 * @brief  turn ON or OFF LED clk.
 *
 * @param  None.
 * @return   led task handler notification status.
 *
 * @note   fill up the LED buffer with appropriate data and notify LED task handler.
 * @retval STAT_OK or STAT_ERROR
 */
stat_t sc_set_led_state(){
	/* update LED buffer with appropriate data buffer abd send notification to the led control task handler */
	LED_Buf led_buf = {0};
	for (uint8_t axis = 0; axis < TOTAL_NUM_LEDS; axis++)
	{
		led_buf.flags[axis] = -1; /* flag remains -1 for un mentioned axis */
		led_buf.brightness_val[axis] = -1;

		if (cm.gf.target[axis])
		{
			led_buf.state[axis] = (cm.gn.target[axis] > 0) ? 1 : 0;
			led_buf.flags[axis] = axis; /* flag returns which axis will effect */

		}
	}

	/*send notification to led control task handler*/
	// Send LED buffer to queue
	if (osMessageQueuePut(q_ledControlQueueId, &led_buf, 0, 0) != osOK)
	{
		//failed to add message to the Queue
		return STAT_ERROR;
	}
    // Notify the LED control task
	osThreadFlagsSet(t_ledContrlThread, 0x01);  // Use 0x01 or another flag as needed

	return STAT_OK;
}

/*
 * *******************
 *  Hb Control Functions
 *
 * *********************
 */
/*
 * Setting the OPAMP gain
 */

stat_t sc_hb_set_gain()
{
	Hb_Buf HB_buffer = {0};
	HB_buffer.command = Hb_SetGain;
	HB_buffer.val = (uint8_t)((cm.gf.value == 1) ? cm.gn.value : Hb_Controller.gain);
	/* notify HB task Handler*/
	/*send notification to led control task handler*/
	// Send LED buffer to queue
	if (osMessageQueuePut(q_hbControlQueueId, &HB_buffer, 0, 0) != osOK)
	{
		//failed to add message to the Queue
		return STAT_ERROR;
	}
    // Notify the LED control task
	osThreadFlagsSet(t_hbControlThread, 0x01);  // Use 0x01 or another flag as needed

	return STAT_OK;
}

stat_t sc_hb_set_current()
{
	Hb_Buf HB_buffer = {0};
	HB_buffer.command = Hb_SetCurrent;
	HB_buffer.val = ((cm.gf.value == 1) ? cm.gn.value : Hb_Controller.excitation_current);
	/* notify HB task Handler*/
	if (osMessageQueuePut(q_hbControlQueueId, &HB_buffer, 0, 0) != osOK)
	{
		//failed to add message to the Queue
		return STAT_ERROR;
	}
    // Notify the LED control task
	osThreadFlagsSet(t_hbControlThread, 0x01);  // Use 0x01 or another flag as needed

	return STAT_OK;
}
stat_t sc_hb_start_calibration()
{
	Hb_Buf HB_buffer = {0};
	HB_buffer.command = Hb_Calib;
	/* notify HB task Handler*/
	if (osMessageQueuePut(q_hbControlQueueId, &HB_buffer, 0, 0) != osOK)
	{
		//failed to add message to the Queue
		return STAT_ERROR;
	}
    // Notify the HB control task
	osThreadFlagsSet(t_hbControlThread, 0x01);  // Use 0x01 or another flag as needed

	return STAT_OK;
}

/*
 * Set absorption commands into bh bufffer ( processed by hb_controlling_task)
 */
stat_t sc_hb_measureAll()
{
	Hb_Buf HB_buffer = {0};;
	HB_buffer.command = Hb_MeasureAll;

	/* notify HB task Handler*/
	if (osMessageQueuePut(q_hbControlQueueId, &HB_buffer, 0, 0) != osOK)
	{
		//failed to add message to the Queue
		return STAT_ERROR;
	}
    // Notify the HB control task
	osThreadFlagsSet(t_hbControlThread, 0x01);  // Use 0x01 or another flag as needed

	return STAT_OK;
}
/*
 * Returns the status of the Hemoglobin controller
 * note : not  using in the code flow
 */
stat_t sc_Hb_get_status()
{
	return HbGetStatus();
}

/*
 * send the status of the Himoglobin controller through log printt
 */
stat_t sc_Hb_send_status()
{
	//TODO: check the flag if ADC data sending data process is going on
	// if ADC data sending is going on then avoid sending HB status
	if(hb_data_send_status_flag == 0){
		char status_data[15] = {0};
		int send_cmd_idx = 0;
		int len = 0;
		Hb_Command status = HbGetStatus();
		//TODO: update send cmd idx
		//send data format "H4 STATUS CMD_IDX CRC \r\n"
		send_cmd_idx = get_send_command_index();
		if(status == Hb_IDLE){
			len = sprintf(status_data, "H4 IDLE %d", send_cmd_idx);
		}
		else if(status == Hb_Intensity_Error){
			len = sprintf(status_data, "H4 INTENSITY ERROR %d", send_cmd_idx);
		}
		else{
			len = sprintf(status_data, "H4 BUSY %d", send_cmd_idx);
		}

		//now calculate crc
		uint8_t crc = sending_data_calculate_crc8(status_data, len);
		len += sprintf(status_data + len, " %d \r\n" ,crc);

		//Store send command
		 storeLastCmd(status_data, len, send_cmd_idx);
		/* put message in the send data queue */
		if(osMessageQueuePut(q_sendDataQueueId, status_data, 0, 0)!= osOK){
			return STAT_MESSAGE_QUEUE_FULL;
		}
		/* notify send data thread */
		__DSB(); // Data Synchronization Barrier
		osThreadFlagsSet(t_sendDataThread, 0x01);
	}
	return STAT_OK;
}

stat_t sc_hb_get_calibration_val()
{
	Hb_Buf HB_buffer;

	HB_buffer.command = Hb_GetCalibVal;

	if(osMessageQueuePut(q_hbControlQueueId, &HB_buffer, 0, 0) != osOK){
		return STAT_MESSAGE_QUEUE_FULL;
	}
	/* Notify the thread Handler */
	osThreadFlagsSet(t_hbControlThread, 0x01);

	return STAT_OK;
}
stat_t sc_hb_get_measurement_val()
{
	Hb_Buf HB_buffer;

	HB_buffer.command = Hb_GetMeasurementVal;
	/*TODO : notify the HB task handler to send the measurement value */
	if(osMessageQueuePut(q_hbControlQueueId, &HB_buffer, 0, 0) != osOK){
		return STAT_MESSAGE_QUEUE_FULL;
	}
	/* Notify HB control task */
	osThreadFlagsSet(t_hbControlThread, 0x01);
	return STAT_OK;
}

/* use only in production to set HB led center */
stat_t sc_hb_led_check_center(){
	Hb_Buf HB_buffer;

	HB_buffer.command = Hb_LedCheckCenter;
	HB_buffer.val = cm.gn.value;
	/*TODO : notify the HB task handler to send the measurement value */
	if(osMessageQueuePut(q_hbControlQueueId, &HB_buffer, 0, 0) != osOK){
		return STAT_MESSAGE_QUEUE_FULL;
	}
	/* Notify HB control task */
	osThreadFlagsSet(t_hbControlThread, 0x01);
	return STAT_OK;
}

stat_t sc_hb_led_off(){
	Hb_Buf HB_buffer;

	HB_buffer.command = Hb_LedCheckCenterOff;
	/*TODO : notify the HB task handler to send the measurement value */
	if(osMessageQueuePut(q_hbControlQueueId, &HB_buffer, 0, 0) != osOK){
		return STAT_MESSAGE_QUEUE_FULL;
	}
	/* Notify HB control task */
	osThreadFlagsSet(t_hbControlThread, 0x01);
	return STAT_OK;
}

stat_t sc_hb_calibration_graph(){

	Hb_Buf HB_buffer;

	HB_buffer.command = Hb_PlotCalibrationGraph;

	if(osMessageQueuePut(q_hbControlQueueId, &HB_buffer, 0, 0) != osOK){
		return STAT_MESSAGE_QUEUE_FULL;
	}
	/* Notify HB control task */
	osThreadFlagsSet(t_hbControlThread, 0x01);
	return STAT_OK;
}

stat_t sc_hb_get_calibration_graph(){

	Hb_Buf HB_buffer;

	HB_buffer.command = Hb_GetCalibrationGraphValues;

	if(osMessageQueuePut(q_hbControlQueueId, &HB_buffer, 0, 0) != osOK){
		return STAT_MESSAGE_QUEUE_FULL;
	}
	/* Notify HB control task */
	osThreadFlagsSet(t_hbControlThread, 0x01);
	return STAT_OK;
}

stat_t sc_hb_get_sensor_value(){

	Hb_Buf HB_buffer;

	HB_buffer.command = Hb_GetSensorValue;

	if(osMessageQueuePut(q_hbControlQueueId, &HB_buffer, 0, 0) != osOK){
		return STAT_MESSAGE_QUEUE_FULL;
	}
	/* Notify HB control task */
	osThreadFlagsSet(t_hbControlThread, 0x01);
	return STAT_OK;
}

stat_t sc_hb_start_sample_calibration(){

	Hb_Buf HB_buffer;

	HB_buffer.command = Hb_calibrate_sensor_values;

	if(osMessageQueuePut(q_hbControlQueueId, &HB_buffer, 0, 0) != osOK){
		return STAT_MESSAGE_QUEUE_FULL;
	}
	/* Notify HB control task */
	osThreadFlagsSet(t_hbControlThread, 0x01);
	return STAT_OK;
}

/********************************************
************ Stepper function ***************
************ *******************************/


/**
 * @brief  start homing process of machine, send notification to Home task.
 *
 * @return         return status if task assign is done successfully or not.
 *
 * @retval return STAT_OK if sucessfully notify the Homing Task
 */

stat_t sc_homing_cycle_start(void)
{
	/*Disable Camera */
	camera_disable();
	send_to_homing_queue(); /* queue will processed and homing scheduled in home position task */
	return STAT_OK;
}

/**
 * @brief  instant command processing, contain few function which need immediate attention.
 * directly called from USB receive (ISR) data call back function. Notify Instant command process task handler if command if of Instant type.
 *
 * @param  contain command string.
 * @return        status of command receive.
 *
 * @note   this function is  called from USB ISR routine, only used to set command which are to be executed.
 * @retval return STAT_OK if command receive is listed below and STAT_ERROR if command receive is not that important is need further parsing.
 */
stat_t Instant_Command_Processing(char* str_command) {
    stat_t status = STAT_ERROR;
    uint8_t command = 0;

    // Pre-scan command
    //char* cmd_m114 = strstr(str_command, "M114");
  //  char* cmd_H4   = strstr(str_command, "H4");
    char* cmd_C1   = strstr(str_command, "C1");
    char* cmd_C2   = strstr(str_command, "C2");
    char* cmd_wrong = strstr(str_command, "WC");
    char* solenoid_on = strstr(str_command, "S1");
    char* solenoid_off = strstr(str_command, "S0");

//    if (cmd_H4) {
//        command = H4_COMMAND;
//        status = STAT_OK;
//    }
    //else
    if (cmd_C1) {
        command = CAMERA_TRIG_ACTIVATE;
        status = STAT_OK;
    }
    else if (cmd_C2) {
        command = CAMERA_TRIG_DEACTIVATE;
        status = STAT_OK;
    }
    else if (cmd_wrong) {
        command = RX_INCORRECT_CMD;
        WCIdx = atoi(&cmd_wrong[3]); // safer with offset check
        __DSB(); //data and task SYNC
        status = STAT_OK;
    }
    else if(solenoid_on){
    	command = SOLENOID_ON;
    	status = STAT_OK;
    }
    else if(solenoid_off){
    	command = SOLENOID_OFF;
    	status = STAT_OK;
    }
//    else if (cmd_m114) {
//        char next = cmd_m114[5];  // character after "M114 "
//
//        switch (next) {
//            case '\r':
//                command = ALL_AXIS;
//                status = STAT_OK;
//                break;
//            case 'X':
//                command = AXIS_X;
//                status = STAT_OK;
//                break;
//            case 'Y':
//                command = AXIS_Y;
//                status = STAT_OK;
//                break;
//            case 'Z':
//                command = AXIS_Z;
//                status = STAT_OK;
//                break;
//            case 'A':
//                command = AXIS_A;
//                status = STAT_OK;
//                break;
//            case 'B':
//                command = AXIS_B;
//                status = STAT_OK;
//                break;
//            case 'C':
//                command = AXIS_C;
//                status = STAT_OK;
//                break;
//            default:
//                status = STAT_ERROR;
//                break;
//        }
//    }

    // Queue and notify task only if command was valid
    if (status == STAT_OK) {
        if (osMessageQueuePut(q_instantCommandQueueId, &command, 0, 0) != osOK) {
            return THREAD_QUEUE_FULL;
        }
        osThreadFlagsSet(t_instantCommandThread, 0x01);
    }

    return status;
}


/**
 * @brief  Stop one specific motor (first flagged) or all motors and update their positions.
 *
 * This function inspects the provided `flag` array to determine whether:
 *   - A specific motor (first with flag=1) should be stopped, or
 *   - All motors should be stopped (if all flags are 0).
 *
 * It uses direct pointers to reduce memory overhead and does not copy any motor data.
 * After stopping, it updates the motor's current position and formats an M18 command
 * string into a global buffer.
 *
 * @param  flag  A pointer to a uint8_t array of size AXES.
 *               - If all values are 0 → stop all motors.
 *               - If any value is 1 → stop only the first motor with flag[i] == 1.
 *
 * @return size_t  Length of the formatted command string stored in `global_string_buf`.
 */
stat_t sc_stop_motor(GCODE_UNIT flag[])
{
    size_t len;
    int i = 0;
    uint32_t cmdIdx = 0;
    char tmpBuff[15] = {0};
    // Step 1: Check for any flagged motor (flag[i] == 1)
    // If found, store its index in `i`
    while (i < AXES && flag[i] == 0) {
        i++;
    }

    if (i < AXES) {
        // Case: A specific motor is flagged
        // ----------------------------------
        // - Access the motor pointer directly
        // - Stop the motor
        // - Update its position
        // - Format the M18 command with axis letter and command index

        TMC5160STEPPER *m = cm.steppers[i];
        stop(m);
        m->Motion.CurrentPos = (GCODE_UNIT)getCurrentPosition(m);
        //command iDx
        cmdIdx = get_send_command_index();
        len = sprintf(tmpBuff, "M18 %c %lu", "XYZABC"[i], cmdIdx);

    } else {
        // Case: No motors are flagged → stop all
        // ---------------------------------------
        // - Loop through all motors
        // - Stop each motor and update position
        // - Format the M18 command with just command index

        TMC5160STEPPER **motors = cm.steppers;
        for (int j = 0; j < AXES; ++j) {
            stop(motors[j]);
            motors[j]->Motion.CurrentPos = (GCODE_UNIT)getCurrentPosition(motors[j]);
        }
        //command iDx
        cmdIdx = get_send_command_index();
        len = sprintf(tmpBuff, "M18 %ld", cmdIdx);
    }

    //calculate CRC and add in the data format
    uint8_t crc = sending_data_calculate_crc8(tmpBuff, len);

    len += sprintf(tmpBuff+len, " %d \r\n", crc);

    //store last command
    storeLastCmd(tmpBuff, len, cmdIdx);

    /* put message in the send data message queue */
    if(osMessageQueuePut(q_sendDataQueueId, tmpBuff, 0, 0) != osOK){
    	return STAT_MESSAGE_QUEUE_FULL;
    }
    /* notify the send data task */
    osThreadFlagsSet(t_sendDataThread, 0x01);

    return STAT_OK;
}

/**********************************************************
 *	send the status of device (used in EMC/EMI tested device)
 **********************************************************/
void jsonifyDeviceStatus(device_status *status, char *buffer, size_t buffer_size)
{
	cJSON *root = cJSON_CreateObject();
	if (!root)
		return;

	cJSON_AddBoolToObject(root, "spectro", status->spectro);
	cJSON_AddBoolToObject(root, "dark_field", status->dark_field);

	cJSON *endstop_array = cJSON_CreateArray();
	for (int i = 0; i < 3; i++)
	{
		cJSON_AddItemToArray(endstop_array, cJSON_CreateBool(status->endstop[i]));
	}
	cJSON_AddItemToObject(root, "endstop", endstop_array);

	char *json_string = cJSON_PrintUnformatted(root); // No extra spaces/newlines
	if (json_string)
	{
		snprintf(buffer, buffer_size, "%s", json_string); // Copy JSON to buffer
		free(json_string);								  // Free allocated memory
	}

	cJSON_Delete(root);
}



/********************************************************************
 * 	device Firmware update via USB interface
 * *****************************************************************/
void sc_update_firmware(void)
{
	magic_variable = MAGIC_NUMBER; // Store magic number in RAM
	delay_us(1);
	NVIC_SystemReset();			   // Perform system reset
}

/******************************************************
 * re-send incorrect received command, identify using send command index.
 * there is a limit to the number of send command storage and can set from the macro defined in the driver config file
 * currently set to only 50 command
 * above the 50 send command index it will return nothing.
 * ****************************************************/

/**
 * @brief Resend a previously stored command that was flagged as incorrect
 *
 * @note Searches the command buffer for the command with index matching IncorrectCmdIDX
 *       and resends it if found.
 */
stat_t sc_resend_incorrect_cmd(uint32_t cmdIdx)
{

    /* Use binary search if buffer is sorted by index */
    int left = 0;
    int right = NUMBER_OF_STORE_CMD - 1;

    /* Check if buffer is sorted by sendIdx */
    if (NUMBER_OF_STORE_CMD > 1 &&
        sendBuffer[0].sendIdx < sendBuffer[NUMBER_OF_STORE_CMD - 1].sendIdx) {

        /* Perform binary search */
        while (left <= right) {
            int mid = left + (right - left) / 2;

            if (sendBuffer[mid].sendIdx == cmdIdx) {
                /* Command found, resend it */
            	sc_resend_cmd_data(sendBuffer[mid].buff);
                return STAT_OK;
            }

            if (sendBuffer[mid].sendIdx < cmdIdx)
                left = mid + 1;
            else
                right = mid - 1;
        }
    } else {
        /* Fall back to linear search if not sorted */
        for (int i = 0; i < NUMBER_OF_STORE_CMD; i++) {
            if (sendBuffer[i].sendIdx == cmdIdx) {
                /* Command found, resend it */
            	sc_resend_cmd_data(sendBuffer[i].buff);
                return STAT_OK;
            }
        }
    }

    return STAT_RESEND_CMD_IDX_NOT_FOUND;
}


stat_t sc_resend_cmd_data(char *data){
	/* Put data in the send data message queue */
	if(osMessageQueuePut(q_sendDataQueueId, data, 0, 0) != osOK){
		return STAT_MESSAGE_QUEUE_FULL;
	}
	/* notify the send data task */
	osThreadFlagsSet(t_sendDataThread, 0x01);

	return STAT_OK;
}

volatile bool pong_received;
device_status h_status;
/* device status function */
/**
 * @brief  send staus of device.
 *
 * @param  param1  None
 * @return        status of function execution either pass or Fail.
 * @note   check the different peripheral connected and report its log to user.
 * @retval STAT_OK or STAT_ERROR.
 */
stat_t sc_send_device_status(){
/*TODO : write the function to get status of different peripheral connected*/
	//send notification to the peripheral status task thread with the data struct
	//this function only work if received command for status check
	//	h_status.dark_field = false;
		h_status.spectro = false;
	    pong_received = false;  // Reset flag before sending

	    HbConnection();
	//	uint16_t id = ADC_readreg(&ADC_1, ID);
	//	if(id != 0xFFFF){
	//      h_status.spectro = true;
	//	}
	//	else{
	//		 h_status.spectro = false;
	//	}

		if(HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_14)){
			h_status.dark_field = true;
		}
		else{
			h_status.dark_field = false;
		}

	//    HAL_UART_Receive_IT(&huart9, rxBuffer, 6);  // Start reception (6 bytes for "pong\r\n")
	//    HAL_UART_Transmit(&huart9, txBuffer, strlen((char *)txBuffer), HAL_MAX_DELAY);  // Send "PING\r\n"
	//
	    size_t len = 0;

	    // Format spectro and dark_field as "1" (true) or "0" (false)
	    char buffer[40] = {0};  // Static buffer (Adjust size as needed)
	    len += snprintf(buffer + len,sizeof(buffer) - len, "Spectro %d DarkField %d \r\n",
	                    h_status.spectro, h_status.dark_field);

	    buffer[sizeof(buffer) - 1] = '\0';
	    sc_notify_data_send_task(buffer, len);
	return STAT_OK;
}

/**
 * @brief  send data to the message Queue of send data thread and also notify send data task handler
 *
 * @param  param1  data to be send
 * @return        status of data add to the Queue and its notify status.
 * @note
 * @retval STAT_OK or STAT_ERROR.
 */

stat_t sc_notify_data_send_task(char *data, uint8_t len){
	uint8_t status = STAT_OK;
	 if (osMessageQueuePut(q_sendDataQueueId, data, 0, 0) != osOK) {
	            status = STAT_ERROR;
	        }
	osThreadFlagsSet(t_sendDataThread, 0x01);
	return status;
}


/* send message and notify the peripheral check thread */
stat_t sc_check_connected_peripheral(GCODE_UNIT flag[]){
	stat_t status = STAT_ERROR;
	Peri_Buf perph_Id = {0};
	//extract the information
	//which type of peripheral is to check
	for(int axis = 0; axis<MAX_AXIS_PARAMETERS; axis++){
		if(flag[axis] == 1){
				switch (axis){
				case AXIS_X:
					perph_Id.periph = PERIPH_XAXIS;
					status =STAT_OK;
				break;
				case AXIS_Y:
					perph_Id.periph = PERIPH_YAXIS;
					status =STAT_OK;
				break;
				case AXIS_Z:
					perph_Id.periph = PERIPH_ZAXIS;
					status =STAT_OK;
				break;
				case AXIS_A:
					perph_Id.periph = PERIPH_LED;
					status =STAT_OK;
				break;
				case AXIS_B:
					perph_Id.periph = PERIPH_ENDSTOP;
					status =STAT_OK;
				break;
				case AXIS_C:
					perph_Id.periph = PERIPH_DARKFIELD;
					status =STAT_OK;
				break;
				case AXIS_U:
				case AXIS_V:
				case AXIS_W:
					status =STAT_ERROR;
					break;
				default :
					status = STAT_ERROR;
				break;
				}
				break; //currently support one check at a time
			}
		}
	if(status != STAT_OK){
		char errorTmp[30] = {0};
		uint8_t crc = 0;
		int len = 0;
		uint32_t cmdIdx = get_send_command_index();
		len = sprintf(errorTmp,"ERROR Peripheral not found %lu",cmdIdx);
		crc = sending_data_calculate_crc8(errorTmp, len);
		len += sprintf(errorTmp+len, " %u \r\n", crc);

		//send to message queue and notify
		sc_notify_data_send_task(errorTmp, len);
	}
		//send message QUeue
	if(osMessageQueuePut(q_peripheralCheckQueueId, &perph_Id, 0, 0) != osOK){
		//debug
		status = STAT_ERROR;
		Error_Handler();
		return status;
	}
	//notify thread
	osThreadFlagsSet(t_peripheralCheckThread, 0x01);
	return status;
	}

/*  check peripheral and return its status */
void sc_process_peripehral(Peri_Buf id){
	stat_t status = STAT_OK;
	char tmpBuff[30] = {0};
	int len = 0;
	switch (id.periph){
	case PERIPH_LED:
		// check connected LED
		status = sc_check_led();
		break;
	case PERIPH_HB:
		status = sc_check_hb_borad();
		break;
	case	PERIPH_ENDSTOP:
		break;
	case	PERIPH_XAXIS: case PERIPH_YAXIS: case	PERIPH_ZAXIS:
		//read motor
		status = sc_motor_check(id);
		break;
	case	PERIPH_DARKFIELD:
		status = sc_darkfield_check();
		break;
	default:
		status = STAT_UNKNOWN_PERIPHERAL;
	}

	uint32_t cmdIdx = get_send_command_index();
	if(status != STAT_OK){
	//send log report

		len = 	sprintf(tmpBuff, "ERROR peripheral error %u %lu", id.periph, cmdIdx);

	}else{
		//send log report
		len = 	sprintf(tmpBuff, "Peripheral connected %u %lu", id.periph, cmdIdx);
	}
	uint8_t crc = sending_data_calculate_crc8(tmpBuff, len);
	len += sprintf(tmpBuff+len, " %ul \r\n", crc);
	sc_notify_data_send_task(tmpBuff, len);

}

stat_t sc_check_led(){
	/* check all the led if they are working */
	//TODO : find a way to check if LED actually ON
	return STAT_OK;
}

stat_t sc_check_hb_borad(){
	//read ID
	return ADC_readID();
}

stat_t sc_motor_check(Peri_Buf id){
	switch (id.periph){
	case PERIPH_XAXIS:
		/*write data to a regiter and read back*/

		break;
	case PERIPH_YAXIS:
		break;
	case PERIPH_ZAXIS:
		break;
	default :
		return STAT_UNKNOWN_PERIPHERAL;
	}

	return STAT_OK;
}

stat_t sc_darkfield_check(){
	//send data to dark field ping
	// in response will get pong
	unsigned char tmp[] = "ping \r\n";
	unsigned char rxdata[7] = {0};
	HAL_UART_Transmit(DARKFIELD_UART_HANDLERPtr,tmp, 7, 100);
	HAL_UART_Receive(DARKFIELD_UART_HANDLERPtr,rxdata, 7, HAL_MAX_DELAY);

	if(strncmp((const char *)rxdata, "pong", 4) == 0){
		return STAT_OK;
	}

	return STAT_ERROR;
}

/* invidual axis */
stat_t sc_get_indi_axis_position(GCODE_UNIT target[], GCODE_UNIT flag[]){
	stat_t status = STAT_ERROR;
	for(int axis = 0; axis < MAX_AXIS_PARAMETERS; axis++){
		if(flag[axis] == 1){
			status = sc_get_axis_position(axis);
			break;
		}
	}

	return status;
}

/*send camera response*/
stat_t sc_send_camera_command_reply(uint8_t type){
	uint8_t len = 0;
	uint8_t crc = 0;
	stat_t status = STAT_OK;
	uint32_t cmdIdx;
	char reply[15] = {0};
	cmdIdx = get_send_command_index();
	sc_notify_data_send_task(reply, len);
	if(type == CAMERA_TRIG_ACTIVATE){
		//received C1 "C1 CMD_IDX CRC \r\n"
		len = sprintf(reply, "C1 %lu", cmdIdx);
		crc = sending_data_calculate_crc8(reply, len);
		len += sprintf(reply + len, " %u \r\n", crc);
	}else{
		//received C2
		len = sprintf(reply, "C2 %lu", cmdIdx);
		crc = sending_data_calculate_crc8(reply, len);
		len += sprintf(reply + len, " %u \r\n", crc);
	}
	//send message and notification to send data thread handler
	status = sc_notify_data_send_task(reply, len);
	return status;
}

stat_t solenoid_on(){

	HAL_GPIO_WritePin(HBRIDGE_IN_1_Port, HBRIDGE_IN_1_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(HBRIDGE_IN_2_Port, HBRIDGE_IN_2_Pin, GPIO_PIN_RESET);

	return STAT_OK;
}

stat_t solenoid_off(){

	HAL_GPIO_WritePin(HBRIDGE_IN_1_Port, HBRIDGE_IN_1_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(HBRIDGE_IN_2_Port, HBRIDGE_IN_2_Pin, GPIO_PIN_SET);

	return STAT_OK;
}
