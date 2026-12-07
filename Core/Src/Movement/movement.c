/*
 * movement.c
 *
 *  Created on: 14-Jul-2023
 *      Author: Ajith Pinninti
 */


#include <system_controller.h>
#include "main.h"
#include "motion.h"
//#include "FreeRTOS.h"
#include "TMCStepper.h"
#include "util.h"

/*
 * Move the motor based on the MovBuf structure
 *
 * It'll use the canonical machine t
 */

uint8_t  DriverMotors(MovBuf movbuf){
	uint32_t total_motors = num_of_pos(movbuf.flags,MAX_SIMUL_AXIS);
	uint32_t stuck_int = 0;
	AxisPos_Buf axis_pos = {0};
	if(total_motors==0)
		return false;
		  /* Suspend axis position send task */
	   osThreadSuspend(t_axisPositionThread);
	for(uint8_t iter=0 ; iter<total_motors ; iter++){
		if(movbuf.flags[iter] == 1){
			stuck_int = 1;
		}
		else if(movbuf.flags[iter] == 2){
			stuck_int = 2;
		}
		uint8_t stat = driveMotor(cm.steppers[movbuf.flags[iter]],movbuf.mv.target[movbuf.flags[iter]],movbuf.mv.feedrate, movbuf.mv.distancemode);

		if(stat != STAT_OK){
			 return STAT_ERROR;
		 }
		/* also copy the axis info for axis pos task*/
				axis_pos.axis =cm.steppers[movbuf.flags[iter]]->init.Axis;
				axis_pos.flag = 1;
	}

#if (SEND_CUR_AXIS_POSITION == 1)
	osThreadResume(t_axisPositionThread);
	/* put message queue for send axis position task */
	if(osMessageQueuePut(q_axisPositionQueueId, &axis_pos, 0, 0) != osOK){
		return STAT_MESSAGE_QUEUE_FULL;
	}

	// before sending Notification to the thread ensure proper data Synchronization
	//major issue can be related to task Synchronization
	__DSB(); // Data Synchronization Barrier, helps in maintaining task synchronization

	/* Notify the send axis position thread */
	osThreadFlagsSet(t_axisPositionThread, 0x01);
#endif
	return STAT_OK;

}



