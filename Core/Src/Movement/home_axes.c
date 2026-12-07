/*
 * home_axes.c
 *
 *  Created on: Jul 27, 2023
 *      Author: Ajith Pinninti
 */
#include "motion.h"


stat_t send_to_homing_queue(void) {
	HomeBuf homebuf = {0};
	uint8_t all_axes_flag = 1;
	// Selective axis homing
	for (uint32_t axis = 0; axis < MAX_MOTOR_DRIVERS; axis++) {
		if (cm.steppers[axis] == NULL)
			continue;

		if (cm.gf.target[axis]) {
			all_axes_flag = 0;

			homebuf.homing_axis_num = axis;
			homebuf.feedrate = (axis != AXIS_Z) ? (HOMING_SPEED_FACTOR_XY * HOMING_SPEED_XY) : (HOMING_SPEED_Z * HOMING_SPEED_FACTOR_Z);


			if (osMessageQueueGetSpace(q_homePositionQueueId) > 0) {
				osMessageQueuePut(q_homePositionQueueId, &homebuf, 0, 0);
			}
		}
	}

	// All axes homing
    if (all_axes_flag) {
        for (uint32_t axis = 0; axis < MAX_MOTOR_DRIVERS; axis++) {
            homebuf.homing_axis_num = axis;
            homebuf.feedrate = (axis != AXIS_Z) ? (HOMING_SPEED_FACTOR_XY * HOMING_SPEED_XY) : (HOMING_SPEED_Z * HOMING_SPEED_FACTOR_Z);

            osMessageQueuePut(q_homePositionQueueId, &homebuf, 0, 0);
        }
    }

    // Notify homing task
    osThreadFlagsSet(t_homingThread, 0x01);  // Assuming thread is waiting on flag 1

    return STAT_OK;
}




