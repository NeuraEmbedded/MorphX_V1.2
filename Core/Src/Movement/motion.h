/*
 * movement.h
 *
 *  Created on: 14-Jul-2023
 *      Author: Ajith Pinninti
 */

#ifndef SRC_MOVEMENT_MOTION_H_
#define SRC_MOVEMENT_MOTION_H_


#include "Driver_Config.h"
#include "Motion_Parameters_Config.h"
#include <system_controller.h>
#include "FreeRTOS.h"
#include "queue.h"

/************ movement Data structures **************/
typedef struct __attribute__((aligned(8))){/* to create buffer of movements */
	cmDistanceMode distancemode;
	GCODE_UNIT feedrate; // in mm
	GCODE_UNIT target[MAX_SIMUL_AXIS]; // in Driver_config.h configuartion file
}MvBuf;



/*
 * Contains the movement information of user commands
 * mv - Contains distance mode, feedrate and target position
 * flags - It'll be  initalize with -1 and stores the axes which needs to move
 *
 * e.g
 * flags[0] contains 1 means Y axis needs to move and it's corresponding target sill be in mv.target[0]
 * if no other motion is there flags[1] and others will contains -1.
 */
typedef struct __attribute__((aligned(8))){
	MvBuf mv;
	int32_t flags[MAX_SIMUL_AXIS]; /* index indicate index of the target
	 	 	 	 	 	 	 	 value indicate axis of the target*/
}MovBuf;

typedef struct{

	uint32_t homing_axis_num;
	GCODE_UNIT feedrate;
}HomeBuf;

/* axis position struct */
typedef struct{
	uint8_t axis;
	uint8_t flag;
}AxisPos_Buf;

/* send data struct */
typedef struct{
	char data[2000];
	uint8_t size;
}Send_Buf;




stat_t init_Movmentbuffer(); /* Initializing the queue */

/*
 * Move the motor based on the MovBuf structure using canonical machine
 */

uint8_t  DriverMotors(MovBuf buf);

/************************ Homing *******************/
stat_t init_homing_queue();/* initializing the homing queue */

stat_t send_to_homing_queue();/* adding movement to to home buffer */


#endif /* SRC_MOVEMENT_MOTION_H_ */
