#ifndef MOTION_PARAMETERS_CONFIG_H
#define MOTION_PARAMETERS_CONFIG_H

/* Motor driver parameters */



#define AXESPOS {AXIS_X, AXIS_Y, AXIS_Z, AXIS_U, AXIS_V, AXIS_W, AXIS_A, AXIS_B } /* axis postion will refer motor number */

#define MICROSTEPS				{256, 256, 256, 256, 256, 256, 256, 256}
#define RUN_CURRENT				{60, 80, 50, 40, 30, 50, 50, 50}				 // 30- 30% of 2A, in percentage for 2A @ ( configured as 2A in the GLOBALSCALER )
#define HOLD_CURRENT			{20, 20, 30, 30, 30, 30, 30, 30 }				// in percentage for 2A  @ it should be less than RUN_CURRENT

/* Homing speed and its factor, factor is used to Multiply with Homing speed */
#define HOMING_SPEED_FACTOR_XY 2
#define HOMING_SPEED_XY 128000

#define HOMING_SPEED_FACTOR_Z 5
#define HOMING_SPEED_Z 12800


/* Steps per millimeters
 * @ Set this based on micro stepping you are given
 */

#define STEPS_PER_MILLIMITERS		{25600, 25600, 128000,  1040,  1600,  1*256*400,  1*256*400,  1*256*400 }

/* Setting accelerations ( Axis Wise) in mm*/

#define ACCELERATIONS 			{300, 240, 50, 50, 10, 10, 10, 10 }

/*Setting minimum and Maximum ( Axis Wise ) in mm*/

#define MINPOS 				{0, 0, 0, 0, 0, 0, 0, 0 }

//#define MAXPOS 			{75, 75, 3, 300, 10, 200, 20, 10 } /* maximum position is in mm */
#define MAXPOS 				{1920000, 1920000, 384000, 1040*500, 224000, 12400*200, 12400*20, 12400*10 } /* in steps */

//Homing Parameter
#define BACKOFF_DISTANCE 2 //in mm


#endif
