#ifndef __SYSTEM_CONTROLLER_H_
#define __SYSTEM_CONTROLLER_H_

//#include "main.h"
//#include <Motion_Parameters_Config.h>
#include "Driver_Config.h"
#include "config.h"
#include "TMC5160.h"
#include "LED_Driver.h"

/* Defines, Macros, and  Assorted Parameters */

#define MODEL 	(GCodeState_t *)&cm.gm		// absolute pointer from canonical machine gm model
#define PLANNER (GCodeState_t *)&bf->gm		// relative to buffer *bf is currently pointing to
//#define RUNTIME (GCodeState_t *)&mr.gm		// absolute pointer from runtime mm struct
#define ACTIVE_MODEL cm.am					// active model pointer is maintained by state management

#define JOGGING_START_VELOCITY ((float)10.0)
#define DISABLE_SOFT_LIMIT (-1000000)

#define JERK_MULTIPLIER         ((float)1000000)



/*****************************************************************************
 * GCODE MODEL - The following GCodeModel/GCodeInput structs are used:
 *
 * - gm is the core Gcode model state. It keeps the internal gcode state model in
 *	 normalized, canonical form. All values are unit converted (to mm) and in the
 *	 machine coordinate system (absolute coordinate system). Gm is owned by the
 *	 canonical machine layer and should be accessed only through sc_ routines.
 *
 *	 The gm core struct is copied and passed as context to the runtime where it is
 *	 used for planning, replanning, and reporting.
 *
 * - gmx is the extended gcode model variables that are only used by the canonical
 *	 machine and do not need to be passed further down.
 *
 * - gn is used by the gcode interpreter and is re-initialized for each
 *   gcode block.It accepts data in the new gcode block in the formats
 *	 present in the block (pre-normalized forms). During initialization
 *	 some state elements are necessarily restored from gm.
 *
 * - gf is used by the gcode parser interpreter to hold flags for any data
 *	 that has changed in gn during the parse. cm.gf.target[] values are also used
 *	 by the canonical machine during set_target().
 *
 * - cfg (config struct in config.h) is also used heavily and contains some
 *	 values that might be considered to be Gcode model values. The distinction
 *	 is that all values in the config are persisted and restored, whereas the
 *	 gm structs are transient. So cfg has the G54 - G59 offsets, but gm has the
 *	 G92 offsets. cfg has the power-on / reset gcode default values, but gm has
 *	 the operating state for the values (which may have changed).
 */

typedef struct GCodeState {				// Gcode model state - used by model, planning and runtime
	uint32_t linenum;					// Gcode block line number
	uint8_t motion_mode;				// Group1: G0, G1, G2, G3, G38.2, G80, G81,
										// G82, G83 G84, G85, G86, G87, G88, G89
	float target[AXES]; 				// XYZABC where the move should go
	float work_offset[AXES];			// offset from the work coordinate system (for reporting only)

	float move_time;					// optimal time for move given axis constraints
	float minimum_time;					// minimum time possible for move given axis constraints
	float feed_rate; 					// F - normalized to millimeters/minute or in inverse time mode


	uint8_t distance_mode;				// G91   0=use absolute coords(G90), 1=incremental movement
	uint8_t arc_distance_mode;			// G91.1   0=use absolute coords(G90), 1=incremental movement

} GCodeState_t;

typedef struct GCodeStateExtended {		// Gcode dynamic state extensions - used by model and arcs
	uint16_t magic_start;				// magic number to test memory integrity
	uint8_t next_action;				// handles G modal group 1 moves & non-modals
	uint8_t program_flow;				// used only by the gcode_parser

	float position[AXES];				// XYZABC model position (Note: not used in gn or gf)
	float origin_offset[AXES];			// XYZABC G92 offsets (Note: not used in gn or gf)
	float g28_position[AXES];			// XYZABC stored machine position for G28
	float g30_position[AXES];			// XYZABC stored machine position for G30

	bool is_moving[AXES];
	/********** For debugging purposes ***********/
	uint32_t current_pos[AXES];
	uint32_t target_pos[AXES];
	//DRV_STATUS_Register drv_status[AXES];
	//GSTAT_Register gstat[AXES];
	/************************************************/
	float feed_rate_override_factor;	// 1.0000 x F feed rate. Go up or down from there
	float traverse_override_factor;		// 1.0000 x traverse rate. Go down from there
	uint8_t	feed_rate_override_enable;	// TRUE = overrides enabled (M48), F=(M49)
	uint8_t	traverse_override_enable;	// TRUE = traverse override enabled
	uint8_t l_word;						// L word - used by G10s

	uint8_t origin_offset_enable;		// G92 offsets enabled/disabled.  0=disabled, 1=enabled
	uint8_t block_delete_switch;		// set true to enable block deletes (true is default)

	float spindle_override_factor;		// 1.0000 x S spindle speed. Go up or down from there
	uint8_t	spindle_override_enable;	// TRUE = override enabled

// unimplemented gcode parameters
//	float cutter_radius;				// D - cutter radius compensation (0 is off)
//	float cutter_length;				// H - cutter length compensation (0 is off)

	uint16_t magic_end;

} GCodeStateX_t;


typedef struct GCodeInput {				// Gcode model inputs - meaning depends on context
	uint16_t next_action;				// handles G modal group 1 moves & non-modals
	uint8_t motion_mode;				// Group1: G0, G1, G2, G3, G38.2, G80, G81,
										// G82, G83 G84, G85, G86, G87, G88, G89
	uint8_t distance_mode;				// G91   0=use absolute coords(G90), 1=incremental movement

	//float target[MAX_AXIS_PARAMETERS]; 				// XYZABC where the move should go
	GCODE_UNIT target[MAX_AXIS_PARAMETERS];
	GCODE_UNIT feed_rate; 					// F - normalized to millimeters/minute
	GCODE_UNIT feed_rate_override_factor;	// 1.0000 x F feed rate. Go up or down from there
	GCODE_UNIT traverse_override_factor;		// 1.0000 x traverse rate. Go down from there
	uint8_t selection;					// selection parameter for some commands (like maximum and minimum)
	uint8_t feed_rate_mode;				// See cmFeedRateMode for setting

	float  value;						// for 'N' parameter
	int32_t idle_value;					// for 'I' Parameter
} GCodeInput_t;

/*****************************************************************************
 * CANONICAL MACHINE STRUCTURES
 */

typedef struct cmAxis {
	uint8_t axis_mode;					// see tgAxisMode in gcode.h
	float feedrate_max;					// max velocity in mm/min or deg/min
	float velocity_max;					// max velocity in mm/min or deg/min
	float travel_max;					// max work envelope for soft limits
	float travel_min;					// min work envelope for soft limits
	float jerk_max;						// max jerk (Jm) in mm/min^3 divided by 1 million
	float jerk_homing;					// homing jerk (Jh) in mm/min^3 divided by 1 million
	float recip_jerk;					// stored reciprocal of current jerk value - has the million in it
	float junction_dev;					// aka cornering delta
	float radius;						// radius in mm for rotary axis modes
	float search_velocity;				// homing search velocity
	float latch_velocity;				// homing latch velocity
	float latch_backoff;				// backoff from switches prior to homing latch movement
	float zero_backoff;					// backoff from switches for machine zero
} cfgAxis_t;

typedef struct cmSingleton {			// struct to manage cm globals and cycles
	magic_t magic_start;				// magic number to test memory integrity

	/**** Config variables (PUBLIC) ****/

	//Motor pointers
	TMC5160STEPPER* steppers[AXES];
	LED_Handle LEDs[TOTAL_NUM_LEDS]; //	// LED Controllers

	// system group settings
	float junction_acceleration;		// centripetal acceleration max for cornering
	float chordal_tolerance;			// arc chordal accuracy setting in mm
	uint8_t soft_limit_enable;

	// hidden system settings
	float min_segment_len;				// line drawing resolution in mm
	float arc_segment_len;				// arc drawing resolution in mm
	float estd_segment_usec;			// approximate segment time in microseconds

	// gcode power-on default settings - defaults are not the same as the gm state
	uint8_t coord_system;				// G10 active coordinate system default
	uint8_t select_plane;				// G17,G18,G19 reset default
	uint8_t units_mode;					// G20,G21 reset default
	uint8_t path_control;				// G61,G61.1,G64 reset default
	uint8_t distance_mode;				// G90,G91 reset default

	// coordinate systems and offsets
	float offset[COORDS+1][AXES];		// persistent coordinate offsets: absolute (G53) + G54,G55,G56,G57,G58,G59

	// settings for axes X,Y,Z,A B,C

	cfgAxis_t a[AXES];
	/**** Runtime variables (PRIVATE) ****/

	uint8_t combined_state;				// stat: combination of states for display purposes
	uint8_t machine_state;				// macs: machine/cycle/motion is the actual machine state
	uint8_t cycle_state;				// cycs
	uint8_t motion_state;				// momo
	uint8_t hold_state;					// hold: feedhold sub-state machine
	uint8_t homing_state;				// home: homing cycle sub-state machine
	uint8_t buffer_drain_state;			// M400: buffer drain state
	uint8_t homed[AXES];				// individual axis homing flags

	uint8_t probe_state;				// 1==success, 0==failed
	float probe_results[AXES];			// probing results

	uint8_t	g28_flag;					// true = complete a G28 move
	uint8_t	g30_flag;					// true = complete a G30 move
	uint8_t deferred_write_flag;		// G10 data has changed (e.g. offsets) - flag to persist them
	uint8_t feedhold_requested;			// feedhold character has been received
	uint8_t queue_flush_requested;		// queue flush character has been received
	uint8_t cycle_start_requested;		// cycle start character has been received (flag to end feedhold)
	float jogging_dest;					// jogging direction as a relative move from current position
	struct GCodeState *am;				// active Gcode model is maintained by state management

	/**** Model states ****/
	GCodeState_t  gm;					// core gcode model state
	GCodeStateX_t gmx;					// extended gcode model state
	GCodeInput_t  gn;					// gcode input values - transient
	GCodeInput_t  gf;					// gcode input flags - transient

	magic_t magic_end;
} cmSingleton_t;


/*Store last command struct*/
typedef struct{
	char buff[SEND_CMD_BUFF];
	int sendIdx;
}sendCmd_t;

/* device status sytructure*/
typedef struct{
	bool spectro;
	bool dark_field;
	bool endstop[3];

}device_status;


/**** Externs - See canonical_machine.c for allocation ****/

extern cmSingleton_t cm; // canonical machine controller singleton




//extern camera_t camera;
/*****************************************************************************
 * MACHINE STATE MODEL
 *
 * The following main variables track canonical machine state and state transitions.
 *		- cm.machine_state	- overall state of machine and program execution
 *		- cm.cycle_state	- what cycle the machine is executing (or none)
 *		- cm.motion_state	- state of movement
 */
/*	Allowed states and combined states
 *
 *	MACHINE STATE		CYCLE STATE		MOTION_STATE		COMBINED_STATE (FYI)
 *	-------------		------------	-------------		--------------------
 *	MACHINE_UNINIT		na				na					(U)
 *	MACHINE_READY		CYCLE_OFF		MOTION_STOP			(ROS) RESET-OFF-STOP
 *	MACHINE_PROG_STOP	CYCLE_OFF		MOTION_STOP			(SOS) STOP-OFF-STOP
 *	MACHINE_PROG_END	CYCLE_OFF		MOTION_STOP			(EOS) END-OFF-STOP
 *
 *	MACHINE_CYCLE		CYCLE_STARTED	MOTION_STOP			(CSS) CYCLE-START-STOP
 *	MACHINE_CYCLE		CYCLE_STARTED	MOTION_RUN			(CSR) CYCLE-START-RUN
 *	MACHINE_CYCLE		CYCLE_STARTED	MOTION_HOLD			(CSH) CYCLE-START-HOLD
 *	MACHINE_CYCLE		CYCLE_STARTED	MOTION_END_HOLD		(CSE) CYCLE-START-END_HOLD
 *
 *	MACHINE_CYCLE		CYCLE_HOMING	MOTION_STOP			(CHS) CYCLE-HOMING-STOP
 *	MACHINE_CYCLE		CYCLE_HOMING	MOTION_RUN			(CHR) CYCLE-HOMING-RUN
 *	MACHINE_CYCLE		CYCLE_HOMING	MOTION_HOLD			(CHH) CYCLE-HOMING-HOLD
 *	MACHINE_CYCLE		CYCLE_HOMING	MOTION_END_HOLD		(CHE) CYCLE-HOMING-END_HOLD
 */
// *** Note: check config printout strings align with all the state variables

// ### LAYER 8 CRITICAL REGION ###
// ### DO NOT CHANGE THESE ENUMERATIONS WITHOUT COMMUNITY INPUT ###
enum cmCombinedState {				// check alignment with messages in config.c / msg_stat strings
	COMBINED_INITIALIZING = 0,		// [0] machine is initializing
	COMBINED_READY,					// [1] machine is ready for use. Also used to force STOP state for null moves
	COMBINED_ALARM,					// [2] machine in soft alarm state
	COMBINED_PROGRAM_STOP,			// [3] program stop or no more blocks
	COMBINED_PROGRAM_END,			// [4] program end
	COMBINED_RUN,					// [5] motion is running
	COMBINED_HOLD,					// [6] motion is holding
	COMBINED_PROBE,					// [7] probe cycle active
	COMBINED_CYCLE,					// [8] machine is running (cycling)
	COMBINED_HOMING,				// [9] homing is treated as a cycle
	COMBINED_JOG,					// [10] jogging is treated as a cycle
	COMBINED_SHUTDOWN,				// [11] machine in hard alarm state (shutdown)
};
//### END CRITICAL REGION ###

enum cmMachineState {
	MACHINE_INITIALIZING = 0,		// machine is initializing
	MACHINE_READY,					// machine is ready for use
	MACHINE_ALARM,					// machine in soft alarm state
	MACHINE_PROGRAM_STOP,			// program stop or no more blocks
	MACHINE_PROGRAM_END,			// program end
	MACHINE_CYCLE,					// machine is running (cycling)
	MACHINE_SHUTDOWN,				// machine in hard alarm state (shutdown)
};

enum cmCycleState {
	CYCLE_OFF = 0,					// machine is idle
	CYCLE_MACHINING,				// in normal machining cycle
	CYCLE_PROBE,					// in probe cycle
	CYCLE_HOMING,					// homing is treated as a specialized cycle
	CYCLE_JOG						// jogging is treated as a specialized cycle
};

enum cmMotionState {
	MOTION_STOP = 0,				// motion has stopped
	MOTION_RUN,						// machine is in motion
	MOTION_HOLD						// feedhold in progress
};

enum cmFeedholdState {				// feedhold_state machine
	FEEDHOLD_OFF = 0,				// no feedhold in effect
	FEEDHOLD_SYNC, 					// start hold - sync to latest aline segment
	FEEDHOLD_PLAN, 					// replan blocks for feedhold
	FEEDHOLD_DECEL,					// decelerate to hold point
	FEEDHOLD_HOLD,					// holding
	FEEDHOLD_END_HOLD				// end hold (transient state to OFF)
};

typedef enum {				        // buffers drain state machine
    DRAIN_OFF = 0,				    // no buffers drain in effect
    DRAIN_REQUESTED,                // drain has not completed yet
} cmBuffersDrainState;

enum cmHomingState {				// applies to cm.homing_state
	HOMING_NOT_HOMED = 0,			// machine is not homed (0=false)
	HOMING_HOMED = 1,				// machine is homed (1=true)
	HOMING_WAITING					// machine waiting to be homed
};

enum cmProbeState {					// applies to cm.probe_state
	PROBE_FAILED = 0,				// probe reached endpoint without triggering
	PROBE_SUCCEEDED = 1,			// probe was triggered, cm.probe_results has position
	PROBE_WAITING					// probe is waiting to be started
};

/* The difference between NextAction and MotionMode is that NextAction is
 * used by the current block, and may carry non-modal commands, whereas
 * MotionMode persists across blocks (as G modal group 1)
 */

enum cmNextAction {						// these are in order to optimized CASE statement
	NEXT_ACTION_DEFAULT = 0,			// Must be zero (invokes motion modes)
	NEXT_ACTION_SEARCH_HOME,			// G28.2 homing cycle
	NEXT_ACTION_SET_ABSOLUTE_ORIGIN,	// G28.3 origin set
	NEXT_ACTION_HOMING_NO_SET,			// G28.4 homing cycle with no coordinate setting
	NEXT_ACTION_SET_G28_POSITION,		// G28.1 set position in abs coordinates
	NEXT_ACTION_GOTO_G28_POSITION,		// G28 go to machine position
	NEXT_ACTION_SET_G30_POSITION,		// G30.1
	NEXT_ACTION_GOTO_G30_POSITION,		// G30
	NEXT_ACTION_SET_COORD_DATA,			// G10
	NEXT_ACTION_SET_ORIGIN_OFFSETS,		// G92
	NEXT_ACTION_RESET_ORIGIN_OFFSETS,	// G92.1
	NEXT_ACTION_SUSPEND_ORIGIN_OFFSETS,	// G92.2
	NEXT_ACTION_RESUME_ORIGIN_OFFSETS,	// G92.3
	NEXT_ACTION_DWELL,					// G4
	NEXT_ACTION_STRAIGHT_PROBE,			// G38.2
	NEXT_ACTION_SET_STEPS_PER_MM,		// M92
	NEXT_ACTION_GET_POSITION,			// M114
	NEXT_ACTION_GET_FIRMWARE,			// M115
	NEXT_ACTION_SET_MIN_MAX_POS,		// M208
	NEXT_ACTION_SET_AMAX,				// M201.0 or M201
	NEXT_ACTION_SET_DMAX,				// M201.1
	NEXT_ACTION_SET_A1,					// M201.2
	NEXT_ACTION_SET_D1,					// M201.3
	NEXT_ACTION_WAIT_FOR_COMPLETION,		// M400
	NEXT_ACTION_REVERSE_SHAFT,			//M569
	NEXT_ACTION_REVERSE_HOME,			// M569.1
	NEXT_ACTION_GET_MOVEMENT,
	NEXT_ACTION_SET_MOTOR_CURRENT,		//M906

	/* LED Control ACTIONS */
	NEXT_ACTION_SET_LED_CURRENT, // L1
	NEXT_ACTION_SET_LED_STATE, //L2

	/* Hb Control Action */
	NEXT_ACTION_SET_GAIN,
	NEXT_ACTION_SET_HB_CURRENT,
	NEXT_ACTION_START_CALIBRATION,
	NEXT_ACTION_MEASURE_ALL,
	NEXT_ACTION_GET_STATUS,
	NEXT_ACTION_GET_CALIBRATION_VAL,
	NEXT_ACTION_GET_MEASUREMENT_VAL,
	NEXT_ACTION_CHECK_HB_LED_CENTER_ON, /* check HB led center, turn on led */
	NEXT_ACTION_CHECK_HB_LED_CENTER_OFF, /* off led */
	NEXT_ACTION_CHECK_HB_LED_INTENSITY_GRAPH,
	NEXT_ACTION_GET_HB_LED_INTENSITY_GRAPH_VALUES,
	NEXT_ACTION_GET_HB_SENSOR_VALUE,
	NEXT_ACTION_CALIBRATE_SAMPLE_VALUES,

	NEXT_ACTION_SEND_DEVICE_STATUS,
	NEXT_ACTION_FIRMWARE_UPDATE,
	NEXT_ACTION_CHECK_PERIPHERAL, //peripheral checks M211 followed by PERIPHERAL_TYPE
	NEXT_ACTION_STOP_MOTOR
};

enum cmMotionMode {						// G Modal Group 1
	MOTION_MODE_STRAIGHT_TRAVERSE=0,	// G0 - straight traverse
	MOTION_MODE_STRAIGHT_FEED,			// G1 - straight feed
	MOTION_MODE_CW_ARC,					// G2 - clockwise arc feed
	MOTION_MODE_CCW_ARC,				// G3 - counter-clockwise arc feed
	MOTION_MODE_CANCEL_MOTION_MODE,		// G80
	MOTION_MODE_STRAIGHT_PROBE,			// G38.2
	MOTION_MODE_CANNED_CYCLE_81,		// G81 - drilling
	MOTION_MODE_CANNED_CYCLE_82,		// G82 - drilling with dwell
	MOTION_MODE_CANNED_CYCLE_83,		// G83 - peck drilling
	MOTION_MODE_CANNED_CYCLE_84,		// G84 - right hand tapping
	MOTION_MODE_CANNED_CYCLE_85,		// G85 - boring, no dwell, feed out
	MOTION_MODE_CANNED_CYCLE_86,		// G86 - boring, spindle stop, rapid out
	MOTION_MODE_CANNED_CYCLE_87,		// G87 - back boring
	MOTION_MODE_CANNED_CYCLE_88,		// G88 - boring, spindle stop, manual out
	MOTION_MODE_CANNED_CYCLE_89			// G89 - boring, dwell, feed out
};

enum cmModalGroup {						// Used for detecting gcode errors. See NIST section 3.4
	MODAL_GROUP_G0 = 0, 				// {G10,G28,G28.1,G92} 	non-modal axis commands (note 1)
	MODAL_GROUP_G1,						// {G0,G1,G2,G3,G80}	motion
	MODAL_GROUP_G2,						// {G17,G18,G19}		plane selection
	MODAL_GROUP_G3,						// {G90,G91}			distance mode
	MODAL_GROUP_G5,						// {G93,G94}			feed rate mode
	MODAL_GROUP_G6,						// {G20,G21}			units
	MODAL_GROUP_G7,						// {G40,G41,G42}		cutter radius compensation
	MODAL_GROUP_G8,						// {G43,G49}			tool length offset
	MODAL_GROUP_G9,						// {G98,G99}			return mode in canned cycles
	MODAL_GROUP_G12,					// {G54,G55,G56,G57,G58,G59} coordinate system selection
	MODAL_GROUP_G13,					// {G61,G61.1,G64}		path control mode
	MODAL_GROUP_M4,						// {M0,M1,M2,M30,M60}	stopping
	MODAL_GROUP_M6,						// {M6}					tool change
	MODAL_GROUP_M7,						// {M3,M4,M5}			spindle turning
	MODAL_GROUP_M8,						// {M7,M8,M9}			coolant (M7 & M8 may be active together)
	MODAL_GROUP_M9,						// {M48,M49}			speed/feed override switches
	MODAL_GROUP_M18						//{M18, M84}	 Used to Stop Stepper Motor

};
#define MODAL_GROUP_COUNT (MODAL_GROUP_M9+1)
// Note 1: Our G0 omits G4,G30,G53,G92.1,G92.2,G92.3 as these have no axis components to error check

enum cmCanonicalPlane {				// canonical plane - translates to:
									// 		axis_0	axis_1	axis_2
	CANON_PLANE_XY = 0,				// G17    X		  Y		  Z
	CANON_PLANE_XZ,					// G18    X		  Z		  Y
	CANON_PLANE_YZ					// G19	  Y		  Z		  X
};

enum cmUnitsMode {
	INCHES = 0,						// G20
	MILLIMETERS,					// G21
	DEGREES							// ABC axes (this value used for displays only)
};

enum cmCoordSystem {
	ABSOLUTE_COORDS = 0,			// machine coordinate system
	G54,							// G54 coordinate system
	G55,							// G55 coordinate system
	G56,							// G56 coordinate system
	G57,							// G57 coordinate system
	G58,							// G58 coordinate system
	G59								// G59 coordinate system
};
#define COORD_SYSTEM_MAX G59		// set this manually to the last one

enum cmPathControlMode {			// G Modal Group 13
	PATH_EXACT_PATH = 0,			// G61 - hits corners but does not stop if it does not need to.
	PATH_EXACT_STOP,				// G61.1 - stops at all corners
	PATH_CONTINUOUS					// G64 and typically the default mode
};

typedef enum  {
  	ABSOLUTE_MODE = 0,				// G90
  	INCREMENTAL_MODE				// G91
}cmDistanceMode;

enum cmFeedRateMode {
	INVERSE_TIME_MODE = 0,			// G93
	UNITS_PER_MINUTE_MODE,			// G94
	UNITS_PER_REVOLUTION_MODE		// G95 (unimplemented)
};

enum cmOriginOffset {
	ORIGIN_OFFSET_SET=0,			// G92 - set origin offsets
	ORIGIN_OFFSET_CANCEL,			// G92.1 - zero out origin offsets
	ORIGIN_OFFSET_SUSPEND,			// G92.2 - do not apply offsets, but preserve the values
	ORIGIN_OFFSET_RESUME			// G92.3 - resume application of the suspended offsets
};

enum cmProgramFlow {
	PROGRAM_STOP = 0,
	PROGRAM_END
};

enum cmSpindleState {				// spindle state settings (See hardware.h for bit settings)
	SPINDLE_OFF = 0,
	SPINDLE_CW,
	SPINDLE_CCW
};

enum cmCoolantState {				// mist and flood coolant states
	COOLANT_OFF = 0,				// all coolant off
	COOLANT_ON,						// request coolant on or indicates both coolants are on
	COOLANT_MIST,					// indicates mist coolant on
	COOLANT_FLOOD					// indicates flood coolant on
};

enum cmDirection {					// used for spindle and arc dir
	DIRECTION_CW = 0,
	DIRECTION_CCW
};

enum cmAxisMode {					// axis modes (ordered: see _sc_get_feed_time())
	AXIS_DISABLED = 0,				// kill axis
	AXIS_STANDARD,					// axis in coordinated motion w/standard behaviors
	AXIS_INHIBITED,					// axis is computed but not activated
	AXIS_RADIUS						// rotary axis calibrated to circumference
};	// ordering must be preserved. See sc_set_move_times()
#define AXIS_MODE_MAX_LINEAR AXIS_INHIBITED
#define AXIS_MODE_MAX_ROTARY AXIS_RADIUS

/*****************************************************************************
 * PERIPHERAL CHECK
 */

/* enum for connected peripheral */
typedef enum{
	PERIPH_XAXIS = 0,
	PERIPH_YAXIS,
	PERIPH_ZAXIS,
	PERIPH_LED,
	PERIPH_ENDSTOP,
	PERIPH_HB,
	PERIPH_DARKFIELD,
}PeriphID_t;
/* peripheral check struct */
typedef struct{
	PeriphID_t periph;
}Peri_Buf;

/*****************************************************************************
 * FUNCTION PROTOTYPES
 * Serves as a table of contents for the rather large canonical machine source file.
 */

/* movement helper function called by gcode_parser during gcode excution */
void canonical_machine_init(); /* initialize the all required variables with reset values */
void canonical_machine_init_assertions(void);
void jsonifyDeviceStatus(device_status *status, char *buffer, size_t buffer_size);

/* instant command processing  */
stat_t Instant_Command_Processing(char* str_command);


stat_t sc_get_firmware(); /* return the current firmware verstion */
stat_t sc_get_axis_is_moving(void); /* Return the movement status of all axes */
stat_t sc_get_position() ; /* return the current position all axes */
stat_t sc_get_axis_position(uint8_t axis); /* return the current position of requested axis */
uint8_t sc_get_motion_mode(GCodeState_t *gcode_state) ;/* return current motion of the system */

/* camera contolling functions */
stat_t sc_cam_trig_activate();
stat_t sc_cam_trig_deactivate();
stat_t sc_send_camera_pos();

/* configuration functions */
stat_t sc_set_steps_per_mm(void);
stat_t sc_set_minmax_pos(void);
stat_t sc_set_amax(void);
stat_t sc_set_dmax(void);
stat_t sc_set_A1(void);
stat_t sc_set_D1(void);
stat_t sc_change_shaft(); /* Set direction of Shaft of the motor */
stat_t sc_change_homing_direction();
stat_t sc_set_motor_current();
/*--- Internal functions and helpers ---*/
stat_t sc_set_distance_mode(uint8_t mode);

/*--- Canonical machining functions (loosely) defined by NIST [organized by NIST Gcode doc] ---*/


// Machining Attributes (4.3.5)
stat_t sc_set_feed_rate(float feed_rate);						// F parameter
stat_t sc_set_feed_rate_mode(uint8_t mode);						// G93, G94, (G95 unimplemented)
stat_t sc_set_path_control(uint8_t mode);						// G61, G61.1, G64

// Machining Functions (4.3.6)
stat_t sc_straight_feed(GCODE_UNIT target[], GCODE_UNIT flags[]);		    // G1
stat_t sc_arc_feed(	float target[], float flags[],              // G2, G3
					float i, float j, float k,
					float radius, uint8_t motion_mode);
stat_t sc_dwell(float seconds);									// G4, P parameter

// Spindle Functions (4.3.7)
// see spindle.h for spindle definitions - which would go right here

// Tool Functions (4.3.8)
stat_t sc_select_tool(uint8_t tool);							// T parameter
stat_t sc_change_tool(uint8_t tool);							// M6

// Miscellaneous Functions (4.3.9)
stat_t sc_mist_coolant_control(uint8_t mist_coolant); 			// M7
stat_t sc_flood_coolant_control(uint8_t flood_coolant);			// M8, M9

stat_t sc_override_enables(uint8_t flag); 						// M48, M49
stat_t sc_feed_rate_override_enable(uint8_t flag); 				// M50
stat_t sc_feed_rate_override_factor(uint8_t flag);				// M50.1
stat_t sc_traverse_override_enable(uint8_t flag); 				// M50.2
stat_t sc_traverse_override_factor(uint8_t flag);				// M50.3
stat_t sc_spindle_override_enable(uint8_t flag); 				// M51
stat_t sc_spindle_override_factor(uint8_t flag);				// M51.1

void sc_message(char *message);								// msg to console (e.g. Gcode comments)


/*--- Cycles ---*/

// Homing cycles
stat_t sc_homing_cycle_start(void);								// G28.2
stat_t sc_homing_cycle_start_no_set(void);						// G28.4
stat_t sc_homing_callback(void);								// G28.2/.4 main loop callback
/*** LED control Functions ********/


stat_t sc_set_led_current();
stat_t sc_set_led_state();

/* Hb control functions */
stat_t sc_hb_set_gain();
stat_t sc_hb_set_current();
stat_t sc_hb_start_calibration();
stat_t sc_hb_measureAll();
stat_t sc_hb_get_absorption();
stat_t sc_Hb_get_status();
stat_t sc_Hb_send_status();
stat_t sc_hb_get_calibration_val();
stat_t sc_hb_led_check_center();
stat_t sc_hb_led_off();
stat_t sc_hb_calibration_graph();
stat_t sc_hb_get_calibration_graph();
stat_t sc_hb_get_sensor_value();
stat_t sc_hb_start_sample_calibration();
stat_t sc_send_device_status();
void sc_update_firmware(void);
stat_t sc_hb_get_measurement_val();

/* resend incorrect receive command */
stat_t sc_resend_incorrect_cmd(uint32_t cmdIdx);
stat_t sc_resend_cmd_data(char *data);
/* send notification and data to send data task handler */
stat_t sc_notify_data_send_task(char *data, uint8_t len);

/* peripheral check function */
stat_t sc_check_connected_peripheral(GCODE_UNIT flag[]);
void sc_process_peripehral(Peri_Buf id);
stat_t sc_check_led();
stat_t sc_check_hb_borad();
stat_t sc_motor_check(Peri_Buf id);
stat_t sc_darkfield_check();

stat_t sc_stop_motor(GCODE_UNIT flag[]);
stat_t sc_get_indi_axis_position(GCODE_UNIT target[], GCODE_UNIT flag[]);
stat_t sc_send_camera_command_reply(uint8_t type);
stat_t solenoid_off();
stat_t solenoid_on();
#endif /* __SYSTEM_CONTROLLER_H_ */
