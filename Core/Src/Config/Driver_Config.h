
#ifndef MAINCONFIG
#define MAINCONFIG

#include "global.h"
#include "cmsis_os2.h"
#include <ctype.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <math.h>


#define HB_DEBUG 0
#define NEW_SPECTRO_BOARD 1

/* task priority */
//#define DEFAULT_PRIORITY osPriorityLow3
//#define INSTANT_PRIORITY osPriorityRealtime
//#define CMD_REC_PRIORITY osPriorityHigh5
//#define CMD_PRO_PRIORITY osPriorityHigh3
//#define MOTION_PLAN_PRIORITY osPriorityAboveNormal7
//#define HOMING_PRIORITY osPriorityBelowNormal4
//#define LED_PRIORITY osPriorityRealtime6
//#define HB_PRIORITY osPriorityNormal3
//#define AXIS_POS_PRIORITY osPriorityAboveNormal6
//#define SEND_DATA_PRIORITY osPriorityRealtime2//osPriorityAboveNormal4
//#define PERIPH_PRIORITY  osPriorityHigh5 /*for test purpose*///osPriorityBelowNormal

#define DEFAULT_PRIORITY osPriorityLow3
#define INSTANT_PRIORITY osPriorityRealtime
#define CMD_REC_PRIORITY osPriorityHigh5
#define CMD_PRO_PRIORITY osPriorityHigh3
#define MOTION_PLAN_PRIORITY osPriorityAboveNormal7
#define HOMING_PRIORITY osPriorityBelowNormal4
#define LED_PRIORITY osPriorityRealtime6
#define HB_PRIORITY osPriorityNormal3
#define AXIS_POS_PRIORITY osPriorityAboveNormal6
#define SEND_DATA_PRIORITY osPriorityRealtime2//osPriorityAboveNormal4
#define PERIPH_PRIORITY osPriorityLow5


/* RTOS Message queue  configuration*/
/* Queue size definitions */
#define INSTANT_CMD_QUEUE_COUNT    60        // Buffer size - handles burst commands
#define INSTANT_CMD_SIZE           1
#define QUEUE_MSG_COUNT            100        // Number of messages in queue
#define QUEUE_BYTE_MSG_SIZE        100
#define QUEUE_MSG_SIZE             60 // Maximum assign length
#define QUEUE_CB_SIZE              sizeof(StaticQueue_t)//128       // Conservative estimate for StaticQueue_t size
#define MOTION_QUEUE_MSG_SIZE		sizeof(MovBuf)
#define HOME_QUEUE_MSG_SIZE			sizeof(HomeBuf)
#define LED_QUEUE_MSG_SIZE			sizeof(LED_Buf)
#define HB_QUEUE_MSG_SIZE			sizeof(Hb_Buf)
#define AXIS_POS_QUEUE_MSG_SIZE			sizeof(AxisPos_Buf)
#define SEND_DATA_QUEUE_MSG_SIZE			sizeof(Send_Buf)
#define PERIPHERAL_QUEUE_MSG_SIZE			sizeof(Peri_Buf)

/* time stamp to perform Homing */
#define HOMING_TIME 30000 //30 sec for X axis it is around 25 second


/* enable or disable axis position send during motion */
#define SEND_CUR_AXIS_POSITION 0

/* Motor Driver Config */
#define MOTOR_DRIVER_SPI_HANDLERPtr  &hspi1
#define HB_SPI_HANDLERPtr	&hspi3
#define DARKFIELD_UART_HANDLERPtr &huart9

#define SPI_TMC_CS_GPIO_Port TMC4361A_CS_GPIO_Port
#define SPI_TMC_CS_Pin TMC4361A_CS_Pin

#define PIN_HIGH GPIO_PIN_SET
#define PIN_LOW GPIO_PIN_RESET

typedef long int GCODE_UNIT;

#define MAX_AXIS_PARAMETERS			10 /* X Y Z A B C U V W */
#define IS_TMC4361_CONNECTED_TO_TMC5160_DIRECTLY 0 /* if tmc4361A connected directly to TMC5160 then make it 1 ( still need to some config) */
#define MAX_MOVEMENT_BUFFER_SIZE    100  /* 32 commands can be stored for */
#define MAX_SIMUL_AXIS				MAX_MOTOR_DRIVERS  /* Allow 3 axis simulataneous movement */ // can be exended upto 32
#if MAX_SIMUL_AXIS>32
#undef MAX_SIMUL_AXIS
#define MAX_SIMUL_AXIS 32
#endif


/* AXIS ENABLE/DISABLE */
#define AXIS_X_ENABLE 1
#define AXIS_Y_ENABLE 1
#define AXIS_Z_ENABLE 1
#define AXIS_U_ENABLE 1
#define AXIS_V_ENABLE 1
#define AXIS_W_ENABLE 0
#define AXIS_A_ENABLE 0
#define AXIS_B_ENABLE 0
#define AXIS_C_ENABLE 0



typedef uint16_t magic_t;		// magic number size
#define MAGICNUM 0x12EF			// used for memory integrity assertions

/***** Axes, motors & PWM channels used by the application *****/
// Axes, motors & PWM channels must be defines (not enums) so #ifdef <value> can be used

//#define AXES		8			// number of axes supported in this version ( don't change number need to update the code again)
#define MAX_MOTOR_DRIVERS 5 /* number of motors on the board */
#if 8 > MAX_MOTOR_DRIVERS
    #define AXES MAX_MOTOR_DRIVERS
#else
    #define AXES 8
#endif


#define HOMING_AXES	8			// number of axes that can be homed (assumes Zxyabc sequence)
#define MOTORS		MAX_MOTOR_DRIVERS // number of motors on the board
#define COORDS		6			// number of supported coordinate systems (1-6)


//Macro Used in Instant position Task
#define AXIS_X						0
#define AXIS_Y						1
#define AXIS_Z						2
#define AXIS_U						3			// reserved
#define AXIS_V						4			// reserved
#define AXIS_W						5			// reserved
#define AXIS_A						6
#define AXIS_B						7
#define AXIS_C						8
#define ALL_AXIS    				9 	/* send back all axis position */
#define H4_COMMAND					10	/* Used to indicate the instant command H4 - return status of the HB driver */
#define CAMERA_TRIG_ACTIVATE 		11 	/* camera interrupt enable */
#define CAMERA_TRIG_DEACTIVATE 		12 	/* camera interrupt disable */
#define SEND_CAMERA_POS 			13 	/* camera position send */
#define RX_INCORRECT_CMD 			14 	/* Re-send incorrect command */
#define SOLENOID_ON                 15
#define SOLENOID_OFF                16

/*
 *  Firmware configuration
 */
#define MAX_RECEVING_BUFFER_SIZE 	10   /* Buffer used by interrupt to fill */
#define MAX_CHAR_PER_COMMAND		60	/* Max command length ( there is no commands more than this characters */
#define MAX_COMMANDS 16  // Allocate memory pool space for 16 commands
#define MAX_WAITING_BUFFER_SIZE 	32	/* 32 commnads can be waiting */

/*
 * LED Configuration
 */
#define MAX_LED_COMMAND_BUFFER_SIZE 		10
#define MAX_HB_COMMAND_BUFFER_SIZE			10
#define TOTAL_NUM_LEDS 8

/*Camera Interface*/
#define CAM_IRQn EXTI1_IRQn

/* HB Interface */

#define IR_LED 0
#define GREEN_LED 1
#define RED_LED 3 //3//can also be Violet
#define CYAN_LED 2//2
#define NO_LED 4


#define HB_SLOPE        6.74f
#define HB_INTERCEPT    -(0.07f)
#define HCT_SLOPE        16.9f
#define HCT_INTERCEPT    (7.14f)

#define CORRECTION_SLOPE       (0.965f)
#define CORRECTION_INTERCEPT   (0.0132f)

#define SLIDE_CENTER_POSITON 46
#define HB_CHAMBERS_DISTANCE 6
#define HB_SCAN_X  34//37//35
#define HB_SCAN_Y  50
#define HB_CURRENT     127 //value is in milli amp
#define HB_CURRENT_IR  50

#define NEW_DARK_FIELD_BOARD 1
#define LED_STANDARD_VALUES   {5945973.32f, 4151609.26f, 4000000.09f,4692808.06f}                  // Standard intensity value without slide{IR,GREEN,CYAN,RED}.
#define SAMPLE_STANDARD_INTENSITY_VALUES {5945973.32f, 2500000.26f, 2500000.09f,4692808.06f}     // This is for the testing purpose only and is not used in the device currently.

/* send data configuration */
#define NUMBER_OF_STORE_CMD 50 /* number of command store in a buffer */
#define SEND_CMD_BUFF 100 /* send command buffer size */

/* END STOP configuration
 * @ Set to 0 to disable
 * */
#define USE_LEFT_ENDSTOP   0
#define USE_RIGHT_ENDSTOP  0

/* enable 2 step homing process
 @ Set to 0 to disable
 * */
#define TWO_STEP_HOMING 1

/****** COMPILE-TIME SETTINGS ******/

#define __STEP_CORRECTION
//#define __NEW_SWITCHES					// Using v9 style switch code
//#define __JERK_EXEC						// Use computed jerk (versus forward difference based exec)
//#define __KAHAN							// Use Kahan summation in aline exec functions

#define __TEXT_MODE							// enables text mode	(~10Kb)
#define __HELP_SCREENS						// enables help screens (~3.5Kb)
#define __CANNED_TESTS 						// enables $tests 		(~12Kb)
#define __TEST_99 							// enables diagnostic test 99 (independent of other tests)

/****** DEVELOPMENT SETTINGS ******/

#define __DIAGNOSTIC_PARAMETERS				// enables system diagnostic parameters (_xx) in config_app
//#define __DEBUG_SETTINGS					// special settings. See settings.h
//#define __CANNED_STARTUP					// run any canned startup moves

//#ifndef WEAK
//#define WEAK  __attribute__ ((weak))
//#endif

/************************************************************************************
 ***** PLATFORM COMPATIBILITY *******************************************************
 ************************************************************************************/
#undef __AVR
#define __AVR
//#undef __ARM
//#define __ARM

#define __ARM
#ifdef __ARM
								// Use macros to fake out AVR's PROGMEM and other AVRisms.
#define PROGMEM					// ignore PROGMEM declarations in ARM/GCC++
#define PSTR (const char *)		// AVR macro is: PSTR(s) ((const PROGMEM char *)(s))

typedef char char_t;			// In the ARM/GCC++ version char_t is typedef'd to uint8_t
								// because in C++ uint8_t and char are distinct types and



// IO settings
#define DEV_STDIN 0				// STDIO defaults - stdio is not yet used in the ARM version
#define DEV_STDOUT 0
#define DEV_STDERR 0

/* String compatibility
 */
#define strncpy(d,s,l) (char_t *)strncpy((char *)d, (char *)s, l)
#define strpbrk(d,s) (char_t *)strpbrk((char *)d, (char *)s)
#define strcpy(d,s) (char_t *)strcpy((char *)d, (char *)s)
#define strcat(d,s) (char_t *)strcat((char *)d, (char *)s)
#define strstr(d,s) (char_t *)strstr((char *)d, (char *)s)
#define strchr(d,s) (char_t *)strchr((char *)d, (char)s)
#define strcmp(d,s) strcmp((char *)d, (char *)s)
#define strtod(d,p) strtod((char *)d, (char **)p)
#define strtof(d,p) strtof((char *)d, (char **)p)
//#define strlen(s) strlen((char *)s)


#endif // __ARM

/******************************************************************************
 **********************  APPLICATION DEFINITIONS ******************************
 ******************************************************************************/


/************************************************************************************
 * STATUS CODES
 *
 * The first code range (0-19) is aligned with the XIO codes and must be so.
 * Please don't change them without checking the corresponding values in xio.h
 *
 * Status codes are divided into ranges for clarity and extensibility. At some point
 * this may break down and the whole thing will get messy(er), but it's advised not
 * to change the values of existing status codes once they are in distribution.
 *
 * Ranges are:
 *
 *	 0 - 19		OS, communications and low-level status (must align with XIO_xxxx codes in xio.h)
 *
 *  20 - 99		Generic internal and application errors. Internal errors start at 20 and work up,
 *				Assertion failures start at 99 and work down.
 *
 * 100 - 129	Generic data and input errors - not specific to Gcode or TinyG
 *
 * 130 -		G-code  errors and warnings
 *
 * See main.c for associated message strings. Any changes to the codes may also require
 * changing the message strings and string array in main.c
 *
 * Most of the status codes (except STAT_OK) below are errors which would fail the command,
 * and are returned by the failed command and reported back via JSON or text.
 * Some status codes are warnings do not fail the command. These can be used to generate
 * an exception report. These are labeled as WARNING
 */
typedef uint8_t stat_t;
extern stat_t status_code;				// allocated in main.c

/* Transmit data configuration
 * can use different length for different data buffer
 * */
#define MAX_MESSAGE_LEN 2000 // MAX data length


#define THREAD_QUEUE_FULL 3

#define MAGIC_NUMBER 0xDEADBEEF //used for USB code flash

// ritorno is a handy way to provide exception returns
// It returns only if an error occurred. (ritorno is Italian for return)
#define ritorno(a) if((status_code=a) != STAT_OK) { return(status_code); }

// OS, communications and low-level status (must align with XIO_xxxx codes in xio.h)
#define	STAT_OK 0						// function completed OK
#define	STAT_ERROR 1					// generic error return (EPERM)
#define	STAT_EAGAIN 2					// function would block here (call again)
#define	STAT_NOOP 3						// function had no-operation
#define	STAT_COMPLETE 4					// operation is complete
#define STAT_TERMINATE 5				// operation terminated (gracefully)
#define STAT_RESET 6					// operation was hard reset (sig kill)
#define	STAT_EOL 7						// function returned end-of-line
#define	STAT_EOF 8						// function returned end-of-file
#define	STAT_FILE_NOT_OPEN 9
#define	STAT_FILE_SIZE_EXCEEDED 10
#define	STAT_NO_SUCH_DEVICE 11
#define	STAT_BUFFER_EMPTY 12
#define	STAT_BUFFER_FULL 13
#define	STAT_BUFFER_FULL_FATAL 14
#define	STAT_INITIALIZING 15			// initializing - not ready for use
#define	STAT_ENTERING_BOOT_LOADER 16	// this code actually emitted from boot loader, not TinyG
#define	STAT_FUNCTION_IS_STUBBED 17
#define	STAT_UNKNOWN_PERIPHERAL 18
#define	STAT_ERROR_19 19				// NOTE: XIO codes align to here

// Internal errors and startup messages
#define	STAT_INTERNAL_ERROR 20			// unrecoverable internal error
#define	STAT_INTERNAL_RANGE_ERROR 21	// number range other than by user input
#define	STAT_FLOATING_POINT_ERROR 22	// number conversion error
#define	STAT_DIVIDE_BY_ZERO 23
#define	STAT_INVALID_ADDRESS 24
#define	STAT_READ_ONLY_ADDRESS 25
#define	STAT_INIT_FAIL 26
#define	STAT_ALARMED 27
#define	STAT_FAILED_TO_GET_PLANNER_BUFFER 28
#define STAT_GENERIC_EXCEPTION_REPORT 29	// used for test

#define	STAT_PREP_LINE_MOVE_TIME_IS_INFINITE 30
#define	STAT_PREP_LINE_MOVE_TIME_IS_NAN 31
#define	STAT_FLOAT_IS_INFINITE 32
#define	STAT_FLOAT_IS_NAN 33
#define	STAT_PERSISTENCE_ERROR 34
#define	STAT_BAD_STATUS_REPORT_SETTING 35
#define	STAT_MOVEMEMENT_BUFFER_FULL 36
#define	STAT_MESSAGE_QUEUE_FULL 37 /* RTOS message queue full */
#define	STAT_RESEND_CMD_IDX_NOT_FOUND 38 /* resend incorrect CMD IDX */
#define	STAT_ERROR_39 39

#define	STAT_ERROR_40 40
#define	STAT_ERROR_41 41
#define	STAT_ERROR_42 42
#define	STAT_ERROR_43 43
#define	STAT_ERROR_44 44
#define	STAT_ERROR_45 45
#define	STAT_ERROR_46 46
#define	STAT_ERROR_47 47
#define	STAT_ERROR_48 48
#define	STAT_ERROR_49 49

#define	STAT_ERROR_50 50
#define	STAT_ERROR_51 51
#define	STAT_ERROR_52 52
#define	STAT_ERROR_53 53
#define	STAT_ERROR_54 54
#define	STAT_ERROR_55 55
#define	STAT_ERROR_56 56
#define	STAT_ERROR_57 57
#define	STAT_ERROR_58 58
#define	STAT_ERROR_59 59

#define	STAT_ERROR_60 60
#define	STAT_ERROR_61 61
#define	STAT_ERROR_62 62
#define	STAT_ERROR_63 63
#define	STAT_ERROR_64 64
#define	STAT_ERROR_65 65
#define	STAT_ERROR_66 66
#define	STAT_ERROR_67 67
#define	STAT_ERROR_68 68
#define	STAT_ERROR_69 69

#define	STAT_ERROR_70 70
#define	STAT_ERROR_71 71
#define	STAT_ERROR_72 72
#define	STAT_ERROR_73 73
#define	STAT_ERROR_74 74
#define	STAT_ERROR_75 75
#define	STAT_ERROR_76 76
#define	STAT_ERROR_77 77
#define	STAT_ERROR_78 78
#define	STAT_ERROR_79 79

#define	STAT_ERROR_80 80
#define	STAT_ERROR_81 81
#define	STAT_ERROR_82 82
#define	STAT_ERROR_83 83
#define	STAT_ERROR_84 84
#define	STAT_ERROR_85 85
#define	STAT_ERROR_86 86
#define	STAT_ERROR_87 87
#define	STAT_ERROR_88 88
#define	STAT_ERROR_89 89

// Assertion failures - build down from 99 until they meet the system internal errors

#define	STAT_CONFIG_ASSERTION_FAILURE 90
#define	STAT_XIO_ASSERTION_FAILURE 91
#define	STAT_ENCODER_ASSERTION_FAILURE 92
#define	STAT_STEPPER_ASSERTION_FAILURE 93
#define	STAT_PLANNER_ASSERTION_FAILURE 94
#define	STAT_CANONICAL_MACHINE_ASSERTION_FAILURE 95
#define	STAT_CONTROLLER_ASSERTION_FAILURE 96
#define	STAT_STACK_OVERFLOW 97
#define	STAT_MEMORY_FAULT 98					// generic memory corruption detected by magic numbers
#define	STAT_GENERIC_ASSERTION_FAILURE 99		// generic assertion failure - unclassified

// Application and data input errors

// Generic data input errors
#define	STAT_UNRECOGNIZED_NAME 100              // parser didn't recognize the name
#define	STAT_INVALID_OR_MALFORMED_COMMAND 101   // malformed line to parser
#define	STAT_BAD_NUMBER_FORMAT 102              // number format error
#define	STAT_UNSUPPORTED_TYPE 103               // An otherwise valid number or JSON type is not supported
#define	STAT_PARAMETER_IS_READ_ONLY 104         // input error: parameter cannot be set
#define	STAT_PARAMETER_CANNOT_BE_READ 105       // input error: parameter cannot be set
#define	STAT_COMMAND_NOT_ACCEPTED 106			// command cannot be accepted at this time
#define	STAT_INPUT_EXCEEDS_MAX_LENGTH 107       // input string is too long
#define	STAT_INPUT_LESS_THAN_MIN_VALUE 108      // input error: value is under minimum
#define	STAT_INPUT_EXCEEDS_MAX_VALUE 109        // input error: value is over maximum

#define	STAT_INPUT_VALUE_RANGE_ERROR 110        // input error: value is out-of-range
#define	STAT_JSON_SYNTAX_ERROR 111              // JSON input string is not well formed
#define	STAT_JSON_TOO_MANY_PAIRS 112            // JSON input string has too many JSON pairs
#define	STAT_JSON_TOO_LONG 113					// JSON input or output exceeds buffer size
#define	STAT_ERROR_114 114
#define	STAT_ERROR_115 115
#define	STAT_ERROR_116 116
#define	STAT_ERROR_117 117
#define	STAT_ERROR_118 118
#define	STAT_ERROR_119 119

#define	STAT_ERROR_120 120
#define	STAT_ERROR_121 121
#define	STAT_ERROR_122 122
#define	STAT_ERROR_123 123
#define	STAT_ERROR_124 124
#define	STAT_ERROR_125 125
#define	STAT_ERROR_126 126
#define	STAT_ERROR_127 127
#define	STAT_ERROR_128 128
#define	STAT_ERROR_129 129

#define	STAT_SOFT_LIMIT_EXCEEDED 220					// soft limit error - axis unspecified


// Gcode errors and warnings (Most originate from NIST - by concept, not number)
// Fascinating: http://www.cncalarms.com/

#define	STAT_GCODE_GENERIC_INPUT_ERROR 130				// generic error for gcode input
#define	STAT_GCODE_COMMAND_UNSUPPORTED 131				// G command is not supported
#define	STAT_MCODE_COMMAND_UNSUPPORTED 132				// M command is not supported
#define	STAT_GCODE_MODAL_GROUP_VIOLATION 133			// gcode modal group error
#define	STAT_GCODE_AXIS_IS_MISSING 134					// command requires at least one axis present
#define STAT_GCODE_AXIS_CANNOT_BE_PRESENT 135			// error if G80 has axis words
#define STAT_GCODE_AXIS_IS_INVALID 136					// an axis is specified that is illegal for the command
#define STAT_GCODE_AXIS_IS_NOT_CONFIGURED 137			// WARNING: attempt to program an axis that is disabled
#define STAT_GCODE_AXIS_NUMBER_IS_MISSING 138			// axis word is missing its value
#define STAT_GCODE_AXIS_NUMBER_IS_INVALID 139	 		// axis word value is illegal

#define STAT_GCODE_ACTIVE_PLANE_IS_MISSING 140			// active plane is not programmed
#define STAT_GCODE_ACTIVE_PLANE_IS_INVALID 141			// active plane selected is not valid for this command
#define	STAT_GCODE_FEEDRATE_NOT_SPECIFIED 142			// move has no feedrate
#define STAT_GCODE_INVERSE_TIME_MODE_CANNOT_BE_USED 143	// G38.2 and some canned cycles cannot accept inverse time mode
#define STAT_GCODE_ROTARY_AXIS_CANNOT_BE_USED 144		// G38.2 and some other commands cannot have rotary axes




#define	STAT_AXIS_NOT_HOMED 180									// reserved for Gcode errors

#define STAT_GENERIC_ERROR 200

// for LED
#define STAT_LCODE_COMMAND_UNSUPPORTED STAT_MCODE_COMMAND_UNSUPPORTED

// !!! Do not exceed 255 without also changing stat_t typedef

#endif /* DRIVER_CONFIG_H */
