/*
 * gcode_parser.c - rs274/ngc Gcode parser
 * This file is part of the TinyG project
 *
 * Copyright (c) 2010 - 2015 Alden S. Hart, Jr.
 *
 * This file ("the software") is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License, version 2 as published by the
 * Free Software Foundation. You should have received a copy of the GNU General Public
 * License, version 2 along with the software.  If not, see <http://www.gnu.org/licenses/>.
 *
 * THE SOFTWARE IS DISTRIBUTED IN THE HOPE THAT IT WILL BE USEFUL, BUT WITHOUT ANY
 * WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES
 * OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT
 * SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF
 * OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 */

#include "main.h"
#include "global.h"
#include "xio.h"
#include "system_controller.h"

#ifdef __cplusplus
extern "C"{
#endif




struct gcodeParserSingleton {	 	  // struct to manage globals
	uint8_t modals[MODAL_GROUP_COUNT];// collects modal groups in a block
};
struct gcodeParserSingleton gp;

// local helper functions and macros
static void _normalize_gcode_block(char_t *str, char_t **com, char_t **msg, uint8_t *block_delete_flag);
static stat_t _get_next_gcode_word(char **pstr, char *letter, GCODE_UNIT *value);
static stat_t _point(float value);
static stat_t _validate_gcode_block(void);
static stat_t _parse_gcode_block(char_t *line);	// Parse the block into the GN/GF structs
static stat_t _execute_gcode_block(void);		// Execute the gcode block


#define SET_MODAL(m,parm,val) ({cm.gn.parm=val; cm.gf.parm=1; gp.modals[m]+=1; break;})
#define SET_NON_MODAL(parm,val) ({cm.gn.parm=val; cm.gf.parm=1; break;})
#define EXEC_FUNC(f,v) if((uint8_t)cm.gf.v != false) { status = f(cm.gn.v);}

/*
 * gc_gcode_parser() - parse a block (line) of gcode
 *
 *	Top level of gcode parser. Normalizes block and looks for special cases
 */
stat_t gc_gcode_parser(char_t *block)
{
	char_t *str = block;					// gcode command or NUL string
	char_t none = NUL;
	char_t *com = &none;					// gcode comment or NUL string
	char_t *msg = &none;					// gcode message or NUL string
	uint8_t block_delete_flag;

	_normalize_gcode_block(str, &com, &msg, &block_delete_flag);

//	int32_t state = osKernelLock();
//	if (state < 0) {
//	    // Handle error condition
//	    return STAT_ERROR;
//	}
	// Critical section code here
	stat_t status = _parse_gcode_block(block);
	//osKernelRestoreLock(state);
	return(status);
}

/*
 * _normalize_gcode_block() - normalize a block (line) of gcode in place
 *
 *	Normalization functions:
 *   - convert all letters to upper case
 *	 - remove white space, control and other invalid characters
 *	 - remove (erroneous) leading zeros that might be taken to mean Octal
 *	 - identify and return start of comments and messages
 *	 - signal if a block-delete character (/) was encountered in the first space
 *
 *	So this: "  g1 x100 Y100 f400" becomes this: "G1X100Y100F400"
 *
 *	Comment and message handling:
 *	 - Comments field start with a '(' char or alternately a semicolon ';'
 *	 - Comments and messages are not normalized - they are left alone
 *	 - The 'MSG' specifier in comment can have mixed case but cannot cannot have embedded white spaces
 *	 - Normalization returns true if there was a message to display, false otherwise
 *	 - Comments always terminate the block - i.e. leading or embedded comments are not supported
 *	 	- Valid cases (examples)			Notes:
 *		    G0X10							 - command only - no comment
 *		    (comment text)                   - There is no command on this line
 *		    G0X10 (comment text)
 *		    G0X10 (comment text				 - It's OK to drop the trailing paren
 *		    G0X10 ;comment text				 - It's OK to drop the trailing paren
 *
 *	 	- Invalid cases (examples)			Notes:
 *		    G0X10 comment text				 - Comment with no separator
 *		    N10 (comment) G0X10 			 - embedded comment. G0X10 will be ignored
 *		    (comment) G0X10 				 - leading comment. G0X10 will be ignored
 * 			G0X10 # comment					 - invalid separator
 *
 *	Returns:
 *	 - com points to comment string or to NUL if no comment
 *	 - msg points to message string or to NUL if no comment
 *	 - block_delete_flag is set true if block delete encountered, false otherwise
 */

static void _normalize_gcode_block(char_t *str, char_t **com, char_t **msg, uint8_t *block_delete_flag)
{
	char_t *rd = str;				// read pointer
	char_t *wr = str;				// write pointer

	// Preset comments and messages to NUL string
	// Not required if com and msg already point to NUL on entry
//	for (rd = str; *rd != NUL; rd++) { if (*rd == NUL) { *com = rd; *msg = rd; rd = str;} }

	// mark block deletes
	if (*rd == '/') { *block_delete_flag = true; }
	else { *block_delete_flag = false; }

	// normalize the command block & find the comment (if any)
	for (; *wr != NUL; rd++) {
		if (*rd == NUL) { *wr = NUL; }
		else if ((*rd == '(') || (*rd == ';')) { *wr = NUL; *com = rd+1; }
		else if ((isalnum((char)*rd)) || (strchr("-.", *rd))) { // all valid characters
			*(wr++) = (char_t)toupper((char)*(rd));
		}
	}

	// Perform Octal stripping - remove invalid leading zeros in number strings
	rd = str;
	while (*rd != NUL) {
		if (*rd == '.') break;							// don't strip past a decimal point
		if ((!isdigit(*rd)) && (*(rd+1) == '0') && (isdigit(*(rd+2)))) {
			wr = rd+1;
			while (*wr != NUL) { *wr = *(wr+1); wr++;}	// copy forward w/overwrite
			continue;
		}
		rd++;
	}

	// process comments and messages
	if (**com != NUL) {
		rd = *com;
		while (isspace(*rd)) { rd++; }		// skip any leading spaces before "msg"
		if ((tolower(*rd) == 'm') && (tolower(*(rd+1)) == 's') && (tolower(*(rd+2)) == 'g')) {
			*msg = rd+3;
		}
		for (; *rd != NUL; rd++) {
			if (*rd == ')') *rd = NUL;		// NUL terminate on trailing parenthesis, if any
		}
	}
}

/*
 * _get_next_gcode_word() - get gcode word consisting of a letter and a value
 *
 *	This function requires the Gcode string to be normalized.
 *	Normalization must remove any leading zeros or they will be converted to Octal
 *	G0X... is not interpreted as hexadecimal. This is trapped.
 */
static stat_t _get_next_gcode_word(char **pstr, char *letter, GCODE_UNIT *value)
{
	if (**pstr == NUL)
        return (STAT_COMPLETE);    // no more words to process

	// get letter part
	if(isupper(**pstr) == false)
        return (STAT_INVALID_OR_MALFORMED_COMMAND);
	*letter = **pstr;
	(*pstr)++;

	// X-axis-becomes-a-hexadecimal-number get-value case, e.g. G0X100 --> G255
	if ((**pstr == '0') && (*(*pstr+1) == 'X')) {
		*value = 0;
		(*pstr)++;
		return (STAT_OK);		// pointer points to X
	}

	// get-value general case
	char *end;
	*value = strtof(*pstr, &end);
	//*value = strtol(*pstr, &end, 10);
	if(end == *pstr)
		*value = 0;
//        return(STAT_BAD_NUMBER_FORMAT); // more robust test then checking for value=0;
	*pstr = end;
	return (STAT_OK);			// pointer points to next character after the word
}

/*
 * _point() - isolate the decimal point value as an integer
 */
static uint8_t _point(float value)
{
	return((uint8_t)(value*10 - trunc(value)*10));	// isolate the decimal point as an int
}

/*
 * _validate_gcode_block() - check for some gross Gcode block semantic violations
 */

static stat_t _validate_gcode_block()
{
	//	Check for modal group violations. From NIST, section 3.4 "It is an error to put
	//	a G-code from group 1 and a G-code from group 0 on the same line if both of them
	//	use axis words. If an axis word-using G-code from group 1 is implicitly in effect
	//	on a line (by having been activated on an earlier line), and a group 0 G-code that
	//	uses axis words appears on the line, the activity of the group 1 G-code is suspended
	//	for that line. The axis word-using G-codes from group 0 are G10, G28, G30, and G92"

//	if ((gp.modals[MODAL_GROUP_G0] == true) && (gp.modals[MODAL_GROUP_G1] == true)) {
//		return (STAT_MODAL_GROUP_VIOLATION);
//	}

	// look for commands that require an axis word to be present
//	if ((gp.modals[MODAL_GROUP_G0] == true) || (gp.modals[MODAL_GROUP_G1] == true)) {
//		if (_axis_changed() == false)
//		return (STAT_GCODE_AXIS_IS_MISSING);
//	}
	return (STAT_OK);
}

/*
 * _parse_gcode_block() - parses one line of NULL terminated G-Code.
 *
 *	All the parser does is load the state values in gn (next model state) and set flags
 *	in gf (model state flags). The execute routine applies them. The buffer is assumed to
 *	contain only uppercase characters and signed floats (no whitespace).
 *
 *	A number of implicit things happen when the gn struct is zeroed:
 *	  - inverse feed rate mode is canceled - set back to units_per_minute mode
 */
static stat_t _parse_gcode_block(char_t *buf)
{
	char *pstr = (char *)buf;		// persistent pointer into gcode block for parsing words
  	char letter;					// parsed letter, eg.g. G or X or Y
  	GCODE_UNIT value = 0;				// value parsed from letter (e.g. 2 for G2)
	stat_t status = STAT_OK;

	// set initial state for new move
	memset(&gp, 0, sizeof(gp));						// clear all parser values
	memset(&cm.gf, 0, sizeof(GCodeInput_t));		// clear all next-state flags
	memset(&cm.gn, 0, sizeof(GCodeInput_t));		// clear all next-state values
	cm.gn.motion_mode = sc_get_motion_mode(MODEL);	// get motion mode from previous block

	// extract commands and parameters
	while((status = _get_next_gcode_word(&pstr, &letter, &value)) == STAT_OK) {
		switch(letter) {
			case 'G':
			switch((uint8_t)value) {
				case 0:  SET_MODAL (MODAL_GROUP_G1, motion_mode, MOTION_MODE_STRAIGHT_TRAVERSE);
				case 1:  SET_MODAL (MODAL_GROUP_G1, motion_mode, MOTION_MODE_STRAIGHT_FEED);
				case 2:  SET_MODAL (MODAL_GROUP_G1, motion_mode, MOTION_MODE_CW_ARC);
				case 3:  SET_MODAL (MODAL_GROUP_G1, motion_mode, MOTION_MODE_CCW_ARC);
				case 4:  SET_NON_MODAL(next_action, NEXT_ACTION_DWELL);
				case 10: SET_MODAL (MODAL_GROUP_G0, next_action, NEXT_ACTION_SET_COORD_DATA);
				case 28: SET_NON_MODAL (next_action, NEXT_ACTION_SEARCH_HOME);
				case 30: {
					switch (_point(value)) {
						case 0: SET_MODAL (MODAL_GROUP_G0, next_action, NEXT_ACTION_GOTO_G30_POSITION);
						case 1: SET_MODAL (MODAL_GROUP_G0, next_action, NEXT_ACTION_SET_G30_POSITION);
						default: status = STAT_GCODE_COMMAND_UNSUPPORTED;
					}
					break;
				}
				case 38: {
					switch (_point(value)) {
						case 2: SET_NON_MODAL (next_action, NEXT_ACTION_STRAIGHT_PROBE);
						default: status = STAT_GCODE_COMMAND_UNSUPPORTED;
					}
					break;
				}
				case 40: break;	// ignore cancel cutter radius compensation
				case 49: break;	// ignore cancel tool length offset comp.
				case 61: {
					switch (_point(value)) {

						default: status = STAT_GCODE_COMMAND_UNSUPPORTED;
					}
					break;
				}
				case 80: SET_MODAL (MODAL_GROUP_G1, motion_mode,  MOTION_MODE_CANCEL_MOTION_MODE);
				case 90: {
					switch (_point(value)) {
        				case 0: SET_MODAL (MODAL_GROUP_G3, distance_mode, ABSOLUTE_MODE);
        				default: status = STAT_GCODE_COMMAND_UNSUPPORTED;
    				}
    				break;
				}
				case 91: {
    				switch (_point(value)) {
    					case 0: SET_MODAL (MODAL_GROUP_G3, distance_mode, INCREMENTAL_MODE);
        				default: status = STAT_GCODE_COMMAND_UNSUPPORTED;
    				}
    				break;
				}
				case 92: {
					switch (_point(value)) {
						case 0: SET_MODAL (MODAL_GROUP_G0, next_action, NEXT_ACTION_SET_ORIGIN_OFFSETS);
						case 1: SET_NON_MODAL (next_action, NEXT_ACTION_RESET_ORIGIN_OFFSETS);
						case 2: SET_NON_MODAL (next_action, NEXT_ACTION_SUSPEND_ORIGIN_OFFSETS);
						case 3: SET_NON_MODAL (next_action, NEXT_ACTION_RESUME_ORIGIN_OFFSETS);
						default: status = STAT_GCODE_COMMAND_UNSUPPORTED;
					}
					break;
				}
				case 93: SET_MODAL (MODAL_GROUP_G5, feed_rate_mode, INVERSE_TIME_MODE);
				case 94: SET_MODAL (MODAL_GROUP_G5, feed_rate_mode, UNITS_PER_MINUTE_MODE);
				default: status = STAT_GCODE_COMMAND_UNSUPPORTED;
			}
			break;

			case 'M':
			switch((uint16_t)value) {
				case 18: SET_NON_MODAL(next_action, NEXT_ACTION_STOP_MOTOR);
				case 92:  SET_NON_MODAL(next_action, NEXT_ACTION_SET_STEPS_PER_MM);
				case 114: SET_NON_MODAL (next_action, NEXT_ACTION_GET_POSITION);
				case 115: SET_NON_MODAL (next_action, NEXT_ACTION_GET_FIRMWARE);
				case 201: {
					switch (_point(value)) {
						case 0: SET_NON_MODAL( next_action, NEXT_ACTION_SET_AMAX);
						case 1: SET_NON_MODAL( next_action, NEXT_ACTION_SET_DMAX);
						case 2: SET_NON_MODAL( next_action, NEXT_ACTION_SET_A1);
						case 3: SET_NON_MODAL (next_action, NEXT_ACTION_SET_D1);
						default: status = STAT_MCODE_COMMAND_UNSUPPORTED; 
					}
					break;
				}
				case 208: SET_NON_MODAL(next_action,NEXT_ACTION_SET_MIN_MAX_POS);
				case 211: SET_NON_MODAL(next_action, NEXT_ACTION_CHECK_PERIPHERAL); //M211 for peripheral check
				case 400: SET_NON_MODAL (next_action, NEXT_ACTION_WAIT_FOR_COMPLETION);
				case 408: SET_NON_MODAL (next_action,NEXT_ACTION_SEND_DEVICE_STATUS);
				case 569:{
					switch(_point(value)){

						case 0: SET_NON_MODAL (next_action, NEXT_ACTION_REVERSE_SHAFT );
						case 1: SET_NON_MODAL (next_action, NEXT_ACTION_REVERSE_HOME ); //M569.1

					}
				}
				break;
				case 906:SET_NON_MODAL(next_action, NEXT_ACTION_SET_MOTOR_CURRENT);
				case 997:SET_NON_MODAL(next_action, NEXT_ACTION_FIRMWARE_UPDATE);
				default: status = STAT_MCODE_COMMAND_UNSUPPORTED;
			}
			break;

			case 'D':
			switch((uint16_t)value) {
				case 1:SET_NON_MODAL (next_action, NEXT_ACTION_GET_MOVEMENT);
				default: status = STAT_MCODE_COMMAND_UNSUPPORTED;
			}
			break;
			case 'H':
				switch((uint16_t)value){
				case 0: SET_NON_MODAL(next_action, NEXT_ACTION_SET_GAIN);
				case 1: SET_NON_MODAL(next_action, NEXT_ACTION_SET_HB_CURRENT);
				case 2: SET_NON_MODAL(next_action, NEXT_ACTION_START_CALIBRATION);
				case 3: SET_NON_MODAL(next_action, NEXT_ACTION_MEASURE_ALL);
				case 4: SET_NON_MODAL(next_action, NEXT_ACTION_GET_STATUS);
				case 5: SET_NON_MODAL(next_action, NEXT_ACTION_GET_CALIBRATION_VAL);
				case 6: SET_NON_MODAL(next_action, NEXT_ACTION_GET_MEASUREMENT_VAL);
				case 8: SET_NON_MODAL(next_action, NEXT_ACTION_CHECK_HB_LED_CENTER_ON); //continuous led glow
				case 9: SET_NON_MODAL(next_action, NEXT_ACTION_CHECK_HB_LED_CENTER_OFF); //turn off
				case 10:SET_NON_MODAL(next_action, NEXT_ACTION_CHECK_HB_LED_INTENSITY_GRAPH); // GRAPH FOR LINEARITY
				case 11:SET_NON_MODAL(next_action, NEXT_ACTION_GET_HB_LED_INTENSITY_GRAPH_VALUES); // GET VALUES OF THE GRAPH
				case 12:SET_NON_MODAL(next_action, NEXT_ACTION_GET_HB_SENSOR_VALUE); // GET VALUES OF THE GRAPH
				case 13:SET_NON_MODAL(next_action, NEXT_ACTION_CALIBRATE_SAMPLE_VALUES); // GET VALUES OF THE GRAPH
				default: status = STAT_GCODE_COMMAND_UNSUPPORTED;
			}
			case 'N': SET_NON_MODAL (value, value);
			case 'F': SET_NON_MODAL (feed_rate, value);
			case 'I': SET_NON_MODAL	(idle_value,value);
			case 'X': SET_NON_MODAL (target[AXIS_X], value);
			case 'Y': SET_NON_MODAL (target[AXIS_Y], value);
			case 'Z': SET_NON_MODAL (target[AXIS_Z], value);
			case 'A': SET_NON_MODAL (target[AXIS_A], value);
			case 'B': SET_NON_MODAL (target[AXIS_B], value);
			case 'C': SET_NON_MODAL (target[AXIS_C], value);
			case 'S': SET_NON_MODAL (selection, value);
			case 'U': SET_NON_MODAL (target[AXIS_U], value);
			case 'V': SET_NON_MODAL (target[AXIS_V], value);
			case 'W': SET_NON_MODAL (target[AXIS_W], value);
			case 'L':
			switch((uint16_t)value){
				case 1: SET_NON_MODAL(next_action, NEXT_ACTION_SET_LED_CURRENT);
				case 2: SET_NON_MODAL(next_action, NEXT_ACTION_SET_LED_STATE);
				default: status = STAT_LCODE_COMMAND_UNSUPPORTED;
			}
				break;



			default: status = STAT_GCODE_COMMAND_UNSUPPORTED;
		}
		if(status != STAT_OK) break;
	}
	if ((status != STAT_OK) && (status != STAT_COMPLETE)) return (status);
	ritorno( _validate_gcode_block());
	return ( _execute_gcode_block() );		// if successful execute the block
}

/*
 * _execute_gcode_block() - execute parsed block
 *
 *  Conditionally (based on whether a flag is set in gf) call the canonical
 *	machining functions in order of execution as per RS274NGC_3 table 8
 *  (below, with modifications):
 *
 *	    0. record the line number
 *
 *		17. set distance mode (G90, G91)
 *		18. set retract mode (G98, G99)
 *		19a. homing functions (G28.2, G28.3, G28.1, G28, G30)
 *		19b. update system data (G10)
 *		19c. set axis offsets (G92, G92.1, G92.2, G92.3)
 *		20. perform motion (G0 to G3, G80-G89) as modified (possibly) by G53
 *		21. stop and end (M0, M1, M2, M30, M60)
 *
 *	Values in gn are in original units and should not be unit converted prior
 *	to calling the canonical functions (which do the unit conversions)
 */

static stat_t _execute_gcode_block()
{
	stat_t status = STAT_OK;

	EXEC_FUNC(sc_set_feed_rate, feed_rate);
	EXEC_FUNC(sc_set_distance_mode, distance_mode);

	switch (cm.gn.next_action) {
		case NEXT_ACTION_SEARCH_HOME: { status = sc_homing_cycle_start(); break;}
		case NEXT_ACTION_GET_POSITION: {status = sc_get_indi_axis_position(cm.gn.target, cm.gf.target); break;}
		case NEXT_ACTION_SEND_DEVICE_STATUS :{status = sc_send_device_status();break;}
		case NEXT_ACTION_GET_FIRMWARE: { status = sc_get_firmware(); break; }
		case NEXT_ACTION_FIRMWARE_UPDATE :{sc_update_firmware();break;}
		case NEXT_ACTION_SET_STEPS_PER_MM: {status = sc_set_steps_per_mm();break;}
//		case NEXT_ACTION_GET_POSITION:{status = sc_get_position();break;} //changed
		case NEXT_ACTION_GET_MOVEMENT: {status = sc_get_axis_is_moving();}
		case NEXT_ACTION_SET_MIN_MAX_POS: {status = sc_set_minmax_pos();break;}
		case NEXT_ACTION_SET_AMAX:	{status = sc_set_amax(); break;}
		case NEXT_ACTION_SET_DMAX:	{ status = sc_set_dmax() ;break;}
		case NEXT_ACTION_SET_A1:	{status = sc_set_A1(); break;}
		case NEXT_ACTION_SET_D1:	{status = sc_set_D1(); break;}
		case NEXT_ACTION_SET_MOTOR_CURRENT: {status = sc_set_motor_current(); break;}
		case NEXT_ACTION_REVERSE_SHAFT: {status = sc_change_shaft(); break;}
		case NEXT_ACTION_REVERSE_HOME: {status = sc_change_homing_direction(); break;}
		/* LED Control  Commands */
		case NEXT_ACTION_SET_LED_CURRENT: {status = sc_set_led_current(); break;}
		case NEXT_ACTION_SET_LED_STATE: {status = sc_set_led_state(); break;}

		/* Hb Control Commands */
		case NEXT_ACTION_SET_GAIN: {status = sc_hb_set_gain();break;}
		case NEXT_ACTION_SET_HB_CURRENT: {status = sc_hb_set_current();break;}
		case NEXT_ACTION_START_CALIBRATION: {status = sc_hb_start_calibration(); break;}
		case NEXT_ACTION_MEASURE_ALL:{status = sc_hb_measureAll();break; }
		case NEXT_ACTION_GET_STATUS:{status = sc_Hb_send_status(); break;}
		case NEXT_ACTION_GET_CALIBRATION_VAL:{status = sc_hb_get_calibration_val();break;}
		case NEXT_ACTION_GET_MEASUREMENT_VAL:{status = sc_hb_get_measurement_val();break;}
		case NEXT_ACTION_CHECK_HB_LED_CENTER_ON: {status = sc_hb_led_check_center();break;}
		case NEXT_ACTION_CHECK_HB_LED_CENTER_OFF: {status = sc_hb_led_off();break;}
		case NEXT_ACTION_CHECK_HB_LED_INTENSITY_GRAPH:{status = sc_hb_calibration_graph();break;}
		case NEXT_ACTION_GET_HB_LED_INTENSITY_GRAPH_VALUES:{status = sc_hb_get_calibration_graph();break;}
		case NEXT_ACTION_GET_HB_SENSOR_VALUE:{status = sc_hb_get_sensor_value();break;}
		case NEXT_ACTION_CALIBRATE_SAMPLE_VALUES :{status = sc_hb_start_sample_calibration();break;}

		case NEXT_ACTION_STOP_MOTOR: {status = sc_stop_motor(cm.gf.target);break;}

		/* Peripheral check command */
		case NEXT_ACTION_CHECK_PERIPHERAL: {status = sc_check_connected_peripheral(cm.gf.target); break;}

		/* Motion Control Commands */
		case NEXT_ACTION_DEFAULT: {
			switch (cm.gn.motion_mode) {
				case MOTION_MODE_CANCEL_MOTION_MODE: { cm.gm.motion_mode = cm.gn.motion_mode; break;}
				case MOTION_MODE_STRAIGHT_FEED: { status = sc_straight_feed(cm.gn.target, cm.gf.target); break;}
				case MOTION_MODE_CW_ARC: case MOTION_MODE_CCW_ARC: {break;}

			}
		}

	}
	return (status);
}



/*
 * Helper function to print the command as wrong
 * @thread safe function
 */
void print_wrong_command(){
	//taskENTER_CRITICAL();
	log_print("Wrong Command \r\n");
	//taskEXIT_CRITICAL();
}

/***********************************************************************************
 * CONFIGURATION AND INTERFACE FUNCTIONS
 * Functions to get and set variables from the cfgArray table
 ***********************************************************************************/
//not using
//stat_t gc_get_gc(nvObj_t *nv)
//{
//	ritorno(nv_copy_string(nv, cs.saved_buf));
//	nv->valuetype = TYPE_STRING;
//	return (STAT_OK);
//}

//stat_t gc_run_gc(nvObj_t *nv)
//{
//	return(gc_gcode_parser(*nv->stringp));
//}

/***********************************************************************************
 * TEXT MODE SUPPORT
 * Functions to print variables from the cfgArray table
 ***********************************************************************************/

#ifdef __TEXT_MODE

// no text mode functions here. Move along

#endif // __TEXT_MODE

#ifdef __cplusplus
}
#endif
