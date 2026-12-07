#include "Driver_Config.h"
#include <system_controller.h>

/* global variable definition */
char global_string_buff[MAX_MESSAGE_LEN];
char global_position_buff[MAX_MESSAGE_LEN];
char global_axis_move_position_buffer[MAX_MESSAGE_LEN];
char global_camera_position_buff[MAX_MESSAGE_LEN];
char global_status_buff[MAX_MESSAGE_LEN];
char global_hb_string_buf[MAX_MESSAGE_LEN];

volatile uint32_t global_send_cmd_index = 0; /* variable contain send command index */
volatile uint32_t global_camera_frame_index = 0; /* variable contain camera frame index */

cmSingleton_t cm; // canonical machine controller singleton
