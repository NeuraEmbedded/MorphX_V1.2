/*
 * */

#ifndef MAIN_TASK_H
#define MAIN_TASK_H
#include "main.h"
#include "Driver_Config.h"
#include "cmsis_os.h"
#include "usb_device.h"
#include <TMCStepper.h>
#include "main_task.h"
#include "motion.h"
#include <Hb_Driver.h>
#include <util.h>
#include "gcode_parser.h"

void StartDefaultTask(void *argument);
void Instant_Position_Task(void *argument);
void command_receiver_handler_Task(void *argument);
void Command_Processing_Task(void *argument);
void motion_control_Task(void *argument);
void home_position_Task(void *argument);
void led_control_Task(void *argument);
void hb_control_Task(void *argument);
void axis_position_Task(void *argument);
void tx_data_Task(void *argument);
void peripheral_check_Task(void *argument);



#endif /* MAIN_TASK_H */
