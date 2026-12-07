/*
 * TMC6214_Eval.c
 *
 *  Created on: Mar 27, 2024
 *      Author: Ajith Pinninti
 */



#include "TMC4361_eval.h"
#include "Driver_Config.h"
#include "BoardAssignment.h"
#include "hardware_layer.h"
#define CLOSEDLOOP_MOTOR_FULL_STEPS_PER_REV 400
#define TMC4361_STEPS_PER_TURN 102400
//#include "main.h"
TMC4361ATypeDef tmc4361A;
ConfigurationTypeDef tmcconfig;

/* for debugging */
/*

int32_t current_velocity = 0;
int32_t current_position = 0;
int32_t encoder_position = 0;
int32_t MSCNT_val = 0;

int32_t MSCNT_CC[500] = {0}; we'll save 5 rotations data
int32_t MSCNT_AC[500] = {0}; we'll save 5 rotations data

uint32_t counter_128_CC = 0;
uint32_t counter_384_CC = 1;
uint32_t counter_640_CC = 2;
uint32_t counter_896_CC = 3;

uint32_t counter_128_AC = 0;
uint32_t counter_384_AC = 1;
uint32_t counter_640_AC = 2;
uint32_t counter_896_AC = 3;

*/

int32_t MSCNT_CC[800] = {0}; /* we'll save 5 rotations data */
int32_t MSCNT_AC[800] = {0}; /* we'll save 5 rotations data */

/* for debugging */

int32_t current_velocity = 0;
int32_t current_position = 0;
int32_t encoder_position = 0;
int32_t MSCNT_val = 0;
int32_t MSCNT_real_vlues_buf[4000];
int32_t MSCNT_values_buf[4000] = {0};/* for debugging purposes need to delete after */

int32_t MSCNT_128_CC[100] = {0};
uint32_t counter_128_CC = 0;
int32_t MSCNT_384_CC[100] = {0};
uint32_t counter_384_CC = 1;
int32_t MSCNT_640_CC[100] = {0};
uint32_t counter_640_CC = 2;
int32_t MSCNT_896_CC[100] = {0};
uint32_t counter_896_CC = 3;

int32_t MSCNT_128_AC[100]  = {0};
uint32_t counter_128_AC = 0;

int32_t MSCNT_384_AC[100]  = {0};
uint32_t counter_384_AC = 0;

int32_t MSCNT_640_AC[100]  = {0};
uint32_t counter_640_AC = 0;

int32_t MSCNT_896_AC[100]  = {0};
uint32_t counter_896_AC = 0;

/********************************/
extern SPI_HandleTypeDef hspi3;
extern void Set_GCONF_Register(TMC5160STEPPER* stepper, DriverParameters* driver_params);
extern void Check_GSTAT_Register(TMC5160STEPPER* stepper);
extern void Check_IOIN_Register(TMC5160STEPPER* stepper, DriverParameters* driver_params);
extern void set_DRV_CONF_Register(TMC5160STEPPER* stepper, DriverParameters* motor_Driver_Params);
extern void set_GLOBALSCALER_Register(TMC5160STEPPER* stepper, DriverParameters* motor_Driver_Params);
extern void set_IHOLD_IRUN_Register(TMC5160STEPPER* stepper, DriverParameters* motor_Driver_Params);
extern void set_CHOPCONF_Register(TMC5160STEPPER* stepper, DriverParameters* motor_Driver_Params);
extern void set_PWMCONF_Register(TMC5160STEPPER* stepper, DriverParameters* motor_Driver_Params);
//extern stat_t set_RAMP(TMC5160STEPPER* stepper, DriverParameters* motor_Driver_Params);
//extern stat_t set_SW_MODE_Register(TMC5160STEPPER* stepper, DriverParameters* motor_Driver_Params);
extern void EnableSpreadCycle(TMC5160STEPPER* stepper, bool EnableStealthchop, DriverParameters* motor_Driver_Params);
//extern stat_t set_COOLCONF_Register(TMC5160STEPPER* stepper, DriverParameters* motor_Driver_Params);


static void  reset_to_trapezoidal_pos(TMC4361ATypeDef* tmc4361A);
// Helper macro - Access the chip object in the motion controller boards union
#define TMC4361A tmc4361A

// Translate motor number to TMC4361ATypeDef
// When using multiple ICs you can map them here
// => SPI Wrapper

void tmc4361A_readWriteArray(uint8_t channel, uint8_t *data, size_t length)
{
	HAL_GPIO_WritePin(SPI_TMC_CS_GPIO_Port, SPI_TMC_CS_Pin, GPIO_PIN_RESET);
	HAL_SPI_TransmitReceive(&hspi2, data, data, length, HAL_MAX_DELAY);
	HAL_GPIO_WritePin(SPI_TMC_CS_GPIO_Port, SPI_TMC_CS_Pin, GPIO_PIN_SET);


//	channelToSPI(channel)->readWriteArray(data, length);
}

static inline TMC4361ATypeDef* motorToIC(uint8_t motor)
{
	UNUSED(motor);

	return &TMC4361A;
}



// <= SPI Wrapper

void configCallback(TMC4361ATypeDef *tmc4361A, ConfigState state)
 {
 	uint8_t driver, dataLength;
 	uint32_t value;

 	// Setup SPI
 	switch(ID_TMC2130) /* same for TMC2130 2160 5160 */
 	{
 	case ID_TMC2130:
 	case ID_TMC2160:
 		driver = 0x0C;
 		dataLength = 0;
 		break;
 	case ID_TMC2660:
 		driver = 0x0B;
 		dataLength = 0;
 		break;
 	default:
 		driver = 0x0F;
 		dataLength = 40;
 		break;
 	}
 	value = 0x44400040 | (dataLength << 13) | (driver << 0);
 	tmc4361A_writeInt(tmc4361A, TMC4361A_SPIOUT_CONF, value);

 }


void TMC4361A_init(TMC4361ATypeDef* tmc4361A)
 {
 	tmc4361A_init(tmc4361A, 0, &tmcconfig , &tmc4361A_defaultRegisterResetState[0]);

 	tmc4361A_setCallback(tmc4361A, configCallback);


}

void TMC4361A_config(TMC4361ATypeDef* tmc4361A){
/* Need to configure basedon the object */
//	GPIO_Write(TMC4361A_NFREEZE_GPIO_Port, TMC4361A_NFREEZE_Pin, GPIO_HIGH);
//	GPIO_Write(TMC4361A_NRST_GPIO_Port,TMC4361A_NRST_Pin, GPIO_HIGH);
	/*setting NFREEZ and NRST pin of TMC4361A HIgh*/
	HAL_GPIO_WritePin(TMC4361A_NFREEZE_GPIO_Port, TMC4361A_NFREEZE_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(TMC4361A_NRST_GPIO_Port, TMC4361A_NRST_Pin, GPIO_PIN_SET);
}

 void tmc4361A_closed_loop_setup(TMC4361ATypeDef* tmc4361A) {
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_RAMPMODE,TMC4361A_OPERATION_MODE_MASK,TMC4361A_OPERATION_MODE_SHIFT,1); /* setting position mode */


	tmc4361A_writeInt(tmc4361A, TMC4361A_X_TARGET, 0);/* restting the target reg */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_AMAX,TMC4361A_SH_REG1_AMAX_MASK,TMC4361A_SH_REG1_AMAX_SHIFT,0x0FF020);
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_AMAX,TMC4361A_SH_REG2_DMAX_MASK,TMC4361A_SH_REG2_DMAX_SHIFT,0x0FF020);
	tmc4361A_writeInt(tmc4361A, TMC4361A_VBREAK, 0); /* Vbreak=0 to eliminate need of intermediate 6 point ramp */

	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_RAMPMODE,TMC4361A_RAMP_PROFILE_MASK,TMC4361A_RAMP_PROFILE_MASK,TMC4361A_RAMP_TRAPEZ);/* setting trapezoidal ramp */


	/* setting velocity VMAX 32 bits= 24+8 (24 bits integer part, 8 bits decimal places) */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_VMAX,TMC4361A_VMAX_MASK,TMC4361A_VMAX_SHIFT,0x00F00000);
	/* setting encoder direction ( inverting)*/
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_ENC_IN_CONF,TMC4361A_INVERT_ENC_DIR_MASK,TMC4361A_INVERT_ENC_DIR_SHIFT,1);
	/* two turns movement */
	tmc4361A_writeInt(tmc4361A, TMC4361A_X_TARGET, 0x00019000);

	/************* S-RAMP settings ******************/
	 // direct-a, direct-bow (acceleartion and bow values setting)
	TMC4361A_FIELD_WRITE(tmc4361A, TMC4361A_GENERAL_CONF, TMC4361A_DIRECT_ACC_VAL_EN_MASK, TMC4361A_DIRECT_ACC_VAL_EN_SHIFT,1);
	TMC4361A_FIELD_WRITE(tmc4361A, TMC4361A_GENERAL_CONF,  TMC4361A_DIRECT_BOW_VAL_EN_MASK, TMC4361A_DIRECT_BOW_VAL_EN_SHIFT,1);


//	 TMC4361A_send_data(0xA0,0x00000006); // S-Ramp + POS Mode
//	 TMC4361A_send_data(0xA4,0x079A8000); // VMAX = 400.000 pps

//	 TMC4361A_send_data(0xA8,0x00000200); // AMAX
//	 TMC4361A_send_data(0xA9,0x00000200); // DMAX

	 TMC4361A_send_data(0xAD,0x00000100); // bow1
	 TMC4361A_send_data(0xAE,0x00000100); // bow2
	 TMC4361A_send_data(0xAF,0x00000100); // bow3
	 TMC4361A_send_data(0xB0,0x00000100); // bow4

	 TMC4361A_send_data(0xE0,0x00250000); // emf_vmin =
	 TMC4361A_send_data(0xE1,0x00450000); // emf_vadd = -> emf_vmax =
	 TMC4361A_send_data(0xE2,0x00FFFFFF); // emf_vel0_timer
	 TMC4361A_send_data(0xE3,0x02000864); // enc vel filter settings


	 TMC4361A_send_data(0xDF,0x00000014); // cl_tolerance = 20
	 TMC4361A_send_data(0xDC,0x00010000); // cl_p = 1.0
	 TMC4361A_send_data(0xDA,0x000000C8); // cl_vlimit_p = 200
	 TMC4361A_send_data(0xDB,0x00000032); // cl_vlimit_i = 50
	 TMC4361A_send_data(0xDD,0x000003E8); // cl_vlimit_diclip = 1000
	 TMC4361A_send_data(0xDE,0x00100000); // cl_vlimit = 100.000 pps

	 TMC4361A_send_data(0x86,0x0032f064); // cl scaling values
	 TMC4361A_send_data(0x98,0x00001000); // cl_upscale
	 TMC4361A_send_data(0x99,0x00100000); // cl_dnscale

	 TMC4361A_send_data(0x87,0x0A400000); // cl with gamma correction and vlimit
	 TMC4361A_send_data(0x85,0x00000080); // cl scaling on


	 while(1){
	 // put your main code here, to run repeatedly:
	 TMC4361A_send_data(0xB7,0x00019000); // XTARGET = 100.000
	 while(1){
			current_position = tmc4361A_readInt(tmc4361A, TMC4361A_XACTUAL);
			encoder_position = tmc4361A_readInt(tmc4361A,TMC4361A_ENC_POS);
	 }
	 delay_us(3000000);
	 TMC4361A_send_data(0xB7,0x00000000); // XTARGET = 0
	 delay_us(3000000);
	 }

 }

 /* setting up the back emf beta and sramp setting for movement */

 void tmc4361A_closed_loop_calib(TMC4361ATypeDef* tmc4361A){
	 tmc4361A_writeInt(tmc4361A, TMC4361A_CL_GAMMA, 0x00FF00FF);
//	TMC4361A_send_data(0x9C,0x00FF00FF); // CL_BETA = CL_GAMMA = 255

	TMC4361A_send_data(0xDC,0x00010000); // cl_p = 1.0 /* need to check this parameter for recalibration */

	TMC4361A_send_data(0xDF,0x00000034); // cl_tolerance = 52

	reset_to_trapezoidal_pos(tmc4361A);

	/* setting velocity VMAX 32 bits= 24+8 (24 bits integer part, 8 bits decimal places) */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_VMAX,TMC4361A_VMAX_MASK,TMC4361A_VMAX_SHIFT,0x00F00000);
	/* setting encoder direction ( inverting)*/
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_ENC_IN_CONF,TMC4361A_INVERT_ENC_DIR_MASK,TMC4361A_INVERT_ENC_DIR_SHIFT,1);
	/* two turns movement */
	tmc4361A_writeInt(tmc4361A, TMC4361A_X_TARGET, 0x00019000);

//	/* going to full step position */
//	tmc4361A_writeInt(tmc4361A, TMC4361A_X_TARGET, 0x00000080);

	while(tmc4361A_readInt(tmc4361A, TMC4361A_VACTUAL) != 0);

	current_position = tmc4361A_readInt(tmc4361A, TMC4361A_XACTUAL);
	encoder_position = tmc4361A_readInt(tmc4361A,TMC4361A_ENC_POS);
	MSCNT_val = tmc4361A_readInt(tmc4361A, TMC4361A_MSCNT_RD);

	/* two turns movement */
	tmc4361A_writeInt(tmc4361A, TMC4361A_X_TARGET, 0x000); /* going back to zero */

	while(tmc4361A_readInt(tmc4361A, TMC4361A_VACTUAL) != 0);

	current_position = tmc4361A_readInt(tmc4361A, TMC4361A_XACTUAL);
	encoder_position = tmc4361A_readInt(tmc4361A,TMC4361A_ENC_POS);
	MSCNT_val = tmc4361A_readInt(tmc4361A, TMC4361A_MSCNT_RD);

//	 TMC4361A_send_data(0xD4,0x00009C40); // Encoder resolution = 40k/rev
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_ENC_IN_RES_WR,TMC4361A_ENC_IN_RES_MASK,TMC4361A_ENC_IN_RES_SHIFT,4096); /* Encoder resolution 4096 steps. rev */
	int32_t enc_const = TMC4361A_FIELD_READ(tmc4361A,TMC4361A_ENC_CONST_RD,TMC4361A_ENC_CONST_MASK,TMC4361A_ENC_CONST_SHIFT);

	if(enc_const!=0x190000){/* 25 (0x19) need to come for 4096/rev for 400step/rev motor */
			Error_Handler();
	}

	 TMC4361A_send_data(0x9C,0x00FF00FF); // CL_BETA = CL_GAMMA = 255

	 TMC4361A_send_data(0xA4,0x00100000); // slow velocity

	 TMC4361A_send_data(0xDC,0x00010000); // cl_p = 1.0

	 TMC4361A_send_data(0xB7,0x00000080); // move to full step position
	 while(tmc4361A_readInt(tmc4361A, TMC4361A_VACTUAL) != 0);
	current_position = tmc4361A_readInt(tmc4361A, TMC4361A_XACTUAL);
	encoder_position = tmc4361A_readInt(tmc4361A,TMC4361A_ENC_POS);
	MSCNT_val = tmc4361A_readInt(tmc4361A, TMC4361A_MSCNT_RD);
	int32_t test_register_val = tmc4361A_readInt(tmc4361A,TMC4361A_ENC_IN_CONF);


//	 TMC4361A_send_data(0x87,0x00400000); // turn on closed loop
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_ENC_IN_CONF,TMC4361A_REGULATION_MODUS_MASK,TMC4361A_REGULATION_MODUS_SHIFT,1);/*closed loop opration enable */
	 test_register_val = tmc4361A_readInt(tmc4361A,TMC4361A_ENC_IN_CONF);

	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_ENC_IN_CONF,TMC4361A_CL_CALIBRATION_EN_MASK,TMC4361A_CL_CALIBRATION_EN_SHIFT,1);/*closed loop calibration on*/
	 test_register_val = tmc4361A_readInt(tmc4361A,TMC4361A_ENC_IN_CONF);
	 UNUSED(test_register_val);

//	 TMC4361A_send_data(0x87,0x01400000); // turn on closed loop calibration
//	 test_register_val = tmc4361A_readInt(tmc4361A,TMC4361A_ENC_IN_CONF);

	 delay_us(100);
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_ENC_IN_CONF,TMC4361A_CL_CALIBRATION_EN_MASK,TMC4361A_CL_CALIBRATION_EN_SHIFT,0);/*closed calibration off */

//	 TMC4361A_send_data(0x87,0x00400000); // turn off closed loop calibration
//	 TMC4361A_send_data(0xA4,0x00000000); // v = 0
//	TMC4361A_send_data(0xE0,0x00250000); // emf_vmin =
//	 TMC4361A_send_data(0xE1,0x00450000); // emf_vadd = -> emf_vmax =
//
//	 TMC4361A_send_data(0xE2,0x00FFFFFF); // emf_vel0_timer
//	 TMC4361A_send_data(0xE3,0x02000864); // enc vel filter settings

//	 TMC4361A_send_data(0xDF,0x00000014); // cl_tolerance = 20
//	 TMC4361A_send_data(0xDC,0x00010000); // cl_p = 1.0
//	 TMC4361A_send_data(0xDA,0x000000C8); // cl_vlimit_p = 200
//	 TMC4361A_send_data(0xDB,0x00000032); // cl_vlimit_i = 50
//	 TMC4361A_send_data(0xDD,0x000003E8); // cl_vlimit_diclip = 1000
//	 TMC4361A_send_data(0xDE,0x00100000); // cl_vlimit = 100.000 pps
//
//	 TMC4361A_send_data(0x86,0x0032f064); // cl scaling values
//	 TMC4361A_send_data(0x98,0x00001000); // cl_upscale
//	 TMC4361A_send_data(0x99,0x00100000); // cl_dnscale
//
//	 TMC4361A_send_data(0x87,0x0A400000); // cl with gamma correction and vlimit
//	 TMC4361A_send_data(0x85,0x00000080); // cl scaling on

	 /* two turns movement */
	tmc4361A_writeInt(tmc4361A, TMC4361A_X_TARGET, 0x00019000);
	current_position = tmc4361A_readInt(tmc4361A, TMC4361A_XACTUAL);
	encoder_position = tmc4361A_readInt(tmc4361A,TMC4361A_ENC_POS);
	MSCNT_val = tmc4361A_readInt(tmc4361A, TMC4361A_MSCNT_RD);
	while(1){
		current_position = tmc4361A_readInt(tmc4361A, TMC4361A_XACTUAL);
		encoder_position = tmc4361A_readInt(tmc4361A,TMC4361A_ENC_POS);
		MSCNT_val = tmc4361A_readInt(tmc4361A, TMC4361A_MSCNT_RD);
	}

 }

 static void  reset_to_trapezoidal_pos(TMC4361ATypeDef* tmc4361A){


		TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_RAMPMODE,TMC4361A_OPERATION_MODE_MASK,TMC4361A_OPERATION_MODE_SHIFT,1); /* setting position mode */
		tmc4361A_writeInt(tmc4361A, TMC4361A_X_TARGET, 0);/* Resetting the target register */
		TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_AMAX,TMC4361A_SH_REG1_AMAX_MASK,TMC4361A_SH_REG1_AMAX_SHIFT,0x0FF020);
		TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_AMAX,TMC4361A_SH_REG2_DMAX_MASK,TMC4361A_SH_REG2_DMAX_SHIFT,0x0FF020);
		tmc4361A_writeInt(tmc4361A, TMC4361A_VBREAK, 0); /* Vbreak=0 to eliminate need of intermediate 6 point ramp */
		TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_RAMPMODE,TMC4361A_RAMP_PROFILE_MASK,TMC4361A_RAMP_PROFILE_MASK,TMC4361A_RAMP_TRAPEZ);/* setting trapezoidal ramp */



 }
 /*
  * This function will move the motor with basic ramp settings without closedloop operation, This function will makesure motor is working
  * and all the communication between TMC4361A and connected motor driver is correct.
  */
void tmc4361_movement_test(TMC4361ATypeDef* tmc4361A){

	/* moving with velocity profile */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_RAMPMODE,TMC4361A_OPERATION_MODE_MASK,TMC4361A_OPERATION_MODE_SHIFT,1); /* setting position mode */
//	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_RAMPMODE,0x3,0,0);/* setting no ramp */
	/* setting AMAX and DMAX  ; 24 bits=22+2
	 * (22 bits integer part, 2 bits decimal places)
	 * */
	tmc4361A_writeInt(tmc4361A, TMC4361A_X_TARGET, 0);/* resetting the target reg */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_AMAX,TMC4361A_SH_REG1_AMAX_MASK,TMC4361A_SH_REG1_AMAX_SHIFT,0x0FF020);
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_AMAX,TMC4361A_SH_REG2_DMAX_MASK,TMC4361A_SH_REG2_DMAX_SHIFT,0x0FF020);
	tmc4361A_writeInt(tmc4361A, TMC4361A_VBREAK, 0); /* Vbreak=0 to eliminate need of intermediate 6 point ramp */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_RAMPMODE,0x3,0,0);/* setting trapezoidal ramp */
	int32_t test_response = tmc4361A_readInt(tmc4361A, TMC4361A_RAMPMODE);
	UNUSED(test_response);

	/* setting velocity VMAX 32 bits= 24+8 (24 bits integer part, 8 bits decimal places) */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_VMAX,TMC4361A_VMAX_MASK,TMC4361A_VMAX_SHIFT,0x00100000);
	int32_t vmax = tmc4361A_readInt(tmc4361A, TMC4361A_VMAX);
	current_velocity = tmc4361A_readInt(tmc4361A, TMC4361A_VACTUAL);

	/* setting encoder direction ( inverting)*/
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_ENC_IN_CONF,TMC4361A_INVERT_ENC_DIR_MASK,TMC4361A_INVERT_ENC_DIR_SHIFT,1);
	/* two turns movement */
	tmc4361A_writeInt(tmc4361A, TMC4361A_X_TARGET, 0x00019000);
	int32_t loop_count = 0;
	UNUSED(loop_count);

	uint32_t mscount = 0;
	uint32_t ms_real_count = 0;
	uint8_t counting_flag_128 = 1;
	uint8_t counting_flag_384 = 1;
	uint8_t counting_flag_640 = 1;
	uint8_t counting_flag_896 = 1;
	while(1){
		UNUSED(current_velocity);
		UNUSED(vmax);
//		current_velocity = tmc4361A_readInt(tmc4361A, TMC4361A_VACTUAL);
//		current_position = tmc4361A_readInt(tmc4361A, TMC4361A_XACTUAL);
//		encoder_position = tmc4361A_readInt(tmc4361A,TMC4361A_ENC_POS);
//		int32_t target_pos = tmc4361A_readInt(tmc4361A,TMC4361A_X_TARGET);
//		MSCNT_val = tmc4361A_readInt(tmc4361A, TMC4361A_MSCNT_RD);


		MSCNT_real_vlues_buf[ms_real_count++] = MSCNT_val;
		if(MSCNT_val <= 129 && MSCNT_val >=128){
			if (counting_flag_128==0) continue;

			MSCNT_128_CC[counter_128_CC] = tmc4361A_readInt(tmc4361A, TMC4361A_ENC_POS_DEV_RD);

			counter_128_CC++;
			counting_flag_128 = 0;
			counting_flag_896 = 1;
		}

		else if(MSCNT_val <= 385 && MSCNT_val >= 384){
			if (counting_flag_384==0) continue;

			MSCNT_values_buf[mscount++] = MSCNT_val;

			MSCNT_384_CC[counter_384_CC] = tmc4361A_readInt(tmc4361A, TMC4361A_ENC_POS_DEV_RD);;
			counter_384_CC++;
			counting_flag_384 = 0;
			counting_flag_128 = 1;
		}

		else if(MSCNT_val <= 641 && MSCNT_val >= 640){
			if(counting_flag_640 == 0) continue;

			MSCNT_values_buf[mscount++] = MSCNT_val;

			MSCNT_640_CC[counter_640_CC] = tmc4361A_readInt(tmc4361A, TMC4361A_ENC_POS_DEV_RD);;
			counter_640_CC++;

			counting_flag_384 = 1;
			counting_flag_640 = 0;
			}

		else if(MSCNT_val <= 897 && MSCNT >= 896){

			if(counting_flag_896 == 0) continue;
			MSCNT_values_buf[mscount++] = MSCNT_val;

			MSCNT_896_CC[counter_896_CC] = tmc4361A_readInt(tmc4361A, TMC4361A_ENC_POS_DEV_RD);;
			counter_896_CC++;

			counting_flag_640 = 1	;
			counting_flag_896 = 0;
			}

//		if(current_velocity == 0){
//			break;
//		}
	}


//	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_VMAX,TMC4361A_VMAX_MASK,TMC4361A_VMAX_SHIFT,0x000);/* stopping the motor */
	/* reversing the motor */
	tmc4361A_writeInt(tmc4361A, TMC4361A_X_TARGET, 0);
	loop_count = 0;
	while(1){
			UNUSED(current_velocity);
			UNUSED(vmax);
			current_velocity = tmc4361A_readInt(tmc4361A, TMC4361A_VACTUAL);
			current_position = tmc4361A_readInt(tmc4361A, TMC4361A_XACTUAL);
			encoder_position = tmc4361A_readInt(tmc4361A,TMC4361A_ENC_POS);

			int32_t target_pos = tmc4361A_readInt(tmc4361A,TMC4361A_X_TARGET);
			UNUSED(target_pos);

			MSCNT_val = tmc4361A_readInt(tmc4361A, TMC4361A_MSCNT_RD);


			if(MSCNT_val == 128){
				if(counter_128_AC >=99) { counter_128_AC++;continue;}

				MSCNT_128_AC[counter_128_AC]  = tmc4361A_readInt(tmc4361A, TMC4361A_ENC_POS_DEV_RD);
				counter_128_AC++;
			}
			else if(MSCNT_val == 384){
				if(counter_384_AC >=99) { counter_384_AC++;continue;}

				MSCNT_384_AC[counter_384_AC]  = tmc4361A_readInt(tmc4361A, TMC4361A_ENC_POS_DEV_RD);
				counter_384_AC++;
			}
			else if(MSCNT_val == 640){
				if(counter_640_AC >=99)  { counter_640_AC++;continue;}

				MSCNT_640_AC[counter_640_AC]  = tmc4361A_readInt(tmc4361A, TMC4361A_ENC_POS_DEV_RD);
				counter_640_AC++;
			}
			else if(MSCNT_val == 896){
				if(counter_896_AC >=99) { counter_896_AC++;continue;}

				MSCNT_896_AC[counter_896_AC]  = tmc4361A_readInt(tmc4361A, TMC4361A_ENC_POS_DEV_RD);
				counter_896_AC++;
			}

//			if(loop_count >= 8){
//				break;
//			}
			if(current_velocity == 0){
							break;
						}
	}

	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_VMAX,TMC4361A_VMAX_MASK,TMC4361A_VMAX_SHIFT,0x00);
	/* chaning to position mode to stop */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_RAMPMODE,0x1,2,1); /* setting position mode to stop the motor */


/************* Working :) ***************/



}

void tmc4361_encoder_config(TMC4361ATypeDef* tmc4361A){
	int32_t test_response = tmc4361A_readInt(tmc4361A, TMC4361A_GENERAL_CONF);

	/*** General Config ***/
	/* setting asn incremental encoder as single ended(not differential) */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_GENERAL_CONF,TMC4361A_SERIAL_ENC_IN_MODE_MASK,TMC4361A_SERIAL_ENC_IN_MODE_SHIFT,0);
	/* setting ABN encoder as single ended(not differential) */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_GENERAL_CONF,TMC4361A_DIFF_ENC_IN_DISABLE_MASK,TMC4361A_DIFF_ENC_IN_DISABLE_SHIFT,1);

	/* TOdo:- Add testing of GENERAL_CONF register */
	if(( test_response = tmc4361A_readInt(tmc4361A, TMC4361A_GENERAL_CONF) )!= 0x7020){
		Error_Handler();
	}
	/** INPUT filtering **/
	/* setting input sample rate as 8MHZ = 16/2 ( as we are using 16MHz as a clk) */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_INPUT_FILT_CONF,TMC4361A_SR_ENC_IN_MASK,TMC4361A_SR_ENC_IN_SHIFT,2);
	/* filtering as two input bits that must have equal voltage levels to consider */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_INPUT_FILT_CONF,TMC4361A_FILT_L_ENC_IN_MASK,TMC4361A_FILT_L_ENC_IN_SHIFT,2);
	/* adding sampling frq to start pin */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_INPUT_FILT_CONF,TMC4361A_SR_S_MASK,TMC4361A_SR_S_SHIFT,4);
	/* setting filter length for the start pin */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_INPUT_FILT_CONF,TMC4361A_FILT_L_S_MASK,TMC4361A_FILT_L_S_SHIFT,5);
	if(tmc4361A_readInt(tmc4361A, TMC4361A_INPUT_FILT_CONF) != 0x00540022){
		Error_Handler();
	}

	test_response  = tmc4361A_readInt(tmc4361A, TMC4361A_GENERAL_CONF);


	/* setting SPI out  settings */

	/* setting timeout for CS pin high for NSCSDRV output as 8 cycles */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_SPIOUT_CONF,TMC4361A_SPI_OUT_BLOCK_TIME_MASK,TMC4361A_SPI_OUT_BLOCK_TIME_SHIFT,8);
	/* setting timeout for SPI HIGH and LOW cycles as 4 and 4 cycles*/
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_SPIOUT_CONF,TMC4361A_SPI_OUT_HIGH_TIME_MASK,TMC4361A_SPI_OUT_HIGH_TIME_SHIFT,4);
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_SPIOUT_CONF,TMC4361A_SPI_OUT_LOW_TIME_MASK,TMC4361A_SPI_OUT_LOW_TIME_SHIFT,4);

	/* setting as TMC2160 driver and working with step/dir signals ( not with current SPI datagrams ) */
//	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_SPIOUT_CONF,TMC4361A_SPI_OUTPUT_FORMAT_MASK,TMC4361A_SPI_OUTPUT_FORMAT_SHIFT,12);


	/* removing the status polling ( TMC4361A will send the automatic pulses to set the main registers in the motor driver )
	 * and setting up the timing requirement
	 * setting the connecteed motor drier ( TMC5160 = TMC2130)
	 *
	 */
	TMC4361A_send_data(0x84,0x84401FEC);


	test_response = tmc4361A_readInt(tmc4361A, TMC4361A_SPIOUT_CONF);
	if(test_response != 0x84401FEC){
		Error_Handler();
	}

//	writeRegister(cm.steppers[AXIS_U], GCONF, 0x00);


	TMC4361A_send_data(0xED,0x80);
	TMC4361A_send_data(0xEC,0x00); /* setting direct_mode = 0 (s/d mode will be on) */

	delay_us(1000);

//	writeRegister(cm.steppers[AXIS_U], CHOPCONF,0x00010223 );

	TMC4361A_send_data(0xED,0x000000EC);
	TMC4361A_send_data(0xEC,0x00010223); /*256 micrsteps, vsense = 0 Tbl = 36clock cyckes, spread cycle chopper, Hend = 1, Hstrt=2,Toff=3*/

	delay_us(1000);

//	writeRegister(cm.steppers[AXIS_U], IHOLD_IRUN, 0x50F1F );

	TMC4361A_send_data(0xED,0x90);
	TMC4361A_send_data(0xEC,0x50F1F); /* setting direct_mode = 0 (s/d mode will be on) */

	delay_us(1000);

	TMC4361A_send_data(0xA4,0x00000000); // v = 0
	TMC4361A_send_data(0xA1,0x00000000); // xactual = 0
	TMC4361A_send_data(0xB7,0x00000000); // xtarget = 0


	 /* Encoder configurations */
	/* EN_IN_CONF 0x07 (default 0x00000400 )*/
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_ENC_IN_CONF,TMC4361A_ENC_SEL_DECIMAL_MASK,TMC4361A_ENC_SEL_DECIMAL_SHIFT,0); /*Encoder constant represents a binary number */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_ENC_IN_CONF,TMC4361A_CLEAR_ON_N_MASK,TMC4361A_CLEAR_ON_N_SHIFT,0); /*ENC_POS is not set to ENC_RESET_VAL. */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_ENC_IN_CONF,TMC4361A_CLR_LATCH_CONT_ON_N_MASK,TMC4361A_CLR_LATCH_CONT_ON_N_SHIFT,1); /*ENC_POS is not set to ENC_RESET_VAL. */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_ENC_IN_CONF, TMC4361A_CLR_LATCH_ONCE_ON_N_MASK,TMC4361A_CLR_LATCH_ONCE_ON_N_SHIFT,0); /* Value of ENC_POS is not cleared and/or latched on the next N event */

	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_ENC_IN_CONF,TMC4361A_POL_N_MASK,TMC4361A_POL_N_SHIFT,1); /*Active polarity for N event is high active */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_ENC_IN_CONF,TMC4361A_N_CHAN_SENSITIVITY_MASK,TMC4361A_N_CHAN_SENSITIVITY_SHIFT,1); /*01 :N event triggers when N switches to active N event polarity */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_ENC_IN_CONF,TMC4361A_POL_A_FOR_N_MASK,TMC4361A_POL_A_FOR_N_SHIFT,0); /*A polarity has to be high for a valid N event */

	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_ENC_IN_CONF,TMC4361A_POL_B_FOR_N_MASK,TMC4361A_POL_B_FOR_N_SHIFT,1); /*B polarity has to be high for valid N event */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_ENC_IN_CONF,TMC4361A_IGNORE_AB_MASK,TMC4361A_IGNORE_AB_SHIFT,1); /*Polarities of A and B signals for a valid N event are ignored */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_ENC_IN_CONF,TMC4361A_LATCH_ENC_ON_N_MASK,TMC4361A_LATCH_ENC_ON_N_SHIFT,1); /*ENC_POS is latched to ENC_LATCH on every N event in case clr_latch_cont_on_n=1 */
	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_ENC_IN_CONF,TMC4361A_LATCH_X_ON_N_MASK,TMC4361A_LATCH_X_ON_N_SHIFT,1);/* XACTUAL is latched to X_LATCH */

	test_response = tmc4361A_readInt(tmc4361A, TMC4361A_ENC_IN_CONF);

	if(test_response != 0x00000F34){/* DEBUGGING TEST ( IT'S BETTER THAT PROGRAMMER AWARE OF EXPECTED DATA IN REGISTER TO AVOID MISMATECHED CONFIGURATION ) */
		Error_Handler();
	}

	/* STEP_CONF */
	TMC4361A_FIELD_WRITE(tmc4361A, TMC4361A_STEP_CONF,TMC4361A_FS_PER_REV_MASK,TMC4361A_FS_PER_REV_SHIFT,CLOSEDLOOP_MOTOR_FULL_STEPS_PER_REV);/* setting 400 Full steps per revolution */

	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_STEP_CONF, TMC4361A_MSTEP_PER_FS_MASK,TMC4361A_MSTEP_PER_FS_SHIFT,0);/* setting 256 microsteps steps per revolution(mandatory for closedloop operatoin */

	test_response = tmc4361A_readInt(tmc4361A, TMC4361A_STEP_CONF);
	if(test_response != 0x00FB1900){/* DEBUGGING TEST ( IT'S BETTER THAT PROGRAMMER AWARE OF EXPECTED DATA IN REGISTER TO AVOID MISMATECHED CONFIGURATION ) */
		Error_Handler();
	}

	/* encoder resolution */
	/* by setting encoder resolution it'll set the
	 *  encoder constant automatically in the same register
	 *   with 16 bit float number. it'll change the last four bits as 1/1000 number
	 *   if it can't fit any decimal number within 4 alloted bits (read the manual)
	 *
	 */

	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_ENC_IN_RES_WR,TMC4361A_ENC_IN_RES_MASK,TMC4361A_ENC_IN_RES_SHIFT,4096); /* Encoder resolution 4096 steps. rev */
	int32_t enc_const = TMC4361A_FIELD_READ(tmc4361A,TMC4361A_ENC_CONST_RD,TMC4361A_ENC_CONST_MASK,TMC4361A_ENC_CONST_SHIFT);

	if(enc_const!=0x190000){/* 25 (0x19) need to come for 4096/rev for 400step/rev motor */
		Error_Handler();
	}


	/* setting STEP and DIR lenght of the pulse */

	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_STP_LENGTH_ADD,TMC4361A_STP_LENGTH_ADD_MASK,TMC4361A_STP_LENGTH_ADD_SHIFT,2);

//	tmc4361A_writeInt(tmc4361A, TMC4361A_GENERAL_CONF, );

}

/*
 * This function used to find the compenstation values for the magnetic encdoers which generate sine wavbe type error
 * which can be compensated by using the ENC_COMP_XOFFSET, ENC_COMP_YOFFSET and ENC_COMP_AMPL.
 *
 * Here is the implementation
 * 1) Move the motor which equipped with encoder
 * 2) set encoder constrain correct values which match the X_ACTUAL position
 * 3) run the motor for one rotations and store the ENC_POS_DEV ( encoder position deviation)
 *    for all the  full step position values ( e.g. MSCNT = 128/384/640/896 ).
 * 4) run for 5 rotation and average the values, we'll end up with 400 values ( for 400 steps/rev motor )
 * 5) do like this for reverse direction  ( 5 rotations) and average like above
 * 6) Now average the values for both direction, we'll end up with 400 values where every values indicate the each step.
 * 7) find the minimum value in the average and it's index(it's step value).
 * e.g. [ -5 -7 8 -10 -120 -11 ....] , where -120 is minimum it's step value is 5.
 * 8) now find the maximum values . e.g. 8 ( in above example)
 * 9) so minimum triangle function is located at -120 at 5th step with maximum amplitude --> 8-(-120) = 128
 * 10) we need to use the micro stepping to feed into register (here 256 micro steps).
 * so triangle function is located at (30720 (120 * 256) , -120) with amplitude 128
 */
/*
stat_t TMC4361_Encoder_Triangular_wave_compensation(TMC4361ATypeDef* tmc4361A){
	tmc4361A_writeInt(tmc4361A, TMC4361A_ENC_POS, 0);
	tmc4361A_writeInt(tmc4361A, TMC4361A_XACTUAL, 0);
	tmc4361A_writeInt(tmc4361A, TMC4361A_X_TARGET, 0);

	current_position = tmc4361A_readInt(tmc4361A, TMC4361A_XACTUAL);
	encoder_position = tmc4361A_readInt(tmc4361A,TMC4361A_ENC_POS);

	if( current_position != encoder_position && current_position !=0){
		return STAT_ERROR;
	}

	tmc4361A_writeInt(tmc4361A, TMC4361A_X_TARGET, 5 * TMC4361_STEPS_PER_TURN); 5 turns movement

	while(1){
		current_velocity = tmc4361A_readInt(tmc4361A, TMC4361A_VACTUAL);
		current_position = tmc4361A_readInt(tmc4361A, TMC4361A_XACTUAL);
		encoder_position = tmc4361A_readInt(tmc4361A,TMC4361A_ENC_POS);
		int32_t target_pos = tmc4361A_readInt(tmc4361A,TMC4361A_X_TARGET);
		MSCNT_val = tmc4361A_readInt(tmc4361A, TMC4361A_MSCNT_RD);
		if(MSCNT_val == 128){

			MSCNT_CC[counter_128_CC] = tmc4361A_readInt(tmc4361A, TMC4361A_ENC_POS_DEV_RD);
			counter_128_CC+=4;
		}
		else if(MSCNT_val == 384){

			MSCNT_CC[counter_384_CC] = tmc4361A_readInt(tmc4361A, TMC4361A_ENC_POS_DEV_RD);;
			counter_384_CC+=4;
		}
		else if(MSCNT_val == 640){

			MSCNT_CC[counter_640_CC] = tmc4361A_readInt(tmc4361A, TMC4361A_ENC_POS_DEV_RD);;
			counter_640_CC+=4;
			}
		else if(MSCNT_val == 896){

			MSCNT_CC[counter_896_CC] = tmc4361A_readInt(tmc4361A, TMC4361A_ENC_POS_DEV_RD);;
			counter_896_CC+=4;
			}

		if(current_velocity == 0){
			break;
		}
	}


	 reversing the motor
		tmc4361A_writeInt(tmc4361A, TMC4361A_X_TARGET, 0);
	//	loop_count = 0;
		while(1){
				UNUSED(current_velocity);

				current_velocity = tmc4361A_readInt(tmc4361A, TMC4361A_VACTUAL);
				current_position = tmc4361A_readInt(tmc4361A, TMC4361A_XACTUAL);
				encoder_position = tmc4361A_readInt(tmc4361A,TMC4361A_ENC_POS);

				int32_t target_pos = tmc4361A_readInt(tmc4361A,TMC4361A_X_TARGET);

				MSCNT_val = tmc4361A_readInt(tmc4361A, TMC4361A_MSCNT_RD);


				if(MSCNT_val == 128){

					MSCNT_AC[counter_128_AC]  = tmc4361A_readInt(tmc4361A, TMC4361A_ENC_POS_DEV_RD);
					counter_128_AC+=4;
				}
				else if(MSCNT_val == 384){

					MSCNT_AC[counter_384_AC]  = tmc4361A_readInt(tmc4361A, TMC4361A_ENC_POS_DEV_RD);
					counter_384_AC+=4;
				}
				else if(MSCNT_val == 640){

					MSCNT_AC[counter_640_AC]  = tmc4361A_readInt(tmc4361A, TMC4361A_ENC_POS_DEV_RD);
					counter_640_AC+=4;
				}
				else if(MSCNT_val == 896){

					MSCNT_AC[counter_896_AC]  = tmc4361A_readInt(tmc4361A, TMC4361A_ENC_POS_DEV_RD);
					counter_896_AC+=4;
				}

	//			if(loop_count >= 8){
	//				break;
	//			}
				if(current_velocity == 0){
								break;
							}
		}

		TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_VMAX,TMC4361A_VMAX_MASK,TMC4361A_VMAX_SHIFT,0x00);
		 chaning to position mode to stop
		TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_RAMPMODE,0x1,2,1);  setting position mode to stop the motor


}

*/

void tmc4361A_conn_test(TMC4361ATypeDef* tmc4361A){

	tmc4361A_writeInt(tmc4361A, 0x4F, 0x52535400); // reset squirrel (need to do before anything)

	tmc4361A_writeInt(tmc4361A, TMC4361A_XACTUAL, 0x100);

	int32_t test_val = 0;

	test_val = tmc4361A_readInt(tmc4361A, TMC4361A_XACTUAL);

	if(test_val != 0x100){
		Error_Handler();
	}
}
void tmc4361A_test_IC(){
	TMC4361A_send_data(0xCF, 0x52535400);
	   TMC4361A_send_data(0xCF,0x52535400); // reset squirrel

	   // General setup of TMC4361 Motion Controller with TMC2130 stepper driver

	   TMC4361A_send_data(0xCF,0x52535400); // reset squirrel

		TMC4361A_send_data(0x83,0x00540022); // input filter: START and encoder pins
		TMC4361A_send_data(0x84,0x8440000d);

		TMC4361A_send_data(0x80,0x00007026); // direct-a, direct-bow
		TMC4361A_send_data(0x90,0x00060004); // Steplength

		TMC4361A_send_data(0xED,0x00000080); // Using cover datagram to write to GCONF of TMC2130:
		TMC4361A_send_data(0xEC,0x00012200); // diag1=index, pushpull, direct_mode = on --> SPI mode

		TMC4361A_send_data(0xED,0x00000090); // Using cover datagram to write to IHOLD_IRUN of TMC2130:
		TMC4361A_send_data(0xEC,0x00051905); // IHOLD = 29, IHOLDDELAY = 5, IRUN = 25

		TMC4361A_send_data(0xED,0x00000091); // Using cover datagram to write to TPOWERDOWN of TMC2130:
		TMC4361A_send_data(0xEC,0x0000000A); // TZEROWAIT = 10

		TMC4361A_send_data(0xED,0x00000094); // Using cover datagram to write to TCOOLTHRS of TMC2130:
		TMC4361A_send_data(0xEC,0x000000C8); // = 200

		TMC4361A_send_data(0xED,0x00000095); // Using cover datagram to write to TCOOLTHRS of TMC2130:
		TMC4361A_send_data(0xEC,0x00000032); // = 50

		TMC4361A_send_data(0xED,0x000000EE); // Using cover datagram to write to DCCTRL of TMC2130:
		TMC4361A_send_data(0xEC,0x00070025); //

		TMC4361A_send_data(0xED,0x000000F0); // Using cover datagram to write to PWMCONF of TMC2130:
		TMC4361A_send_data(0xEC,0x000404FF); // DCCTRLSG = 5, DC_TIME = 37

		TMC4361A_send_data(0xED,0x000000EC); // Using cover datagram to write to CHOPCONF of TMC2130:
		TMC4361A_send_data(0xEC,0x00010223); //

		TMC4361A_send_data(0xED,0x000000ED); // Using cover datagram to write to COOLCONF of TMC2130:
		TMC4361A_send_data(0xEC,0x0100a220); // OFF

		TMC4361A_send_data(0xA4,0x00000000); // v = 0
		TMC4361A_send_data(0xA1,0x00000000); // xactual = 0
		TMC4361A_send_data(0xB7,0x00000000); // xtarget = 0

		// Closed Loop calibration of TMC4361 Motion Controller

		TMC4361A_send_data(0xD4,0x00009C40); // Encoder resolution = 40k/rev

		TMC4361A_send_data(0x9C,0x00FF00FF); // CL_BETA = CL_GAMMA = 255

		TMC4361A_send_data(0xA0,0x00000004); // hold + position mode

		TMC4361A_send_data(0xA4,0x00100000); // slow velocity

		TMC4361A_send_data(0xDC,0x00010000); // cl_p = 1.0

		TMC4361A_send_data(0x87,0x00400000); // turn on closed loop

		TMC4361A_send_data(0xB7,0x00000080); // move to full step position

		TMC4361A_send_data(0x87,0x01400000); // turn on closed loop calibration

		TMC4361A_send_data(0x87,0x00400000); // turn off closed loop calibration

		TMC4361A_send_data(0xA4,0x00000000); // v = 0


		// Setup Closed Loop Operation
		TMC4361A_send_data(0xA0,0x00000006); // S-Ramp + POS Mode
		TMC4361A_send_data(0xA4,0x079A8000); // VMAX = 400.000 pps

		TMC4361A_send_data(0xA8,0x00000200); // AMAX
		TMC4361A_send_data(0xA9,0x00000200); // DMAX

		TMC4361A_send_data(0xAD,0x00000100); // bow1
		TMC4361A_send_data(0xAE,0x00000100); // bow2
		TMC4361A_send_data(0xAF,0x00000100); // bow3
		TMC4361A_send_data(0xB0,0x00000100); // bow4

		TMC4361A_send_data(0xE0,0x00250000); // emf_vmin =
		TMC4361A_send_data(0xE1,0x00450000); // emf_vadd = -> emf_vmax =

		TMC4361A_send_data(0xE2,0x00FFFFFF); // emf_vel0_timer
		TMC4361A_send_data(0xE3,0x02000864); // enc vel filter settings

		TMC4361A_send_data(0xDF,0x00000014); // cl_tolerance = 20
		TMC4361A_send_data(0xDC,0x00010000); // cl_p = 1.0
		TMC4361A_send_data(0xDA,0x000000C8); // cl_vlimit_p = 200
		TMC4361A_send_data(0xDB,0x00000032); // cl_vlimit_i = 50
		TMC4361A_send_data(0xDD,0x000003E8); // cl_vlimit_diclip = 1000
		TMC4361A_send_data(0xDE,0x00100000); // cl_vlimit = 100.000 pps

		TMC4361A_send_data(0x86,0x0032f064); // cl scaling values
		TMC4361A_send_data(0x98,0x00001000); // cl_upscale
		TMC4361A_send_data(0x99,0x00100000); // cl_dnscale

		TMC4361A_send_data(0x87,0x0A400000); // cl with gamma correction and vlimit
		TMC4361A_send_data(0x85,0x00000080); // cl scaling on


	while(1){

		 // put your main code here, to run repeatedly:
		TMC4361A_send_data(0xB7,0x00019000); // XTARGET = 100.000
		HAL_Delay(3000);
		TMC4361A_send_data(0xB7,0x00000000); // XTARGET = 0
		HAL_Delay(3000);
	}
 }


/*********************TMC4361 helper functions *************/

void TMC4361A_send_data(uint8_t address, uint32_t value){
	TMC4361A_write_datagram(&tmc4361A, address, BYTE(value, 3), BYTE(value, 2), BYTE(value, 1), BYTE(value, 0));
}

void TMC4361A_write_datagram(TMC4361ATypeDef *tmc4361A, uint8_t address, uint8_t x1, uint8_t x2, uint8_t x3, uint8_t x4)
{
	int32_t value;
	uint8_t data[5] = { address | TMC4361A_WRITE_BIT, x1, x2, x3, x4 };

	tmc4361A_readWriteArray(tmc4361A->config->channel, &data[0], 5);

	tmc4361A->status = data[0];

	value = ((uint32_t)x1 << 24) | ((uint32_t)x2 << 16) | (x3 << 8) | x4;

	// Write to the shadow register and mark the register dirty
	address = TMC_ADDRESS(address);
	tmc4361A->config->shadowRegister[address] = value;
	tmc4361A->registerAccess[address] |= TMC_ACCESS_DIRTY;
}


void tmc4361_intr_config(TMC4361ATypeDef* tmc4361A){
	/* setting up interrupt
	 * Todo:- Need to setup the interrupt after to avoid continuous polling of the cover datagram
	 */
		/**************************************************/
	//
	//	/* giving acces to reading 0x0E make interrupt clear */
	//	TMC4361A_FIELD_WRITE(tmc4361A,TMC4361A_EVENT_CLEAR_CONF,0xFFFFFFFF,0,0);
	//	TMC4361A_send_data(0x8D, 0x02000000);/* assinging COVER DONE as a INTR output */
	//	TMC4361A_send_data(0x0E, 0x00000000);/* clearing the interrupt */
	//	test_response = tmc4361A_readInt(tmc4361A, TMC4361A_INTR_CONF);
	//	test_response = tmc4361A_readInt(tmc4361A, TMC4361A_EVENTS);
	//	uint8_t test_intr = HAL_GPIO_ReadPin(TMC_INTR_GPIO_Port, TMC_INTR_Pin);
	//
	//	/* setting GCONF in the connected board with cover datagrams */
	//	TMC4361A_send_data(0xED,0x80);
	//	TMC4361A_send_data(0xEC,0x00); /* setting direct_mode = 0 (s/d mode will be on) */
	//	test_intr = HAL_GPIO_ReadPin(TMC_INTR_GPIO_Port, TMC_INTR_Pin);
	//	while((test_intr = HAL_GPIO_ReadPin(TMC_INTR_GPIO_Port, TMC_INTR_Pin)) == 0){
	//		TMC4361A_send_data(0x0E, 0x00000000);/* clearing the interrupt */
	//		test_intr = HAL_GPIO_ReadPin(TMC_INTR_GPIO_Port, TMC_INTR_Pin);
	//		test_response = tmc4361A_readInt(tmc4361A, TMC4361A_EVENTS);
	//		test_response = tmc4361A_readInt(tmc4361A, TMC4361A_EVENTS);
	//		test_response = tmc4361A_wriInt(tmc4361A, TMC4361A_EVENTS);
	//		test_response = tmc4361A_readInt(tmc4361A, TMC4361A_EVENT_CLEAR_CONF);
	//
	//		//interrupt checking
	//		test_intr = test_intr;
	//		TMC4361A_send_data(0xED,0x80);
	//		TMC4361A_send_data(0xEC,0x00); /* setting direct_mode = 0 (s/d mode will be on) */
	//	}
	//	/* interrupt clearing */
	//	TMC4361A_send_data(0x0E,0x00);
	//	test_intr = HAL_GPIO_ReadPin(TMC_INTR_GPIO_Port, TMC_INTR_Pin);

	/*****************************************/


}



