/*
 * TMCStepper.c
 *
 *  Created on: May 22, 2024
 *      Author: Ajith Pinninti
 */

#include "TMCStepper.h"

/* to enable the tmc5160 from tmc4361
 *
 * It'll enable all tmc5160 required registers fromt he TMC4361 communication channel
 * */
stat_t  TMC4361_TMC5160_begin(TMC4361ATypeDef* tmc4361A,TMC5160STEPPER* tmc5160 ){

	if((tmc4361A == NULL )|| (tmc5160 == NULL )) {

			return STAT_ERROR;
		}

	DriverParameters motor_Driver_Params = {0};

	LoadDriverParams(tmc5160, &motor_Driver_Params);
	tmc5160->init.is_ext_con = true;
	//tmc5160->init.ext_obj = tmc4361A;
	/*
	 * Setting GCONF register
	 */
	Set_GCONF_Register(tmc5160,&motor_Driver_Params);

	/*
	 * checking GSTAT register
	 */
	Check_GSTAT_Register(tmc5160);
	/*
	 * IFCNT, SLAVECONF registers disabled in SPI Mode
	 */
	/*
	 * checking IOIN register
	 */
	Check_IOIN_Register(tmc5160,&motor_Driver_Params);

	/*
	 * SHORT_CONF Short configuration has to done based on the MOSFET and Sense Resistor
	 *
	 */

	/*
	 * DRV_CONF need to tune based on the MOSFET we are using
	 */
	set_DRV_CONF_Register(tmc5160,&motor_Driver_Params);

	/*
	 * Global scaling of Motor current. This value is multiplied to the current scaling in order to adapt a drive to a certain motor type
	 */
//	set_GLOBALSCALER_Register(tmc5160, &motor_Driver_Params);

	/*
	 *IHOLD_IRUN – Driver current control
	 */

	set_IHOLD_IRUN_Register(tmc5160, &motor_Driver_Params);

	/*
	 * TPOWERDOWN
	 */

	writeRegister(tmc5160, TPOWERDOWN, 4096); //125msec time for next movement
	writeRegister(tmc5160, TZEROWAIT, 32); //500mSec

	/*
	 * TPWMTHRS, TCOOLTHRS, THIGH, Need to refer Again based on tuning of DCstep, CoolStep, StealthChop
	 */


	/*
	 * CHOPCONF – Chopper Configuration
	 */
	set_CHOPCONF_Register(tmc5160, &motor_Driver_Params);

/******************* Stall GUard and DCstep, cool step ***********/
	/*
	 * COOLCONF - Coolstep & Stall Guard configuration
	 */

	set_COOLCONF_Register(tmc5160, &motor_Driver_Params);
	/*
	 * TCOOLTHRS -
	 */
	writeRegister(tmc5160, TCOOLTHRS, 32); //32 is 3rps TSTEP value (Testing)

/***************************************************************/
	// Set initial PWM values
	set_PWMCONF_Register(tmc5160, &motor_Driver_Params);

	writeRegister(tmc5160, TPWMTHRS, 50);

	// use position mode
	set_TZEROWAIT_Register(tmc5160, &motor_Driver_Params);

//	/* Set SW_MODE settings ( for reference switch and stallguard2 )*/
	set_SW_MODE_Register(tmc5160, &motor_Driver_Params);

	/* Set RAMP settings */
	set_RAMP(tmc5160, &motor_Driver_Params);

	/* SpreadCycle Enabling */
	EnableSpreadCycle(tmc5160,true, &motor_Driver_Params);

	return STAT_OK;
}
