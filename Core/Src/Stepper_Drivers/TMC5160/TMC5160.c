
#include "Driver_Config.h"
#include "Motion_Parameters_Config.h"
#include <motion.h>
#include "../TMCStepper.h"
#include "util.h"


/********** Status Sending **************/
extern volatile uint8_t from_drive_part_flag;
void send_ResetStatus(TMC5160STEPPER* stepper);
void send_OverTempShortcircuit_Status(TMC5160STEPPER* stepper);
void send_UnderVoltage_Status(TMC5160STEPPER* stepper);
void send_DriverNotEnable_Status(TMC5160STEPPER* stepper);
void send_MismatchMotionController_error(TMC5160STEPPER* stepper);
void send_Reset_Status(TMC5160STEPPER* stepper);

void Send_Writing_Error(TMC5160STEPPER* stepper);


int32_t Vel_StepsToReg(TMC5160STEPPER* stepper, int32_t steps_per_sec);
int32_t Accel_StepsToReg(TMC5160STEPPER* stepper, int32_t steps_per_sec_2);

bool LoadDriverParams(TMC5160STEPPER* stepper ,DriverParameters* motor_Driver_Params){
memset(motor_Driver_Params, 0, sizeof(DriverParameters)); // Set all memory to zero

#ifndef MAINCONFIG

	motor_Driver_Params->PowerStageParameters.drvStrength = 2;
	motor_Driver_Params->PowerStageParameters.bbmTime = 0;
	motor_Driver_Params->PowerStageParameters.bbmClks = 4;


	 motor_Driver_Params->MotorParameters.GLOBALSCALER = 123; // Adapt to your driver and motor (check TMC5160 datasheet - "Selecting sense resistors")

	 motor_Driver_Params->MotorParameters.irun = 10; /* Motor run Current */
	 motor_Driver_Params->MotorParameters.ihold = 5; /* Standstill Current */

	 motor_Driver_Params->MotorParameters.freewheeling = FREEWHEEL_NORMAL;
	 motor_Driver_Params->MotorParameters.pwmOfsInitial = 41;
	 motor_Driver_Params->MotorParameters.pwmGradInitial = 23;
	 motor_Driver_Params->MotorParameters.filt_isense = 0b01;/*Hint: Increase setting if motor chopper noise occurs due to cross-coupling of both coils */

#else
	 	static uint32_t run_current_percentage[] = RUN_CURRENT;
	 	static uint16_t hold_current_percentage[] = HOLD_CURRENT;

		motor_Driver_Params->PowerStageParameters.drvStrength = 3;
		motor_Driver_Params->PowerStageParameters.bbmTime = 0;
		motor_Driver_Params->PowerStageParameters.bbmClks = 4;


		 motor_Driver_Params->MotorParameters.GLOBALSCALER = 123; // Adapt to your driver and motor (check TMC5160 datasheet - "Selecting sense resistors")
		 	 	 	 	 	 	 	 	 	 	 	 	 	 	 	// @ here we are set to make current range of 0 to 2A
		 motor_Driver_Params->MotorParameters.irun 	= (uint8_t)( (run_current_percentage[stepper->init.Axis] /100.0) * 31 ); /* Motor run Current ( 0 - 31 )*/
		 motor_Driver_Params->MotorParameters.ihold = (uint8_t)( (hold_current_percentage[stepper->init.Axis]/100.0) * 31 ); /* Standstill Current ( 0 - 31 )*/

		 motor_Driver_Params->MotorParameters.freewheeling = FREEWHEEL_NORMAL;
		 motor_Driver_Params->MotorParameters.pwmOfsInitial = 41;
		 motor_Driver_Params->MotorParameters.pwmGradInitial = 23;
		 motor_Driver_Params->MotorParameters.filt_isense = 0b11;//0b01/*Hint: Increase setting if motor chopper noise occurs due to cross-coupling of both coils */

		 motor_Driver_Params->MotionParameters.motordirection = 0; /* Default, can be chang buy user with M569 command */

		 static float accelerations[] = ACCELERATIONS;
		 static float max_position[] = MAXPOS;
		 static float min_position[] = MINPOS;

		 static uint32_t steps_per_milimeters[] = STEPS_PER_MILLIMITERS;
		 static uint32_t microsteps[]	= MICROSTEPS;

		 /* Motor parameters */

		 stepper->Ramp.A1 = accelerations[stepper->init.Axis];
		 stepper->Ramp.AMAX = stepper->Ramp.A1 * (0.6);
		 stepper->Ramp.DMAX = stepper->Ramp.AMAX * (1.1);/* deceleration can be more */
		 stepper->Ramp.D1	= stepper->Ramp.A1 * (1.1);

		 stepper->Motion.MaxPos = max_position[stepper->init.Axis];
		 stepper->Motion.MinPos = min_position[stepper->init.Axis];
		 stepper->Motion.HomeDir = 0; /* default clock wise homing direction */
		 stepper->Motion.ShaftDir = 0; /* default clock wise motor direction */
		 stepper->Config.Steps_Per_mm = steps_per_milimeters[stepper->init.Axis];
		 stepper->Config._uStepCount = microsteps[stepper->init.Axis];


#endif

	 return 1;
}

/*
 * Begin the TMC5160 stepper driver with the default values
 *
 * @ It'll load the values from the config file if defined. Otherwise it'll load
 *
 * motion : Select which type of motion want to use integrated or STEP/DIR
 * 	@currently support integrated only
 */
stat_t TMC5160_begin(TMC5160STEPPER* stepper )
{
	if(stepper == NULL){

		return STAT_ERROR;
	}

	DriverParameters motor_Driver_Params = {0};

	LoadDriverParams(stepper, &motor_Driver_Params);

	/*
	 * Setting GCONF register
	 */
	Set_GCONF_Register(stepper,&motor_Driver_Params);


	/*
	 * checking GSTAT register
	 */
	Check_GSTAT_Register(stepper);
	/*
	 * IFCNT, SLAVECONF registers disabled in SPI Mode
	 */
	/*
	 * checking IOIN register
	 */
	Check_IOIN_Register(stepper,&motor_Driver_Params);

	/*
	 * SHORT_CONF Short configuration has to done based on the MOSFET and Sense Resistor
	 *
	 */

	/*
	 * DRV_CONF need to tune based on the MOSFET we are using
	 */
	set_DRV_CONF_Register(stepper,&motor_Driver_Params);

	/*
	 * Global scaling of Motor current. This value is multiplied to the current scaling in order to adapt a drive to a certain motor type
	 */
	set_GLOBALSCALER_Register(stepper, &motor_Driver_Params);

	/*
	 *IHOLD_IRUN – Driver current control
	 */

	set_IHOLD_IRUN_Register(stepper, &motor_Driver_Params);

	/*
	 * TPOWERDOWN
	 */

	writeRegister(stepper, TPOWERDOWN, 18); // min should vbe TZEROWAIT/512 (e.g 8192/512 )
	writeRegister(stepper, TZEROWAIT, 8192); //250mS

	/*
	 * TPWMTHRS, TCOOLTHRS, THIGH, Need to refer Again based on tuning of DCstep, CoolStep, StealthChop
	 */


	/*
	 * CHOPCONF – Chopper Configuration
	 */
	set_CHOPCONF_Register(stepper, &motor_Driver_Params);

/******************* Stall GUard and DCstep, cool step ***********/
	/*
	 * COOLCONF - Coolstep & Stall Guard configuration
	 */

	set_COOLCONF_Register(stepper, &motor_Driver_Params);
	/*
	 * TCOOLTHRS -
	 */
	writeRegister(stepper, TCOOLTHRS, 32); //32 is 3rps TSTEP value (Testing)

/***************************************************************/
	// Set initial PWM values
	set_PWMCONF_Register(stepper, &motor_Driver_Params);

	writeRegister(stepper, TPWMTHRS, 50);

	// use position mode
	set_TZEROWAIT_Register(stepper, &motor_Driver_Params);

//	/* Set SW_MODE settings ( for reference switch and stallguard2 )*/
	set_SW_MODE_Register(stepper, &motor_Driver_Params);

	/* Set RAMP settings */
	set_RAMP(stepper, &motor_Driver_Params);

	/* SpreadCycle Enabling */
	EnableSpreadCycle(stepper,false, &motor_Driver_Params);

	return STAT_OK;
}


stat_t set_COOLCONF_Register(TMC5160STEPPER*  stepper,DriverParameters* motor_Driver_Params){

	COOLCONF_Register coolconf = {0};
	coolconf.fields.semin = 0; //coolstep turn off ( need to turn on)
	coolconf.fields.seup = 0;
	coolconf.fields.sedn = 0;
	coolconf.fields.seimin = 0;

	coolconf.fields.sgt = 19; // putting zero intially
	coolconf.fields.sfilt = 0; // Filtered Mode

	stat_t status = writeRegister(stepper, COOLCONF,coolconf.value);

	return status;

}

stat_t set_SW_MODE_Register(TMC5160STEPPER* stepper, DriverParameters* motor_Driver_Params){

	SW_MODE_Register SWMODE={0};

	SWMODE.fields.stop_l_enable = false; /* need to enable for homing switches */
	SWMODE.fields.stop_r_enable = false; /* Need to enable for homing right switch */
	SWMODE.fields.pol_stop_l = true; // LOW will stop the motor
	SWMODE.fields.pol_stop_r = true;
	SWMODE.fields.swap_lr = false;
	SWMODE.fields.latch_l_inactive = true;
	SWMODE.fields.latch_l_active = false;
	SWMODE.fields.latch_r_inactive = true;
	SWMODE.fields.latch_r_active = false;
	SWMODE.fields.en_latch_encoder = true;
	SWMODE.fields.sg_stop = true;
	SWMODE.fields.en_softstop = false;

	writeRegister(stepper, SW_MODE, SWMODE.value);
	SWMODE.value = readRegister(stepper, SW_MODE);

	return STAT_OK;
}
stat_t set_RAMP(TMC5160STEPPER* stepper, DriverParameters* motor_Driver_Params ){


	setRampMode(stepper,POSITIONING_MODE);


	setAccelerations(stepper, stepper->Ramp.AMAX * stepper->Config.Steps_Per_mm, stepper->Ramp.DMAX * stepper->Config.Steps_Per_mm, \
						stepper->Ramp.A1* stepper->Config.Steps_Per_mm, stepper->Ramp.D1 * stepper->Config.Steps_Per_mm);


	//Set default start, stop, threshold speeds.
	setRampSpeeds(stepper, 1 * stepper->Config.Steps_Per_mm, 3 * stepper->Config.Steps_Per_mm);


	//setting current poisition and target poistion as zero
	setCurrentPosition(stepper, 0,true);
	setTargetPosition(stepper, 0);
	while(ismoving(stepper)); /* wait if any movement occured */
	setTargetPosition(stepper, 0);

	return STAT_OK ; // newly added

}

void EnableSpreadCycle(TMC5160STEPPER* stepper,bool EnableStealthchop,DriverParameters* motor_Driver_Params){

	GCONF_Register gconf;
	gconf.value = readRegister(stepper, GCONF);
	gconf.fields.en_pwm_mode = EnableStealthchop; //disabling stealthchop

	CHOPCONF_Register chopconf;
//	chopconf.value = readRegister(stepper, CHOPCONF);
	chopconf.value = 0x10410150;

	chopconf.fields.toff = 5; // 4
	chopconf.fields.tbl = 1; // 1
	chopconf.fields.hstrt_tfd = 2;//7 (seeems smooth need to check again with this value)
	chopconf.fields.hend_offset = 1;//13

	writeRegister(stepper,GCONF, gconf.value);
	writeRegister(stepper, CHOPCONF, chopconf.value);
}

bool isLastReadSuccessful(TMC5160STEPPER* stepper)
{
	return stepper->Status._lastRegisterReadSuccess;
}

/*
 * irun = in mA
 * ihold - in percentage of irun (e.g. 30 means irun*30% )
 */

void setRunHoldCurrent(TMC5160STEPPER* stepper,uint32_t irun	, uint32_t ihold){

	irun  = ( (uint32_t)(((float)irun/DRIVER_MAX_RMS_CURRENT)*32) ) -1 ;
	irun  = (irun == 0 ) ? 1 : irun ;
	ihold = (uint32_t) ( irun * ((float)ihold/100) );
	ihold = ( ihold ==0 ) ? 1 : ihold;

	// set initial currents and delay


	IHOLD_IRUN_Register iholdrun = { 0 };
	iholdrun.fields.ihold = constrain(ihold, 0, 31);
	iholdrun.fields.irun  = constrain(irun, 0, 31) ;
	iholdrun.fields.iholddelay = (irun>17)? 7 : 14 ;
	writeRegister(stepper,IHOLD_IRUN, iholdrun.value);

}


void setRampMode(TMC5160STEPPER* stepper, RampMode mode)
{
	switch (mode)
	{
		case POSITIONING_MODE:
			writeRegister(stepper, RAMPMODE, POSITIONING_MODE_VAL);
			break;

		case VELOCITY_MODE:
			setMaxSpeed(stepper, 0); // There is no way to know if we should move in the positive or negative direction => set speed to 0.
			writeRegister(stepper, RAMPMODE, VELOCITY_MODE_POS_VAL);
			break;

		case HOLD_MODE:
			writeRegister(stepper, RAMPMODE, HOLD_MODE_VAL);
			break;
	}

	stepper->Motion._currentRampMode = mode;
}

uint16_t microsteps_map(uint16_t ms) {
	int result;
	  switch(ms) {
	    case 256: result = 0; break;
	    case 128: result = 1; break;
	    case  64: result = 2; break;
	    case  32: result = 3; break;
	    case  16: result = 4; break;
	    case   8: result = 5; break;
	    case   4: result = 6; break;
	    case   2: result = 7; break;
	    case   0: result = 8; break;

	    default: {

	    	result =0;
	    	send_Error(NULL, "Wrong microstepping value selected");
	    }
	  }
	  return result;
}


void setMicrostepping(TMC5160STEPPER* stepper){

}

int32_t getCurrentPosition(TMC5160STEPPER* stepper)
{
	if(stepper == NULL){
		return 0;
	}

	int32_t uStepPos = readRegister(stepper, XACTUAL);

//TODO : need to recheck as it will crash python process
	if ((uint32_t)(uStepPos) == 0xFFFFFFFF)
		return (int32_t)NAN;
	else
		return uStepPos ;
}

GCODE_UNIT getCurrentPosition_mm(TMC5160STEPPER* stepper){
	if(stepper== NULL)
		return 0;
	int32_t position = getCurrentPosition(stepper);
	return (GCODE_UNIT)position;///stepper->Config.Steps_Per_mm);
}

/* return status of right reference switch ( HIGH or LOW ( 1 or 0)) */
uint32_t  getRightReferenceStatus(TMC5160STEPPER* stepper){
	RAMP_STAT_Register ramp_stat = {0};
	ramp_stat.value= readRegister(stepper, RAMP_STAT);

	return ramp_stat.fields.status_stop_r;
}
/* Return status of left reference switch ( HIGH or LOW (1 or 0) ) */

uint32_t getLefttReferenceStatus(TMC5160STEPPER* stepper){
	RAMP_STAT_Register ramp_stat = {0};
	ramp_stat.value= readRegister(stepper, RAMP_STAT);


	return ramp_stat.fields.status_stop_l;
}



float getEncoderPosition(TMC5160STEPPER* stepper)
{
	int32_t uStepPos = readRegister(stepper, X_ENC);

	if ((uint32_t)(uStepPos) == 0xFFFFFFFF)
		return NAN;
	else
		return (float)uStepPos / (float)stepper->Config._uStepCount;
}

float getLatchedPosition(TMC5160STEPPER* stepper)
{
	int32_t uStepPos = readRegister(stepper, XLATCH);

	if ((uint32_t)(uStepPos) == 0xFFFFFFFF)
		return NAN;
	else
		return (float)uStepPos / (float)stepper->Config._uStepCount;
}

float getLatchedEncoderPosition(TMC5160STEPPER* stepper)
{
	int32_t uStepPos = readRegister(stepper, ENC_LATCH);

    return (uStepPos == -1) ? NAN : (float)uStepPos / (float)stepper->Config._uStepCount;
}


GCODE_UNIT getTargetPosition(TMC5160STEPPER* stepper)
{
    /* Read register value directly */
    int32_t uStepPos = readRegister(stepper, XTARGET);

    /* Check for invalid reading using direct comparison */
    return (uStepPos == -1) ? NAN : (GCODE_UNIT)uStepPos;
}

float getCurrentSpeed(TMC5160STEPPER* stepper)
{
	uint32_t data = readRegister(stepper, VACTUAL);

	if (data == 0xFFFFFFFF)
		return NAN;

	// Returned data is 24-bits, signed => convert to 32-bits, signed.
	if (bitRead(data, 23)) // highest bit set => negative value
		data |= 0xFF000000;

	return speedToHz(stepper,data);
}

void setCurrentPosition(TMC5160STEPPER* stepper, GCODE_UNIT position, bool updateEncoderPos)
{
//	writeRegister(stepper, XACTUAL, (int32_t)(position * (float)stepper->Config._uStepCount));
	writeRegister(stepper, XACTUAL, (int64_t)(position ));

	if (updateEncoderPos)
	{
		writeRegister(stepper, X_ENC, (int32_t)(position * (float)stepper->Config._uStepCount));
		clearEncoderDeviationFlag(stepper);
	}
}

void setTargetPosition(TMC5160STEPPER* stepper, int64_t position)
{
	writeRegister(stepper, XTARGET, (int64_t)(position));
}

void setMaxSpeed(TMC5160STEPPER* stepper, GCODE_UNIT speed)
{
	writeRegister(stepper, VMAX, fmin(0x7FFFFF, speedFromHz( stepper,fabs(speed)))); // VMAX : 23 bits

	if (stepper->Motion._currentRampMode == VELOCITY_MODE)
	{
		writeRegister(stepper, RAMPMODE, speed < 0.0f ? VELOCITY_MODE_NEG_VAL : VELOCITY_MODE_POS_VAL);
	}
}
/*
 * Setting up startspeed - VSTART, stopsSpeed - VSTOP, transitionSpeed - V_1
 * @ speed - steps/sec
 */
void setRampSpeeds(TMC5160STEPPER* stepper, int32_t transitionSpeed , int32_t MaxSpeed )
{
	 int32_t startSpeed = 0;
	 //int32_t stopSpeed = 10; // It should maintain 10 atleast
	 int32_t stopSpeed = transitionSpeed/4; // It should maintain 10 atleast

	stopSpeed = (abs(stopSpeed) < abs(startSpeed) ? abs(startSpeed): abs(stopSpeed)); // For universal use, set VSTOP ≥ VSTART.

	int32_t temp = Vel_StepsToReg(stepper, stopSpeed);
	writeRegister(stepper, VSTART, min(0x3FFFF, temp)); // VSTART : 18 bits

	temp = Vel_StepsToReg(stepper, MaxSpeed);
	writeRegister(stepper, VMAX, min(0x7FFFFF, temp )); // VMAX : 23 bits

	temp = Vel_StepsToReg(stepper, transitionSpeed);
	writeRegister(stepper, V_1, min(0xFFFFF, temp )); // V1 : 20 bits

	temp = Vel_StepsToReg(stepper, stopSpeed*2);
	writeRegister(stepper, VSTOP, min(0x3FFFF, temp )); // VSTOP : 18 bits
}

void setAcceleration(TMC5160STEPPER* stepper, uint32_t maxAccel)
{
	writeRegister(stepper, AMAX, min(0xFFFF, Accel_StepsToReg(stepper,abs(maxAccel)))); // AMAX, DMAX: 16 bits
	writeRegister(stepper, DMAX, min(0xFFFF, Accel_StepsToReg( stepper,abs(maxAccel))));
}

/*
 * Set the RAMP parameters
 * all ramp parameters in steps per sec^2 ( not in mm/sec^2)
 *
 */
stat_t setAccelerations(TMC5160STEPPER* stepper, uint32_t maxAccel, uint32_t maxDecel, uint32_t startAccel, uint32_t finalDecel)
{
	stat_t status = STAT_OK;
	if(finalDecel ==0 ) {
		finalDecel = startAccel;
		log_print("error:- D1 zero detected \r\n");
	}
	uint32_t temp = Accel_StepsToReg( stepper,abs(maxAccel));
	status = writeRegister(stepper, AMAX, min(0xFFFF,temp )); // AMAX, DMAX, A1, D1 : 16 bits

	temp = Accel_StepsToReg( stepper,abs(maxDecel));
	status = writeRegister(stepper, DMAX, min(0xFFFF, temp));

	temp = Accel_StepsToReg( stepper,abs(startAccel));
	status = writeRegister(stepper, A_1, min(0xFFFF, temp ));

	temp = Accel_StepsToReg( stepper,abs(finalDecel));
	status = writeRegister(stepper, D_1, min(0xFFFF, temp));

	return status;
}

bool isTargetPositionReached(TMC5160STEPPER* stepper)
{
	RAMP_STAT_Register rampStatus = {0};
	rampStatus.value = readRegister(stepper, RAMP_STAT);
	return rampStatus.fields.position_reached ? true : false;
}



/**
 * 
 * @see Datasheet rev 1.15, section 6.3.2.2 "RAMP_STAT - Ramp & Reference Switch Status Register".
 * @return true if the target velocity has been reached, false otherwise.
 */
bool isTargetVelocityReached(TMC5160STEPPER* stepper)
{
	RAMP_STAT_Register rampStatus = {0};
	rampStatus.value = readRegister(stepper, RAMP_STAT);
	return rampStatus.fields.velocity_reached ? true : false;
}

void stop(TMC5160STEPPER* stepper)
{
	// §14.2.4 Early Ramp Termination option b)
	writeRegister(stepper, VSTART, 0);
	writeRegister(stepper, VMAX, 0);
}

void disable(TMC5160STEPPER* stepper)
{
	CHOPCONF_Register chopconf = {0};
	chopconf.value = stepper->Config._chopConf.value;
	chopconf.fields.toff = 0;
	writeRegister(stepper, CHOPCONF, chopconf.value);
}

void enable(TMC5160STEPPER* stepper)
{
	writeRegister(stepper, CHOPCONF, stepper->Config._chopConf.value);
}

DriverStatus getDriverStatus(TMC5160STEPPER* stepper)
{
	GSTAT_Register gstat = {0};
	gstat.value = readRegister(stepper, GSTAT);
	DRV_STATUS_Register drvStatus = {0};
	drvStatus.value = readRegister(stepper, DRV_STATUS);

	if (gstat.fields.uv_cp)
		return CP_UV;
	if (drvStatus.fields.s2vsa)
		return S2VSA;
	if (drvStatus.fields.s2vsb)
		return S2VSB;
	if (drvStatus.fields.s2ga)
		return S2GA;
	if (drvStatus.fields.s2gb)
		return S2GB;
	if (drvStatus.fields.ot)
		return OT;
	if (gstat.fields.drv_err)
		return OTHER_ERR;
	if (drvStatus.fields.otpw)
		return OTPW;

	return OK;
}

const char* getDriverStatusDescription(TMC5160STEPPER* stepper,DriverStatus st)
{
	switch (st)
	{
		case OK: return "OK";
		case CP_UV: return "Charge pump undervoltage";
		case S2VSA: return "Short to supply phase A";
		case S2VSB: return "Short to supply phase B";
		case S2GA: return "Short to ground phase A";
		case S2GB: return "Short to ground phase B";
		case OT: return "Overtemperature";
		case OTHER_ERR: return "Other driver error";
		case OTPW: return "Overtemperature warning";
		default: break;
	}

	return "Unknown";
}

void setModeChangeSpeeds(TMC5160STEPPER* stepper, float pwmThrs, float coolThrs, float highThrs)
{
	writeRegister(stepper, TPWMTHRS, min(0xFFFFF, thrsSpeedToTstep(stepper, pwmThrs))); // 20 bits
	writeRegister(stepper, TCOOLTHRS, min(0xFFFFF, thrsSpeedToTstep(stepper,coolThrs)));
	writeRegister(stepper, THIGH, min(0xFFFFF, thrsSpeedToTstep(stepper,highThrs)));
}

bool setEncoderResolution(TMC5160STEPPER* stepper, int32_t motorSteps, int32_t encResolution, bool inverted)
{
	// See §22.2
	float factor = (float)motorSteps * (float)stepper->Config._uStepCount / (float)encResolution;

	// Check if the binary prescaler gives an exact match
	if ((int32_t)(factor * 65536.0f) * encResolution == motorSteps * stepper->Config._uStepCount * 65536)
	{
		ENCMODE_Register encmode = {0};
		encmode.value = readRegister(stepper, ENCMODE);
		encmode.fields.enc_sel_decimal = false;
		writeRegister(stepper, ENCMODE, encmode.value);

		int32_t encConst = (int32_t)(factor * 65536.0f);
		if (inverted)
			encConst = -encConst;
		writeRegister(stepper, ENC_CONST, encConst);

#if 0
		Serial.println("Using binary mode");
		Serial.print("Factor : 0x");
		Serial.print(encConst, HEX);
		Serial.print(" <=> ");
		Serial.println((float)(encConst) / 65536.0f);
#endif

		return true;
	}
	else
	{
		ENCMODE_Register encmode = {0};
		encmode.value = readRegister(stepper, ENCMODE);
		encmode.fields.enc_sel_decimal = true;
		writeRegister(stepper, ENCMODE, encmode.value);

		int integerPart = floor(factor);
		int decimalPart = (int)((factor - (float)integerPart) * 10000.0f);
		if (inverted)
		{
			integerPart = 65535 - integerPart;
			decimalPart = 10000 - decimalPart;
		}
		int32_t encConst = integerPart * 65536 + decimalPart;
		writeRegister(stepper, ENC_CONST, encConst);

#if 0
		Serial.println("Using decimal mode");
		Serial.print("Factor : 0x");
		Serial.print(encConst, HEX);
		Serial.print(" <=> ");
		Serial.print(integerPart);
		Serial.print(".");
		Serial.println(decimalPart);
#endif

		// Check if the decimal prescaler gives an exact match. Floats have about 7 digits of precision so no worries here.
		return ((int32_t)(factor * 10000.0f) * encResolution == motorSteps * (int32_t)stepper->Config._uStepCount * 10000);
	}
}

void setEncoderIndexConfiguration(TMC5160STEPPER* stepper, ENCMODE_sensitivity_Values sensitivity, bool nActiveHigh, bool ignorePol, bool aActiveHigh, bool bActiveHigh)
{
	ENCMODE_Register encmode = {0};
	encmode.value = readRegister(stepper, ENCMODE);

	encmode.fields.sensitivity = sensitivity;
	encmode.fields.pol_N = nActiveHigh;
	encmode.fields.ignore_AB = ignorePol;
	encmode.fields.pol_A = aActiveHigh;
	encmode.fields.pol_B = bActiveHigh;

	writeRegister(stepper, ENCMODE, encmode.value);
}

void setEncoderLatching(TMC5160STEPPER* stepper, bool enabled)
{
	ENCMODE_Register encmode = {0};
	encmode.value = readRegister(stepper, ENCMODE);

	encmode.fields.latch_x_act = true;
	encmode.fields.clr_cont = enabled;

	writeRegister(stepper, ENCMODE, encmode.value);
}

void setEncoderAllowedDeviation(TMC5160STEPPER* stepper, int steps)
{
	writeRegister(stepper, ENC_DEVIATION, min(0xFFFFF, steps * stepper->Config._uStepCount)); // 20 bits
}

bool isEncoderDeviationDetected(TMC5160STEPPER* stepper)
{
	ENC_STATUS_Register encStatus = {0};
	encStatus.value = readRegister(stepper, ENC_STATUS);
	return isLastReadSuccessful(stepper) && encStatus.fields.deviation_warn;
}


void clearEncoderDeviationFlag(TMC5160STEPPER* stepper)
{
	ENC_STATUS_Register encStatus = {0};
	encStatus.fields.deviation_warn = true;
	writeRegister(stepper, ENC_STATUS, encStatus.value);
}

void setShortProtectionLevels(TMC5160STEPPER* stepper, int s2vsLevel, int s2gLevel, int shortFilter, int shortDelay)
{
	SHORT_CONF_Register shortConf = {0};
	shortConf.fields.s2vs_level = constrain(s2vsLevel, 4, 15);
	shortConf.fields.s2g_level = constrain(s2gLevel, 2, 15);
	shortConf.fields.shortfilter = constrain(shortFilter, 0, 3);
	shortConf.fields.shortdelay = constrain(shortDelay, 0, 1);

	writeRegister(stepper, SHORT_CONF, shortConf.value);
}
/*
 * Vmax in steps per seconds
 *
 */
void RunMotorVelocityMode(TMC5160STEPPER* stepper,int32_t Vmax,int32_t Amax){

	uint32_t temp = Vel_StepsToReg(stepper, abs(Vmax) );
	writeRegister(stepper, VMAX, min(0x7FFFFF, temp)); // VMAX : 23 bits

	temp = Vel_StepsToReg(stepper, abs(Amax) );

	writeRegister(stepper, AMAX, min(0xFFFF,temp));


//	writeRegister(stepper, VMAX, fmin(0x7FFFFF, speedFromHz( stepper,fabs(Vmax)))); // VMAX : 23 bits
//	writeRegister(stepper, AMAX, min(0xFFFF, accelFromHz( stepper,fabs(Amax))));

	writeRegister(stepper, RAMPMODE, Vmax < 0.0f ? VELOCITY_MODE_NEG_VAL : VELOCITY_MODE_POS_VAL);

}

void StopMotorVelocityMode(TMC5160STEPPER* stepper){
	//Setting to VMAX to stop the motor in the velcity Mode
	writeRegister(stepper, VMAX, 0);
	//changing to position Mode by setting current position zero and target position is zero
	setCurrentPosition(stepper, 0, true);
	setTargetPosition(stepper, 0);
	setRampMode(stepper, POSITIONING_MODE);
	/* " vzero " flag will indicate whenever motor reached zero velocity */
}

/*
 * set the Target position based on the current position
 * @ need to call run to move the motor with desired changes
 */
void Move(TMC5160STEPPER* stepper, int32_t position_mm){

	stepper->Motion.CurrentPos = getCurrentPosition(stepper);
	stepper ->Motion.NextPos = stepper->Motion.CurrentPos + position_mm*stepper->Config.Steps_Per_mm;
}

/*
 * Moving to the absolute position based on the current Position
 * in mm
 */
void MoveTo(TMC5160STEPPER* stepper, GCODE_UNIT position_mm){
	stepper->Motion.NextPos = position_mm;
}

/*
 * Moving to absolutte position and take steps as input
 */

//stat_t MoveTo_steps(TMC5160STEPPER* stepper, int32_t position_in_steps){
//
//	stepper->Motion.NextPos = position_in_steps;
//	return STAT_OK;
//}
/*
 * Non blocking funcion for movement, use the NextPos paramter to move to the position
 * use move or moveTo to set the target position before calling run
 * @ return
 * false : No movement is pending
 * true : Movement started
 */
stat_t run(TMC5160STEPPER* stepper){

	setRampMode(stepper, POSITIONING_MODE);
	//setTargetPosition(stepper, stepper->Motion.NextPos* (stepper->Config.Steps_Per_mm) );/* Motor move automatically if target position not equal to actual position */
	setTargetPosition(stepper, stepper->Motion.NextPos);/* Motor move automatically if target position not equal to actual position */

	return STAT_OK;
}

bool isvelzero(TMC5160STEPPER* stepper){
	static RAMP_STAT_Register rampstat = {0};
	//int32_t current_speed;
	rampstat.value = readRegister(stepper, RAMP_STAT);
	//current_speed = getCurrentSpeed(stepper);
	return rampstat.fields.vzero; /* returns wheter current velocity zero or not */

}

bool ismoving(TMC5160STEPPER* stepper){
	vTaskSuspendAll();
	if(getTargetPosition(stepper) != getCurrentPosition(stepper)){
		xTaskResumeAll();
		return true;
	}
	else{
		xTaskResumeAll();
		return false;
	}
}

stat_t setRerverShaft(TMC5160STEPPER* stepper){
	GCONF_Register gconf;

	uint32_t val = readRegister(stepper, GCONF);
	gconf.value = val;
	gconf.fields.shaft = stepper->Motion.ShaftDir;// 1: Inverse motor direction
	/* Writing the gconf value */
	writeRegister(stepper, GCONF, gconf.value);

	if( readRegister(stepper, GCONF) != gconf.value){
		log_print("Driver not responding in shaft \r\n");
		return STAT_ERROR;
	}

	return STAT_OK;
}


/*
 * Move motor with given speed and distance
 * distanceMode
 * 0: Absolute Mode
 * 1: Incremental Mode
 */
stat_t driveMotor(TMC5160STEPPER* stepper, GCODE_UNIT position_mm, GCODE_UNIT speed_mm, cmDistanceMode distanceMode){

	/* Move the mentiond stepper motor to desired position with desired velocity */
	if(!stepper->Status.Homed)
		return STAT_AXIS_NOT_HOMED;

	position_mm = position_mm +( (distanceMode == ABSOLUTE_MODE)? 0: stepper->Motion.CurrentPos	); /* changing into absolute value */

	if(speed_mm == 0){
		speed_mm = 25600; //put some default value
	}

	int32_t speed_in_steps = speed_mm ;
	vTaskSuspendAll();
	setRampSpeeds(stepper, (int32_t) (speed_in_steps * (0.70)), (int32_t)( speed_in_steps) ); /* change transition velocity based on the response */
	MoveTo(stepper, position_mm);
	run(stepper);
	stepper->Motion.CurrentPos = position_mm;
	xTaskResumeAll();

	return STAT_OK;
}

/*
 *
 * need to handle the axes upto the negative numbers
 * axes_len = number of active stepper axis
 * targets -> in mm
 * spped_m -> in mm
 */
bool driveMotor_multiaxis(TMC5160STEPPER* steppers[],int32_t axes[], float targets[], float speed_mm, uint32_t axes_len){
	/* Take axes and targets and move simultaneously with desired speed speed_mm */
	for(uint32_t i=0;i<axes_len;i++){
		/* iterate through all the targets */
		/* find the axes that need to move concurrently */
		/* Create a function to move those */

	}
	return true;
}




/************* Private Function ( Not for User ) *********************/

/*
 * Setting GCONF Register
 */

void Set_GCONF_Register(TMC5160STEPPER* stepper, DriverParameters* driver_params){
	uint32_t val = readRegister(stepper, GCONF);
	GCONF_Register gconf = {0};

	gconf.value = val; /* Current Value */
	gconf.fields.recalibrate = 1; //1: Zero crossing recalibration during driver disable (via ENN or via TOFF setting)
	gconf.fields.faststandstill = 1; //Timeout for step execution until standstill detection:1: Short time: 2^18 clocks
									//	0: Normal time: 2^20 clocks
	gconf.fields.en_pwm_mode = 0 ; //Enable stealthChop PWM mode
	gconf.fields.multistep_filt = 1; //Enable step input filtering for StealthChop optimization with external step source (default=1)
	gconf.fields.shaft = driver_params->MotionParameters.motordirection; // 1: Inverse motor direction
	if(driver_params->MotionParameters.motionmode == Integrated_Motion_Controller ){
		// SD_MODE = 0
		gconf.fields.diag0_error = 0;
		gconf.fields.diag0_otpw = 0;
		gconf.fields.diag0_stall_step = 1; //0: DIAG0 outputs interrupt signal
										   //1: Enable DIAG0 as STEP output (half frequency,dual edge triggered) for external STEP/DIR driver
		gconf.fields.diag1_stall_dir = 0; /*0: DIAG1 outputs position compare signal
										1: Enable DIAG1 as DIR output for external STEP/DIR
										driver	 */
		gconf.fields.diag1_index = 0;
		gconf.fields.diag1_onstate = 0;
		gconf.fields.diag1_steps_skipped = 0;
	}
	else if(driver_params->MotionParameters.motionmode == STEP_DIR_Interface){ /* Current Firmware don't support this */
		// SD_MODE = 1
		gconf.fields.diag0_error = 0; //1: Enable DIAG0 active on driver errors: Over temperature (ot), short to
		gconf.fields.diag0_otpw = 0; // 1: Enable DIAG0 active on driver over temperature prewarning (otpw)
		gconf.fields.diag0_stall_step = 0; // 1: Enable DIAG0 active on motor stall (set TCOOLTHRS before using this feature)
		gconf.fields.diag1_stall_dir = 0; /* 1: Enable DIAG1 active on motor stall (set
										TCOOLTHRS before using this feature)  */
		gconf.fields.diag1_index = 0; /* 1: Enable DIAG1 active on index position (microstep look up table position 0) */
		gconf.fields.diag1_steps_skipped = 0;
	}
	gconf.fields.diag0_int_pushpull = 1; // 1: Enable SWN_DIAG0 push pull output (active high
	gconf.fields.diag1_poscomp_pushpull = 1; // 1: Enable SWP_DIAG1 push pull output (active high)
	gconf.fields.small_hysteresis = 0; //0: Hysteresis for step frequency comparison is 1/16
	gconf.fields.stop_enable = 0;  /*1: Emergency stop: ENCA_DCIN stops the sequencer when tied high (no steps become executed by the sequencer, motor goes to standstill state */
	gconf.fields.direct_mode = 0; /*
									1: Motor coil currents and polarity directly programmed via serial interface: Register XTARGET
									(0x2D) specifies signed coil A current (bits 8..0) and coil B current (bits 24..16). In this mode, the
									current is scaled by IHOLD setting. Velocity based current regulation of StealthChop is not available
									in this mode. The automatic StealthChop current regulation will work only for low stepper motor velocities
									 */
	gconf.fields.test_mode = 0;	/*Hint: Not for user, set to 0 for normal operation! */

	/* Writing the gconf value */
	writeRegister(stepper, GCONF, gconf.value);

	/* reading motor driver inputs (debugginhg )*/

	uint16_t debug_temp = 100;
	debug_temp = readRegister(stepper, IO_INPUT_OUTPUT);

	/*******************************/
	if( ( debug_temp =  readRegister(stepper, GCONF) ) != gconf.value){

//		Error_Handler();  /* reactivate again after succesful module adaption */

	}
}
/*
 *Checking GSTAT error status
 */
void Check_GSTAT_Register(TMC5160STEPPER* stepper){

	uint32_t val = readRegister(stepper, GSTAT);
	( val & (1<<0) ) ? send_Reset_Status(stepper): 0;
	( val & (1<<1) ) ? send_OverTempShortcircuit_Status(stepper): 0;
	( val & (1<<2) ) ? send_UnderVoltage_Status(stepper) :0 ;

	/* Clear the reset and charge pump undervoltage flags */
	GSTAT_Register gstat = { 0 };
	gstat.fields.reset = true;
	gstat.fields.uv_cp = true;
	writeRegister( stepper, GSTAT, gstat.value);

}
void Check_IOIN_Register( TMC5160STEPPER* stepper, DriverParameters* driver_params){
	uint32_t val = readRegister(stepper, IO_INPUT_OUTPUT);
	( val & (1<<4) ) ? send_DriverNotEnable_Status(stepper) : 0; /* Checking SDMODE IO status */
	if(driver_params->MotionParameters.motionmode == Integrated_Motion_Controller){
		( val & (1<<6) ) ? send_MismatchMotionController_error(stepper):0;
	}
	else if(driver_params->MotionParameters.motionmode == STEP_DIR_Interface){
		( val & (1<<6) ) ? 0: send_MismatchMotionController_error(stepper);
	}
}

void set_DRV_CONF_Register(TMC5160STEPPER* stepper,DriverParameters* motor_Driver_Params){
	//'W' only
	DRV_CONF_Register drvConf = { 0 };
	drvConf.fields.drvstrength = constrain(motor_Driver_Params->PowerStageParameters.drvStrength, 0, 3);
	drvConf.fields.bbmtime = constrain(motor_Driver_Params->PowerStageParameters.bbmTime, 0, 24);
	drvConf.fields.bbmclks = constrain(motor_Driver_Params->PowerStageParameters.bbmClks, 0, 15);
	drvConf.fields.otselect = 1; // 143 C temperature
	drvConf.fields.drvstrength = 0b10;
	drvConf.fields.filt_isense = motor_Driver_Params->MotorParameters.filt_isense; /* Hint: Increase setting if motor chopper noise occurs due to cross-coupling of both coils.*/
	writeRegister(stepper,DRV_CONF, drvConf.value);

}

void set_GLOBALSCALER_Register(TMC5160STEPPER* stepper, DriverParameters* motor_Driver_Params){

	writeRegister(stepper,GLOBAL_SCALER, constrain(motor_Driver_Params->MotorParameters.GLOBALSCALER, 32, 256));
}

void set_IHOLD_IRUN_Register(TMC5160STEPPER* stepper, DriverParameters* motor_Driver_Params){
	// set initial currents and delay
	IHOLD_IRUN_Register iholdrun = { 0 };
	iholdrun.fields.ihold = constrain(motor_Driver_Params->MotorParameters.ihold, 0, 31);
	iholdrun.fields.irun = constrain(motor_Driver_Params->MotorParameters.irun, 0, 31);
	iholdrun.fields.iholddelay = 7;
	writeRegister(stepper,IHOLD_IRUN, iholdrun.value);
}

void set_CHOPCONF_Register(TMC5160STEPPER* stepper, DriverParameters* motor_Driver_Params){

	/* note:- some settings may change again
	 * in EnableSpreadCycle() function, change settings there for chopper parameters
	 */

	CHOPCONF_Register chopconf = {0};
	chopconf.value = 0x10410150;

//	chopconf.fields.diss2vs = false; // Short to VS protection is on
//	chopconf.fields.diss2g = false;// Short to GND protection is on

	if(motor_Driver_Params->MotionParameters.motionmode == STEP_DIR_Interface) {
		chopconf.fields.dedge = 0; //Disabling double edge sensitivity
		chopconf.fields.intpol = 1; //MRES interpolated to 256 micro steps
		chopconf.fields.mres =  microsteps_map(stepper->Config._uStepCount);; // micro stepping set
	}
	else{ // Integrated_Motion_Controller
		chopconf.fields.mres = microsteps_map(stepper->Config._uStepCount);
	}

//	chopconf.fields.tpfd = 5;
	chopconf.fields.tbl = 0b10;
//	chopconf.fields.chm = 0; //Spread Cycle
	chopconf.fields.hstrt_tfd = 4; /* previous 4 Need to tune HSTRT  yet*/
	chopconf.fields.hend_offset = 2;
	chopconf.fields.toff = 5; // previous 5 ( 3)

	writeRegister(stepper, CHOPCONF,chopconf.value);
	if(chopconf.value != readRegister(stepper,CHOPCONF)){
//		Send_Writing_Error(stepper); /* disabling some time */
	}

}

void set_PWMCONF_Register(TMC5160STEPPER* stepper,  DriverParameters* motor_Driver_Params){
	PWMCONF_Register pwmconf = { 0 };
	pwmconf.value = 0xC40C001E; //Reset default

	pwmconf.fields.pwm_autoscale = false; //just to set OFS and GRAD initial values
	if (stepper->Config._fclk > DEFAULT_F_CLK)
		pwmconf.fields.pwm_freq = 0;
	else
		pwmconf.fields.pwm_freq = 0b01; // recommended : 35kHz with internal typ. 12MHZ clock. 0b01 => 2/683 * f_clk

	pwmconf.fields.pwm_grad = motor_Driver_Params->MotorParameters.pwmGradInitial;
	pwmconf.fields.pwm_ofs = motor_Driver_Params->MotorParameters.pwmOfsInitial;
	pwmconf.fields.freewheel = motor_Driver_Params->MotorParameters.freewheeling;
	writeRegister( stepper,PWMCONF, pwmconf.value);

	pwmconf.fields.pwm_autograd = true;
	pwmconf.fields.pwm_autoscale = true;
	pwmconf.fields.pwm_reg = 8; // default 4
	pwmconf.fields.pwm_lim = 7 ;// don't go less than 5
	writeRegister( stepper,PWMCONF, pwmconf.value);
}

void set_TZEROWAIT_Register(TMC5160STEPPER* stepper, DriverParameters* motor_Driver_Params){
	/* Setting parameter based on the application */

	uint16_t tzeroval = (motor_Driver_Params->MotionParameters.tzerowait) * (stepper->Config._fclk/(512*1000));

	writeRegister(stepper, TZEROWAIT, tzeroval);


}

/*
 *
 * ***** Sending Status with serial / Wi-fi / CAN  ******
 *
 */

void send_Error(TMC5160STEPPER* stepper,char* error){
	/* Send the error string to UART */

	if(stepper == NULL){

	}
//	log_print(error);
}

void send_ResetStatus(TMC5160STEPPER* stepper){
	/*
	 * Send as RESET happened
	 */

}

void send_OverTempShortcircuit_Status(TMC5160STEPPER*  stepper){
	/*
	 * Send as Short Circuit/ Over temperature Detected
	 */
}

void send_UnderVoltage_Status(TMC5160STEPPER* stepper){
	/*
	 * Send as UnderVoltage on the Charge Pump. THe Driver disable underVoltage
	 */
}
void send_DriverNotEnable_Status(TMC5160STEPPER* stepper){
	/*
	 * Send Driver Enable not High Signal
	 */
}
void send_MismatchMotionController_error(TMC5160STEPPER* stepper){
	/*
	 *
	 */
}
void send_Reset_Status(TMC5160STEPPER*  stepper){
	/*
	 *Send as registers get reset
	 */
}

void Send_Writing_Error(TMC5160STEPPER* stepper){
	/*
	 * Reading value after writing is mismatched
	 * Chance of wrong register writing or driver SPI not responding
	 */

	Error_Handler();
}


// Following §14.1 Real world unit conversions
// v[Hz] = v[5160A] * ( f CLK [Hz]/2 / 2^23 )
float speedToHz(TMC5160STEPPER* stepper,int32_t speedInternal) { return ((float)speedInternal * (float)stepper->Config._fclk / (float)(1ul << 24) / (float)stepper->Config._uStepCount); }

int32_t Vel_StepsToReg(TMC5160STEPPER* stepper, int32_t steps_per_sec){
	/*
	 * steps_per_sec/microsteps = microsteps/sec
	 *
	 */
//	return (int32_t)(  steps_per_sec/stepper->Config._uStepCount  / stepper->Config.vel_reg_const );
	return (int32_t)(  steps_per_sec / stepper->Config.vel_reg_const );
}

int32_t Accel_StepsToReg(TMC5160STEPPER* stepper, int32_t steps_per_sec_2){

//	return (int32_t)( (steps_per_sec_2 / (float)stepper->Config._uStepCount) / stepper->Config.accel_reg_const) ;
	return (int32_t)( (steps_per_sec_2 ) / stepper->Config.accel_reg_const ) ;
}

int32_t speedFromHz(TMC5160STEPPER* stepper,float speedHz) { return (int32_t)( speedHz / ((float)stepper->Config._fclk / (float)(1ul << 24)) * (float)stepper->Config._uStepCount); }
// Following §14.1 Real world unit conversions
// a[Hz/s] = a[5160A] * f CLK [Hz]^2 / (512*256) / 2^24
int32_t accelFromHz(TMC5160STEPPER* stepper,float accelHz) {
	return (int32_t)(accelHz / ((float)stepper->Config._fclk * (float)stepper->Config._fclk / (512.0*256.0) / (float)(1ul<<24)) * (float)stepper->Config._uStepCount);

}



// See §12 Velocity based mode control
int32_t thrsSpeedToTstep(TMC5160STEPPER* stepper,float thrsSpeed) { return thrsSpeed != 0.0 ? (int32_t)constrain((float)stepper->Config._fclk / (thrsSpeed * 256.0), 0, 1048575) : 0; }





