#ifndef TMC_5160_H
#define TMC_5160_H

#include "main.h"
#include <TMC5160_REGISTERS.h>
#include <stdint.h>
#include "Driver_Config.h"
#include "TMC4361A.h"

#define IC_VERSION 0x30
#define DEFAULT_F_CLK 12000000


typedef struct {
	RampMode currentRampMode; // Current ramp mode of the motor
	uint16_t uStepCount; // Microstep count
	DriverParameters motor_Driver_Params;
	DriverStatus driverStatus; // Current driver status
} TMC5160;

typedef struct {
	struct {

		uint16_t Axis;
		GPIO_TypeDef * CS_pin_port;
		SPI_HandleTypeDef* hspi;
		uint32_t CS_pin_num;
		uint8_t is_ext_con; /* indicate whether current stepper driver attached with external driver(e.g. TMC4361A) */
		TMC4361ATypeDef* ext_obj;/* external object of for stepper driver */
	}init;

	struct{
		uint32_t _fclk ;
		CHOPCONF_Register _chopConf;

		uint16_t _uStepCount;  // Number of microsteps per step
		uint32_t Steps_Per_mm;

		uint8_t WRITE_ACCESS;	//Register write access for spi / uart communication

		float vel_reg_const;
		float accel_reg_const;
	}Config;

	struct{
		RampMode _currentRampMode;

		uint8_t ShaftDir;/* 0 for clockwise
							1 for anticlockwise */

		uint8_t HomeDir; /* 1 for anticlock wise
							0 for clickwise */
		GCODE_UNIT MaxPos; /* in mm */
		GCODE_UNIT MinPos;
		GCODE_UNIT CurrentPos;
		GCODE_UNIT NextPos;

	}Motion;

	struct{
		float A1; //in mm/sec^2
		float AMAX;
		float DMAX;
		float D1;
		float V1; // initial
		float VMAX; // initial

	}Ramp;
	struct{
		bool Homed;
		bool _lastRegisterReadSuccess ;

	}Status;

}TMC5160STEPPER;


/* Debugging purpose remove or look into it for application layer stacking */
void _Stepper_CS_Enable(TMC5160STEPPER* stepper);
void _Stepper_CS_Disable(TMC5160STEPPER* stepper);

/****************************************************/


/* Start the motor driver using the specified parameters.
 * These should be tuned according to the power stage and motor used.
 * Look in the examples for a config wizard.
 * powerParams : power stage parameters
 * motorParams : motor current parameters
 * stepperDirection : normal / inverted
 */

TMC5160STEPPER* TMC5160Stepper( GPIO_TypeDef *pinCS_port, uint16_t pinCS_pin, uint16_t Axis, uint8_t is_ext_control);
/*
 * Load the required parameters for the specific Stepper motor based on the configuration file(main_config.h) we have given
 *
 *
 * if  MAINCONFIG not defined it'll load default config values to all the drivers
 *
 */
	bool LoadDriverParams(TMC5160STEPPER* stepper ,DriverParameters* motor_Driver_Params);


	/* Check if the last register read was successful. This should be checked whenever
	 a register read is used to take a decision.
	 Reasons for failure can be : data bus disconnected, transmission error (bad CRC), etc
	 This is mostly useful in UART mode.
	 */
	stat_t TMC5160_begin(TMC5160STEPPER* stepper );


	/* Check if the last register read was successful. This should be checked whenever
	 a register read is used to take a decision.
	 Reasons for failure can be : data bus disconnected, transmission error (bad CRC), etc
	 This is mostly useful in UART mode.
	 */
	bool isLastReadSuccessful(TMC5160STEPPER* stepper);

	/* Ramp mode selection :
			- Positioning mode : autonomous move to XTARGET using all A, D and V parameters.
			- Velocity mode : follows VMAX and AMAX. Call setMaxSpeed() AFTER switching to velocity mode.
			- Hold mode : Keep current velocity until a stop event occurs.
	*/
	void setRampMode(TMC5160STEPPER* stepper, RampMode mode);
	int32_t getCurrentPosition(TMC5160STEPPER* stepper); // Return the current internal position (steps)
	GCODE_UNIT getCurrentPosition_mm(TMC5160STEPPER* stepper); //retunr the current position in mm
	float getEncoderPosition(TMC5160STEPPER* stepper); // Return the current position according to the encoder counter (steps)
	float getLatchedPosition(TMC5160STEPPER* stepper);// Return the position that was latched on the last ref switch / encoder event (steps)
	float getLatchedEncoderPosition(TMC5160STEPPER* stepper);// Return the encoder position that was latched on the last encoder event (steps)
	GCODE_UNIT getTargetPosition(TMC5160STEPPER* stepper); // Get the target position (steps)
	float getCurrentSpeed(TMC5160STEPPER* stepper); // Return the current speed (steps / second)


	void setCurrentPosition(TMC5160STEPPER* stepper, GCODE_UNIT position, bool updateEncoderPos); // Set the current internal position (steps) and optionally update the encoder counter as well to keep them in sync.
	void setTargetPosition(TMC5160STEPPER* stepper, int64_t position);// Set the target position /!\ Set all other motion profile parameters before
	void setMaxSpeed(TMC5160STEPPER* stepper, GCODE_UNIT speed); // Set the max speed VMAX (steps/second)
	void setRampSpeeds(TMC5160STEPPER* stepper, int32_t transitionSpeed , int32_t MaxSpeed ); // Set the ramp start speed VSTART, ramp stop speed VSTOP, acceleration transition speed V1 (steps / second). /!\ Set VSTOP >= VSTART, VSTOP >= 0.1
	void setAcceleration(TMC5160STEPPER* stepper, uint32_t maxAccel);// Set the ramp acceleration / deceleration (steps / second^2)
	stat_t setAccelerations(TMC5160STEPPER* stepper, uint32_t maxAccel, uint32_t maxDecel, uint32_t startAccel, uint32_t finalDecel); // Set the ramp accelerations AMAX, DMAX, A1, D1 (steps / second^2) /!\ Do not set finalDecel to 0 even if transitionSpeed = 0
	void setRunHoldCurrent(TMC5160STEPPER* stepper,uint32_t irun, uint32_t ihold); // set the run current hold current (in RMS)
	void set_TZEROWAIT_Register(TMC5160STEPPER* stepper, DriverParameters* motor_Driver_Params);
	/* Motion Functions */

	/*
	 * Start and move the motor to VMAX with AMAX acceleration.
	 */
	void RunMotorVelocityMode(TMC5160STEPPER* stepper,int32_t Vmax,int32_t Amax);

	void StopMotorVelocityMode(TMC5160STEPPER* stepper);


	bool isTargetPositionReached(TMC5160STEPPER* stepper);  // Return true if the target position has been reached
	bool isTargetVelocityReached(TMC5160STEPPER* stepper);  // Return true if the target velocity has been reached

	void stop(TMC5160STEPPER* stepper); // Stop the current motion according to the set ramp mode and motion parameters. The max speed and start speed are set to 0 but the target position stays unchanged.

	void disable(TMC5160STEPPER* stepper); //Disable the driver, all bridges off
	void enable(TMC5160STEPPER* stepper); //Enable the driver

	DriverStatus getDriverStatus(TMC5160STEPPER* stepper);
	const char* getDriverStatusDescription(TMC5160STEPPER* stepper,DriverStatus st);

	/* Set the speeds (in steps/second) at which the internal functions and modes will be turned on or off.
	 * Below pwmThrs, "stealthChop" PWM mode is used.
	 * Between pwmThrs and highThrs, "spreadCycle" classic mode is used.
	 * Between coolThrs and highThrs, "spreadCycle" is used ; "coolStep" current reduction and "stallGuard" load measurement can be enabled.
	 * Above highThrs, "constant Toff" mode and fullstep mode can be enabled.
	 * See the TMC 5160 datasheet for details and optimization.
	 * Setting a speed to 0 will disable this threshold.
	 */
	void setModeChangeSpeeds(TMC5160STEPPER* stepper, float pwmThrs, float coolThrs, float highThrs);
	/* Set the encoder constant to match the motor and encoder resolutions.
	 * This function will determine if the binary or decimal mode should be used
	 * and return false if no exact match could be found (for example for an encoder
	 * with a resolution of 360 and a motor with 200 steps per turn). In this case
	 * the best approximation in decimal mode will be used.
	 *
	 * Params :
	 * 		motorSteps : the number of steps per turn for the motor
	 * 		encResolution : the actual encoder resolution (pulses per turn)
	 * 		inverted : whether the encoder and motor rotations are inverted
	 *
	 * Return :
	 * 		true if an exact match was found, false otherwise
	 */
	bool setEncoderResolution(TMC5160STEPPER* stepper, int32_t motorSteps, int32_t encResolution, bool inverted);

	/* Set the encoder constant to match the motor and encoder resolutions.
	 * This function will determine if the binary or decimal mode should be used
	 * and return false if no exact match could be found (for example for an encoder
	 * with a resolution of 360 and a motor with 200 steps per turn). In this case
	 * the best approximation in decimal mode will be used.
	 *
	 * Params :
	 * 		motorSteps : the number of steps per turn for the motor
	 * 		encResolution : the actual encoder resolution (pulses per turn)
	 * 		inverted : whether the encoder and motor rotations are inverted
	 *
	 * Return :
	 * 		true if an exact match was found, false otherwise
	 */
	void setEncoderIndexConfiguration(TMC5160STEPPER* stepper, ENCMODE_sensitivity_Values sensitivity, bool nActiveHigh, bool ignorePol, bool aActiveHigh, bool bActiveHigh);

	/* Configure the encoder N event context.
	 * Params :
	 * 		sensitivity : set to one of ENCODER_N_NO_EDGE, ENCODER_N_RISING_EDGE, ENCODER_N_FALLING_EDGE, ENCODER_N_BOTH_EDGES
	 * 		nActiveHigh : choose N signal polarity (true for active high)
	 * 		ignorePol : if true, ignore A and B polarities to validate a N event
	 * 		aActiveHigh : choose A signal polarity (true for active high) to validate a N event
	 * 		bActiveHigh : choose B signal polarity (true for active high) to validate a N event
	 */


	/* Enable/disable encoder and position latching on each encoder N event (on each revolution)
	 * The difference between the 2 positions can then be compared regularly to check
	 * for an external step loss.
	 */
	void setEncoderLatching(TMC5160STEPPER* stepper, bool enabled);

	/* Set maximum number of steps between internal position and encoder position
	 * before triggering the deviation flag.
	 * Set to 0 to disable. */
	void setEncoderAllowedDeviation(TMC5160STEPPER* stepper, int steps);

	/* Check if a deviation between internal pos and encoder has been detected */
	bool isEncoderDeviationDetected(TMC5160STEPPER* stepper );

	/* Clear encoder deviation flag (deviation condition must be handled before) */
	void clearEncoderDeviationFlag(TMC5160STEPPER* stepper);

	//TODO end stops and stallguard config functions ?

	/* Configure the integrated short protection. Check datasheet for details.
	 * - s2vsLevel : 4 (highest sensitivity) to 15 ; 6 to 8 recommended ; reset default 6
	 * - s2gLevel : 2 (highest sensitivity) to 15 ; 6 to 14 recommended ; reset default 6 ; increase at higher voltage
	 * - shortFilter : 0 to 3 ; reset default 1 ; increase in case of erroneous detection
	 * - shortDelay : 0 to 1 ; reset default 0
	 */
	void setShortProtectionLevels(TMC5160STEPPER* stepper, int s2vsLevel, int s2gLevel, int shortFilter, int shortDelay );



	/*
	 * Setting up registers with system default values
	 */

	void Set_GCONF_Register(TMC5160STEPPER* stepper, DriverParameters* driver_params);
	void Check_GSTAT_Register(TMC5160STEPPER* stepper);
	void Check_IOIN_Register( TMC5160STEPPER* stepper, DriverParameters* driver_params);
	void set_DRV_CONF_Register(TMC5160STEPPER* stepper,DriverParameters* motor_Driver_Params);
	void set_GLOBALSCALER_Register(TMC5160STEPPER* stepper, DriverParameters* motor_Driver_Params);
	void set_IHOLD_IRUN_Register(TMC5160STEPPER* stepper, DriverParameters* motor_Driver_Params);
	void set_CHOPCONF_Register(TMC5160STEPPER* stepper, DriverParameters* motor_Driver_Params);
	void set_PWMCONF_Register(TMC5160STEPPER* stepper,  DriverParameters* motor_Driver_Params);
	stat_t set_RAMP(TMC5160STEPPER* stepper, DriverParameters* motor_Driver_Params );
	stat_t set_SW_MODE_Register(TMC5160STEPPER* stepper, DriverParameters* motor_Driver_Params);
	void EnableSpreadCycle(TMC5160STEPPER* stepper,bool EnableStealthchop,DriverParameters* motor_Driver_Params);
	stat_t set_COOLCONF_Register(TMC5160STEPPER*  stepper,DriverParameters* motor_Driver_Params);



//	CHOPCONF_Register _chopConf = { 0 }; //CHOPCONF register (saved here to be restored when disabling / enabling driver)

	// Following §14.1 Real world unit conversion

	int32_t Vel_StepsToReg(TMC5160STEPPER* stepper, int32_t steps_per_sec);


	// v[Hz] = v[5160A] * ( f CLK [Hz]/2 / 2^23 )
	float speedToHz(TMC5160STEPPER* stepper,int32_t speedInternal);
	int32_t speedFromHz(TMC5160STEPPER* stepper,float speedHz);

	// Following §14.1 Real world unit conversions
	// a[Hz/s] = a[5160A] * f CLK [Hz]^2 / (512*256) / 2^24
	int32_t accelFromHz(TMC5160STEPPER* stepper,float accelHz);

	// See §12 Velocity based mode control
	int32_t thrsSpeedToTstep(TMC5160STEPPER* stepper,float thrsSpeed);

/*
 * Motion Functions
 */

/*
 * Moving to the absolute position based on the current Position
 */
void MoveTo(TMC5160STEPPER* stepper, GCODE_UNIT position_mm);
/*
 * Moving in relative motion wrt to current poistion
 */
void Move(TMC5160STEPPER* stepper, int32_t position_mm);
/*
 * Non blocking funcion for movement, use the NextPos paramter to move to the position
 * @ return
 * false : No movement is pending
 * true : Movement started
 */
stat_t run(TMC5160STEPPER* stepper);

/*
 * Check whether given motor is moving or not
 */
bool ismoving(TMC5160STEPPER* stepper);
/*
 *
 */
bool isvelzero(TMC5160STEPPER* stepper);
/*
 * Move motor with given speed and distance
 */
/*
 * Move motor with given speed and distance
 */
stat_t setRerverShaft(TMC5160STEPPER* stepper);

stat_t driveMotor(TMC5160STEPPER* stepper, GCODE_UNIT position_mm, GCODE_UNIT speed_mm, uint8_t distanceMode);
/*
 * Move multiple motors simultaneously with given speed and distances
 */
bool driveMotor_multiaxis(TMC5160STEPPER* steppers[],int32_t axes[], float targets[], float speed_mm, uint32_t axes_len);


/*
 * return the status of the rleft eference switch
 */
uint32_t getLefttReferenceStatus(TMC5160STEPPER* stepper);

/*
 * Return the status of the left reference switch
 */
uint32_t  getRightReferenceStatus(TMC5160STEPPER* stepper);
/* SPI interface : 
 * the TMC5160 SWSEL input has to be low (default state).
 */




uint32_t readRegister(TMC5160STEPPER* stepper, uint8_t address);	// addresses are from TMC5160.h
uint8_t  writeRegister(TMC5160STEPPER* stepper, uint8_t address, uint32_t data);
uint8_t  readStatus(TMC5160STEPPER* stepper );
uint8_t writeValue( TMC5160STEPPER* stepper, uint64_t data);

void _beginTransaction(TMC5160STEPPER* stepper );
void _endTransaction(TMC5160STEPPER* stepper );


/********** Status Sending **************/
void send_Error(TMC5160STEPPER* stepper,char* error);



#endif // TMC5160_H
