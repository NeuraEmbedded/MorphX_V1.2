
#ifndef TMC5160_REG
#define TMC5160_REG

#include <stdint.h>

#define DEFAULT_powerstageparameters  {.drvStrength = 2,.bbmTime = 0,.bbmClks = 4}
#define DEFAULT_MotorParameters { . globalScaler = 32, .irun = 16, .ihold = 0, \
								   .freewheeling = FREEWHEEL_NORMAL,.pwmOfsInitial = 30,\
								   .pwmGradInitial = 0 }



#define DEFAULT_DriverParameters { .MotorParameters = DEFAULT_MotorParameters,\
								   .PowerStageParameters = DEFAULT_powerstageparameters \
									}



  /* Register addresses */
  enum {
    /* General configuration registers */
    GCONF             = 0x00, // Global configuration flags
    GSTAT             = 0x01, // Global status flags
    IFCNT             = 0x02, // UART transmission counter
    SLAVECONF         = 0x03, // UART slave configuration
    IO_INPUT_OUTPUT   = 0x04, // Read input / write output pins
    X_COMPARE         = 0x05, // Position comparison register
    OTP_PROG          = 0x06, // OTP programming register
    OTP_READ          = 0x07, // OTP read register
    FACTORY_CONF      = 0x08, // Factory configuration (clock trim)
    SHORT_CONF        = 0x09, // Short detector configuration
    DRV_CONF          = 0x0A, // Driver configuration
    GLOBAL_SCALER     = 0x0B, // Global scaling of motor current
    OFFSET_READ       = 0x0C, // Offset calibration results

    /* Velocity dependent driver feature control registers */
    IHOLD_IRUN        = 0x10, // Driver current control
    TPOWERDOWN        = 0x11, // Delay before power down
    TSTEP             = 0x12, // Actual time between microsteps
    TPWMTHRS          = 0x13, // Upper velocity for stealthChop voltage PWM mode
    TCOOLTHRS         = 0x14, // Lower threshold velocity for switching on smart energy coolStep and stallGuard feature
    THIGH             = 0x15, // Velocity threshold for switching into a different chopper mode and fullstepping

    /* Ramp generator motion control registers */
    RAMPMODE          = 0x20, // Driving mode (Velocity, Positioning, Hold)
    XACTUAL           = 0x21, // Actual motor position
    VACTUAL           = 0x22, // Actual  motor  velocity  from  ramp  generator
    VSTART            = 0x23, // Motor start velocity
    A_1               = 0x24, // First acceleration between VSTART and V1
    V_1               = 0x25, // First acceleration/deceleration phase target velocity
    AMAX              = 0x26, // Second acceleration between V1 and VMAX
    VMAX              = 0x27, // Target velocity in velocity mode
    DMAX              = 0x28, // Deceleration between VMAX and V1
    D_1               = 0x2A, // Deceleration between V1 and VSTOP
      //Attention:  Do  not  set  0  in  positioning  mode, even if V1=0!
    VSTOP             = 0x2B, // Motor stop velocity
      //Attention: Set VSTOP > VSTART!
      //Attention:  Do  not  set  0  in  positioning  mode, minimum 10 recommend!
    TZEROWAIT         = 0x2C, // Waiting time after ramping down to zero velocity before next movement or direction inversion can start.
    XTARGET           = 0x2D, // Target position for ramp mode

    /* Ramp generator driver feature control registers */
    VDCMIN            = 0x33, // Velocity threshold for enabling automatic commutation dcStep
    SW_MODE           = 0x34, // Switch mode configuration
    RAMP_STAT         = 0x35, // Ramp status and switch event status
    XLATCH            = 0x36, // Ramp generator latch position upon programmable switch event

    /* Encoder registers */
    ENCMODE           = 0x38, // Encoder configuration and use of N channel
    X_ENC             = 0x39, // Actual encoder position
    ENC_CONST         = 0x3A, // Accumulation constant
    ENC_STATUS        = 0x3B, // Encoder status information
    ENC_LATCH         = 0x3C, // Encoder position latched on N event
    ENC_DEVIATION     = 0x3D, // Maximum number of steps deviation between encoder counter and XACTUAL for deviation warning

    /* Motor driver registers */
    MSLUT_0_7         = 0x60, // Microstep table entries. Add 0...7 for the next registers
    MSLUTSEL          = 0x68, // Look up table segmentation definition
    MSLUTSTART        = 0x69, // Absolute current at microstep table entries 0 and 256
    MSCNT             = 0x6A, // Actual position in the microstep table
    MSCURACT          = 0x6B, // Actual microstep current
    CHOPCONF          = 0x6C, // Chopper and driver configuration
    COOLCONF          = 0x6D, // coolStep smart current control register and stallGuard2 configuration
    DCCTRL            = 0x6E, // dcStep automatic commutation configuration register
    DRV_STATUS        = 0x6F, // stallGuard2 value and driver error flags
    PWMCONF           = 0x70, // stealthChop voltage PWM mode chopper configuration
    PWM_SCALE         = 0x71, // Results of stealthChop amplitude regulator.
    PWM_AUTO          = 0x72, // Automatically determined PWM config values
    LOST_STEPS        = 0x73  // Number of input steps skipped due to dcStep. only with SD_MODE = 1
  };

  /* Register bit fields */

  /* General configuration register */
  typedef union  {
    uint32_t value;
    struct {
      uint32_t recalibrate : 1;         // Zero crossing recalibration during driver disable (bit 0)
      uint32_t faststandstill : 1;      // Timeout for step execution until standstill detection (bit 1)
      uint32_t en_pwm_mode : 1;         // Enable stealthChop voltage PWM mode (bit 2)
      uint32_t multistep_filt : 1;      // Enable step input filtering for stealthChop optimization with external step source (bit 3)
      uint32_t shaft : 1;               // Normal / inverse motor direction (bit 4)
      uint32_t diag0_error : 1;         // Enable DIAG0 active on driver errors: Over temperature (ot), short to GND (s2g), undervoltage chargepump (uv_cp) (bit 5)
      uint32_t diag0_otpw : 1;          // Enable DIAG0 active on driver over temperature prewarning (otpw) (bit 6)
      uint32_t diag0_stall_step : 1;    // SD_MODE=1: enable DIAG0 active on motor stall. SD_MODE=0: enable DIAG0 as STEP output (bit 7)
      uint32_t diag1_stall_dir : 1;     // SD_MODE=1: enable DIAG1 active on motor stall. SD_MODE=0: enable DIAG1 as DIR output (bit 8)
      uint32_t diag1_index : 1;         // Enable DIAG1 active on index position (bit 9)
      uint32_t diag1_onstate : 1;       // Enable DIAG1 active when chopper is on (bit 10)
      uint32_t diag1_steps_skipped : 1; // Enable output toggle when steps are skipped in dcStep mode (bit 11)
      uint32_t diag0_int_pushpull : 1;  // Enable SWN_DIAG0 push pull output (bit 12)
      uint32_t diag1_poscomp_pushpull : 1; // Enable SWP_DIAG1 push pull output (bit 13)
      uint32_t small_hysteresis : 1;    // Set small hysteresis for step frequency comparison (bit 14)
      uint32_t stop_enable : 1;         // Enable emergency stop: ENCA_DCIN stops the sequencer when tied high (bit 15)
      uint32_t direct_mode : 1;         // Enable direct motor coil current and polarity control (bit 16)
      uint32_t test_mode : 1;           // Not for normal use (bit 17)
    } fields;
  }GCONF_Register;

  /* Global status flags */
  typedef union {
    uint32_t value;
    struct {
      uint32_t reset : 1;    // Indicates that the IC has been reset since the last read access to GSTAT (bit 0)
      uint32_t drv_err : 1;  // Indicates that the driver has been shut down due to overtemperature or short circuit detection since the last read access (bit 1)
      uint32_t uv_cp : 1;    // Indicates an undervoltage on the charge pump. The driver is disabled in this case. (bit 2)
    } fields;
  }GSTAT_Register  ;

  /* UART slave configuration */
  typedef union  {
    uint32_t value;
    struct {
      uint32_t slaveaddr : 8;  // Address of unit for the UART interface. The address becomes incremented by one when the external address pin NAI is active. (bits 0 to 7)
      uint32_t senddelay : 4;  // Number of bit times before replying to a register read in UART mode. Set > 1 with multiple slaves. (bits 8 to 11)
    } fields;
  }SLAVECONF_Register;

  /* Read input pins */
  typedef union  {
    uint32_t value;
    struct {
      uint32_t refl_step : 1;        // (bit 0)
      uint32_t refr_dir : 1;         // (bit 1)
      uint32_t encb_dcen_cfg4 : 1;   // (bit 2)
      uint32_t enca_dcin_cfg5 : 1;   // (bit 3)
      uint32_t drv_enn : 1;          // (bit 4)
      uint32_t enc_n_dco_cfg6 : 1;   // (bit 5)
      uint32_t sd_mode : 1;          // 1=External step and dir source (bit 6)
      uint32_t swcomp_in : 1;        // (bit 7)
      uint32_t version : 8;          // Version number (bits 24 to 31)
    } fields;
  }IOIN_Register;
  /* OTP programming */
  union OTP_PROG_Register {
    uint32_t value;
    struct {
      uint32_t otpbit : 3;     // Selection of OTP bit to be programmed (bits 0 to 2)
      uint32_t otpbyte : 2;    // Selection of OTP byte. Set to 00 (bits 4 and 3)
      uint32_t otpmagic : 8;   // Set to 0xBD to program. (bits 8 to 15)
    } fields;
  };

  /* OTP configuration memory */
  union OTP_READ_Register {
    uint32_t value;
    struct {
      uint32_t otp_fclktrim : 5;   // Reset default for FCLKTRIM (frequency source calibration) (bits 0 to 4)
      uint32_t otp_S2_level : 1;   // Reset default for Short detection levels (bit 5)
      uint32_t otp_bbm : 1;        // Reset default for DRVCONF.BBMCLKS (bit 6)
      uint32_t otp_tbl : 1;        // Reset default for TBL (bit 7)
    } fields;
  };

  /* Short detector configuration */
  typedef union  {
    uint32_t value;
    struct {
      uint32_t s2vs_level : 4;     // Short to VS detector for low side FETs sensitivity (bits 0 to 3)
      uint32_t s2g_level : 4;      // Short to GND detector for high side FETs sensitivity (bits 8 to 11)
      uint32_t shortfilter : 2;    // Spike filtering bandwidth for short detection (bits 16 and 17)
      uint32_t shortdelay : 1;     // Short detection delay (bit 18)
    } fields;
  }SHORT_CONF_Register;


  /* Driver configuration */
  /* Driver configuration */
  typedef union  {
    uint32_t value;
    struct {
      uint32_t bbmtime : 5;        // Break before make delay (0 to 24) (bits 0 to 4)
      uint32_t reserved1 : 3;      // Reserved bits (bits 5 to 7)
      uint32_t bbmclks : 4;        // Digital BBM Time in clock cycles (bits 8 to 11)
      uint32_t reserved2 : 4;      // Reserved bits (bits 12 to 15)
      uint32_t otselect : 2;       // Selection of over temperature level for bridge disable (bits 16 to 17)
      uint32_t drvstrength : 2;    // Selection of gate drivers current (bits 18 to 19)
      uint32_t filt_isense : 2;    // Filter time constant of sense amplifier to suppress ringing and coupling from second coil operation (bits 20 to 21)
      uint32_t reserved3 : 10;     // Reserved bits (bits 22 to 31)
    } fields;
  }DRV_CONF_Register;


  /* Offset calibration result */
  union OFFSET_READ_Register {
    uint32_t value;
    struct {
      uint32_t phase_b : 8;    // Phase B offset calibration result (bits 0 to 7)
      uint32_t phase_a : 8;    // Phase A offset calibration result (bits 8 to 15)
      uint32_t reserved : 16;  // Reserved bits (bits 16 to 31)
    } fields;
  };

  typedef union  {
    uint32_t value;
    struct {
      uint32_t ihold : 5;          // Standstill current (0=1/32...31=32/32) (bits 0 to 4)
      uint32_t reserved1 : 3;     // Reserved bits (bits 5 to 7)
      uint32_t irun : 5;           // Motor run current (0=1/32...31=32/32). Should be between 16 and 31 for best performance. (bits 8 to 12)
      uint32_t reserved2 : 3;     // Reserved bits (bits 13 to 15)
      uint32_t iholddelay : 4;    // Controls the number of clock cycles for motor power down when entering standstill (bits 16 to 19)
      uint32_t reserved3 : 12;    // Reserved bits (bits 20 to 31)
    } fields;
  }IHOLD_IRUN_Register;


  /* Switch mode configuration */
  typedef union {
    uint32_t value;
    struct {
      uint32_t stop_l_enable : 1;      // Enable automatic motor stop during active left reference switch input (bit 0)
      uint32_t stop_r_enable : 1;      // Enable automatic motor stop during active right reference switch input (bit 1)
      uint32_t pol_stop_l : 1;         // Sets the active polarity of the left reference switch input (1=inverted, low active, a low level on REFL stops the motor) (bit 2)
      uint32_t pol_stop_r : 1;         // Sets the active polarity of the right reference switch input (1=inverted, low active, a low level on REFR stops the motor) (bit 3)
      uint32_t swap_lr : 1;            // Swap the left and the right reference switch inputs (bit 4)
      uint32_t latch_l_active : 1;     // Activate latching of the position to XLATCH upon an active going edge on REFL (bit 5)
      uint32_t latch_l_inactive : 1;   // Activate latching of the position to XLATCH upon an inactive going edge on REFL (bit 6)
      uint32_t latch_r_active : 1;     // Activate latching of the position to XLATCH upon an active going edge on REFR (bit 7)
      uint32_t latch_r_inactive : 1;   // Activate latching of the position to XLATCH upon an inactive going edge on REFR (bit 8)
      uint32_t en_latch_encoder : 1;   // Latch encoder position to ENC_LATCH upon reference switch event (bit 9)
      uint32_t sg_stop : 1;            // Enable stop by stallGuard2 (also available in dcStep mode). Disable to release motor after stop event. (bit 10)
      uint32_t en_softstop : 1;        // Enable soft stop upon a stop event (uses the deceleration ramp settings) (bit 11)
      uint32_t reserved : 20;          // Reserved bits (bits 12 to 31)
    } fields;
  }SW_MODE_Register;

  /* Ramp status and switch event status */
  typedef union  {
    uint32_t value;
    struct {
      uint32_t status_stop_l : 1;           // Reference switch left status (1=active) (bit 0)
      uint32_t status_stop_r : 1;           // Reference switch right status (1=active) (bit 1)
      uint32_t status_latch_l : 1;          // Latch left ready (enable position latching using SWITCH_MODE settings latch_l_active or latch_l_inactive) (bit 2)
      uint32_t status_latch_r : 1;          // Latch right ready (enable position latching using SWITCH_MODE settings latch_r_active or latch_r_inactive) (bit 3)
      uint32_t event_stop_l : 1;            // Signals an active stop left condition due to stop switch. (bit 4)
      uint32_t event_stop_r : 1;            // Signals an active stop right condition due to stop switch. (bit 5)
      uint32_t event_stop_sg : 1;           // Signals an active StallGuard2 stop event. (bit 6)
      uint32_t event_pos_reached : 1;       // Signals that the target position has been reached (position_reached becoming active). (bit 7)
      uint32_t velocity_reached : 1;        // Signals that the target velocity is reached. (bit 8)
      uint32_t position_reached : 1;        // Signals that the target position is reached. (bit 9)
      uint32_t vzero : 1;                   // Signals that the actual velocity is 0. (bit 10)
      uint32_t t_zerowait_active : 1;       // Signals that TZEROWAIT is active after a motor stop. During this time, the motor is in standstill. (bit 11)
      uint32_t second_move : 1;             // Signals that the automatic ramp required moving back in the opposite direction (bit 12)
      uint32_t status_sg : 1;               // Signals an active stallGuard2 input from the coolStep driver or from the dcStep unit, if enabled. (bit 13)
      uint32_t reserved : 18;               // Reserved bits (bits 14 to 31)
    } fields;
  }RAMP_STAT_Register;

  /* Encoder configuration and use of N channel */
  typedef union  {
    uint32_t value;
    struct {
      uint32_t pol_A : 1;                  // Required A polarity for an N channel event (0=neg., 1=pos.) (bit 0)
      uint32_t pol_B : 1;                  // Required B polarity for an N channel event (0=neg., 1=pos.) (bit 1)
      uint32_t pol_N : 1;                  // Defines active polarity of N (0=low active, 1=high active) (bit 2)
      uint32_t ignore_AB : 1;              // Ignore A and B polarity for N channel event (bit 3)
      uint32_t clr_cont : 1;               // Always latch or latch and clear X_ENC upon an N event (bit 4)
      uint32_t clr_once : 1;               // Latch or latch and clear X_ENC on the next N event following the write access (bit 5)
      uint32_t sensitivity : 2;            // N channel event sensitivity (bits 6 to 7)
      uint32_t clr_enc_x : 1;              // Clear encoder counter X_ENC upon N-event (bit 8)
      uint32_t latch_x_act : 1;            // Also latch XACTUAL position together with X_ENC. (bit 9)
      uint32_t enc_sel_decimal : 1;        // Encoder prescaler divisor binary mode (0) / decimal mode (1) (bit 10)
      uint32_t reserved : 21;              // Reserved bits (bits 11 to 31)
    } fields;
  }ENCMODE_Register;

  /* Encoder status information */
  typedef union  {
    uint32_t value;
    struct {
      uint32_t n_event : 1;                 // N event detected (bit 0)
      uint32_t deviation_warn : 1;          // Deviation between X_ACTUAL and X_ENC detected (bit 1)
      uint32_t reserved : 30;               // Reserved bits (bits 2 to 31)
    } fields;
  }ENC_STATUS_Register;


  /* Chopper and driver configuration */
  typedef union  {
    uint32_t value;
    struct {
      uint32_t toff : 4;                 // Off time setting controls duration of slow decay phase. 0 : Driver disabled. (bits 0 to 3)
      uint32_t hstrt_tfd : 3;            // chm=0: hysteresis start value HSTRT, chm=1: fast decay time setting bits 0:2 (bits 4 to 6)
      uint32_t hend_offset : 4;          // chm=0: hysteresis low value HEND, chm=1: sine wave offset (bits 7 to 10)
      uint32_t tfd_3 : 1;                // chm=1: fast decay time setting bit 3 (bit 11)
      uint32_t disfdcc : 1;              // chm=1: disable current comparator usage for termination of the fast decay cycle (bit 12)
      uint32_t rndtf : 1;                // enable random modulation of chopper TOFF time (bit 13)
      uint32_t chm : 1;                  // Chopper mode (0=standard - spreadCycle ; 1=constant off time with fast decay time) (bit 14)
      uint32_t tbl : 2;                  // Comparator blank time select. (bits 15 to 16)
      uint32_t vsense : 1;               // Select resistor voltage sensitivity (0=Low sensitivity ; 1=High sensitivity) (bit 17)
      uint32_t vhighfs : 1;              // Enable switching to fullstep when VHIGH is exceeded. (bit 18)
      uint32_t vhighchm : 1;             // Enable switching to chm=1 and fd=0 when VHIGH is exceeded (bit 29)
      uint32_t tpfd : 4;                 // passive fast decay time (bits 20 to 23)
      uint32_t mres : 4;                 // Set microstep resolution (bits 24 to 27)
      uint32_t intpol : 1;               // Enable interpolation to 256 microsteps with an external motion controller (bit 28)
      uint32_t dedge : 1;                // Enable double edge step pulses (bit 29)
      uint32_t diss2g : 1;               // Disable short to GND protection (bit 30)
      uint32_t diss2vs : 1;              // Disable short to supply protection (bit 31)
    } fields;
  }CHOPCONF_Register;


  /* coolStep smart current control and stallGuard2 configuration */
  typedef union  {
    uint32_t value;
    struct {
      uint32_t semin : 4;                // Minimum stallGuard2 value for smart current control and smart current enable (bits 0 to 3)
      uint32_t :1;
      uint32_t seup : 2;                 // Current increment step width (bits 5 to 6)
      uint32_t :1;
      uint32_t semax : 4;                // stallGuard2 hysteresis value for smart current control (bits 8 to 11)
      uint32_t :1;
      uint32_t sedn : 2;                 // Current decrement step speed (bits 13 to 14)
      uint32_t seimin : 1;               // Minimum current for smart current control (bit 15)
      int32_t sgt : 7;                  // stallGuard2 threshold value (bits 16 to 22)
      uint32_t :1;
      uint32_t sfilt : 1;                // Enable stallGuard2 filter (bit 24)
      uint32_t :1;
    } fields;
  }COOLCONF_Register;


  /* dcStep automatic commutation configuration register */
  union DCCTRL_Register {
    uint32_t value;
    struct {
      uint32_t dc_time : 10;             // Upper PWM on time limit for commutation (bits 0 to 9)
      uint32_t dc_sg : 8;                // Max. PWM on time for step loss detection using dcStep stallGuard2 in dcStep mode (bits 16 to 23)
    } fields;
  };


  /* stallGuard2 value and driver error flags */
  typedef union  {
    uint32_t value;
    struct {
      uint32_t sg_result :10;            // stallGuard2 result or motor temperature estimation in stand still (bits 0 to 8)
      uint32_t :2;
      uint32_t s2vsa : 1;                // short to supply indicator phase A (bit 12)
      uint32_t s2vsb : 1;                // short to supply indicator phase B (bit 13)
      uint32_t stealth : 1;              // stealthChop indicator (bit 14)
      uint32_t fsactive : 1;             // Full step active indicator (bit 15)
      uint32_t cs_actual : 5;            // Actual motor current / smart energy current (bits 16 to 20)
      uint32_t :3;
      uint32_t stallguard : 1;           // stallGuard2 status (bit 24)
      uint32_t ot : 1;                   // overtemperature flag (bit 25)
      uint32_t otpw : 1;                 // overtemperature pre-warning flag (bit 26)
      uint32_t s2ga : 1;                 // short to ground indicator phase A (bit 27)
      uint32_t s2gb : 1;                 // short to ground indicator phase B (bit 28)
      uint32_t ola : 1;                  // open load indicator phase A (bit 29)
      uint32_t olb : 1;                  // open load indicator phase B (bit 30)
      uint32_t stst : 1;                 // standstill indicator (bit 31)
    } fields;
  }DRV_STATUS_Register;

  /* stealthChop voltage PWM mode chopper configuration */
  typedef union  {
    uint32_t value;
    struct {
      uint32_t pwm_ofs : 8;              // User defined PWM amplitude (offset) (bits 0 to 7)
      uint32_t pwm_grad : 8;             // User defined PWM amplitude (gradient) (bits 8 to 15)
      uint32_t pwm_freq : 2;             // PWM frequency selection (bits 16 to 17)
      uint32_t pwm_autoscale : 1;        // Enable PWM automatic amplitude scaling (bit 18)
      uint32_t pwm_autograd : 1;         // PWM automatic gradient adaptation (bit 19)
      uint32_t freewheel : 2;            // Standstill option when motor current setting is zero (I_HOLD=0) (bits 20 to 21)
      uint32_t reserved : 2;			 // Set to zero
      uint32_t pwm_reg : 4;              // Regulation loop gradient (bits 24 to 27)
      uint32_t pwm_lim : 4;              // PWM automatic scale amplitude limit when switching on (bits 28 to 31)
    } fields;
  }PWMCONF_Register;

  /* Results of stealthChop amplitude regulator */
  typedef union  {
    uint32_t value;
    struct {
      uint8_t pwm_scale_sum : 8;        // Actual PWM duty cycle (bits 0 to 7)
      uint8_t : 8;
      int16_t pwm_scale_auto : 9;       // Result of the automatic amplitude regulation based on current measurement (bits 16 to 24)
      uint8_t :7;
    } fields;
  }PWM_SCALE_Register;

  /* stealthChop automatically generated values read out */
  typedef union  {
    uint32_t value;
    struct {
      uint8_t pwm_ofs_auto : 8;         // Automatically determined offset value (bits 0 to 7)
      uint8_t :8;
      uint8_t pwm_grad_auto : 8;        // Automatically determined gradient value (bits 16 to 23)
      uint8_t :8;
    } fields;
  }PWM_AUTO_Register;


  /* Register field values */
  typedef enum  {
     ENCODER_N_NO_EDGE       = 0x00, // N channel active while the N event is valid
     ENCODER_N_RISING_EDGE   = 0x01, // N channel active when the N event is activated
     ENCODER_N_FALLING_EDGE  = 0x02, // N channel active when the N event is de-activated
     ENCODER_N_BOTH_EDGES    = 0x03  // N channel active on N event activation and de-activation
   }ENCMODE_sensitivity_Values;
  typedef enum  {
    POSITIONING_MODE_VAL  = 0x00,	// using all A, D and V parameters
    VELOCITY_MODE_POS_VAL = 0x01,	// positive VMAX, using AMAX acceleration
    VELOCITY_MODE_NEG_VAL = 0x02,	// negative VMAX, using AMAX acceleration
    HOLD_MODE_VAL         = 0x03	// velocity remains unchanged, unless stop event occurs
  }RAMPMODE_Values;

  typedef enum  {
    FREEWHEEL_NORMAL   = 0x00, // Normal operation
    FREEWHEEL_ENABLED  = 0x01, // Freewheeling
    FREEWHEEL_SHORT_LS = 0x02, // Coil shorted using LS drivers
    FREEWHEEL_SHORT_HS = 0x03  // Coil shorted using HS drivers
  }PWMCONF_freewheel_Values;

  typedef enum {
  	NORMAL_MOTOR_DIRECTION = 0x00,
  	INVERSE_MOTOR_DIRECTION = 0x01
  } MotorDirection;

  typedef enum {
  	POSITIONING_MODE, // Positioning mode for the motor
  	VELOCITY_MODE, // Velocity mode for the motor
  	HOLD_MODE // Hold mode for the motor
  }RampMode;


  typedef enum {
  	OK, // No error
  	CP_UV, // Charge pump undervoltage error
  	S2VSA, // Stallguard2 sense voltage A
  	S2VSB, // Stallguard2 sense voltage B
  	S2GA, // Stallguard2 G-value A
  	S2GB, // Stallguard2 G-value B
  	OT, // Overtemperature error
  	OTHER_ERR, // Other error
  	OTPW // Overtemperature pre-warning
  } DriverStatus;



  typedef enum {
  	Integrated_Motion_Controller,
  	STEP_DIR_Interface,
  }MotionMode;

 typedef struct {

	 	 struct{
	 		uint16_t GLOBALSCALER; // Global PWM scaler
	 		uint8_t filt_isense ; /* Hint: Increase setting if motor chopper noise occurs due to cross-coupling of both coils.*/
			uint8_t irun; // Motor current run value
			uint8_t ihold; // Motor current hold value
			PWMCONF_freewheel_Values freewheeling; // Freewheeling delay parameter
			uint8_t pwmOfsInitial; // Initial PWM offset value
			uint8_t pwmGradInitial; // Initial PWM gradient value
		} MotorParameters;

		struct {

	      	uint8_t drvStrength; // Driver strength parameter
	      	uint8_t bbmTime; // Burst Bypass mode time
	      	uint8_t bbmClks; // Burst Bypass mode clocks
		}PowerStageParameters;

		struct{
			MotionMode motionmode;
			MotorDirection motordirection;
			uint32_t tzerowait; //in msec

		}MotionParameters;

  }DriverParameters;






#endif // TMC5160_REGISTERS_H
