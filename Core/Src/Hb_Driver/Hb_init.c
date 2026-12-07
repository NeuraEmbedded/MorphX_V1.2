#include "main.h"
#include <string.h>
#include <stdbool.h>
#include "Hb_Driver.h"
#include "stm32h7xx_ll_exti.h"
#include "util.h"
#include "Driver_Config.h"
#include "AD7175.h"
#include "capture.h"

volatile Hb_Handler Hb_Controller;
volatile uint8_t hb_data_send_status_flag; //global variable only to restrict sending status of HB during sending of ADC raw data
extern bool flag;

//TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim23;
extern UART_HandleTypeDef huart9;

Hb_data hemo_data;
extern float intensity_data[NUM_LEDS][NUM_INTENSITIES];
ADC_Handle ADC_1 = {HB_ADC_CS_GPIO_Port, HB_ADC_CS_Pin, HB_SPI_HANDLERPtr};
extern device_status h_status;
Hb_DAC_Handle DAC_1 = {DA_CS_GPIO_Port, DA_CS_Pin, HB_SPI_HANDLERPtr};

uint32_t debug_data;
float filtered;
extern uint8_t hb_intensity_levels[NUM_LEDS];
bool Hb_current_status;

stat_t Hb_Process_Command(Hb_Buf *hb_buf)
{

	switch (hb_buf->command)
	{

	case Hb_SetGain:
		HbSetGain(hb_buf);
		break;
	case Hb_SetCurrent:
		HbSetCurrent(hb_buf);
		break;
	case Hb_Calib:
		HbCalibrate(hb_buf);
		break;
	case Hb_MeasureAll:
		HbMeasureAll(hb_buf);
		break;

	case Hb_GetCalibVal:
		HbGetCaliVal(hb_buf); /* return calibratio values to host */
		break;

	case Hb_GetMeasurementVal:
		HbGetMeasurement(hb_buf);
		break;
	case Hb_GetStatus:
		HbGetStatus(hb_buf); /* this has been implemented as instant command in ISR */
		break;
	case Hb_Connection:

	case Hb_MeasureLED1:
		break;
	case Hb_MeasureLED2:
		break;
	case Hb_MeasureLED3:
		break;
	case Hb_MeasureLED4:
		break;
	case Hb_LedCheckCenter:
		HbLedCheckCenter(hb_buf);
		break;
	case Hb_LedCheckCenterOff:
		HbLedOff();
		break;
	case Hb_PlotCalibrationGraph:
	    HbPlotGraph();
	    break;
	case Hb_GetCalibrationGraphValues:
		HbGetPlotValue();
	case Hb_GetSensorValue:
		HbGetSensorValue();
		break;
	case Hb_calibrate_sensor_values:
		HbcalibrateSensorValues(HB_SCAN_X,HB_SCAN_Y);
		break;
	default:
		break;
	}

	return STAT_OK;
}

void Hb_Driver_init()
{
	memset(&Hb_Controller, 0, sizeof(Hb_Controller)); // clear all parser values
	Hb_Controller.status = Hb_IDLE;

	CN_Init();
	// CP_Init();
}

stat_t HbSetGain(Hb_Buf *hb_buf)
{
	Hb_Controller.status = Hb_SetGain;

	hb_buf->val = (uint8_t)(hb_buf->val < MAX_GAIN ? hb_buf->val : MAX_GAIN - 1);

	Gain gain = hb_buf->val;
	Hb_Controller.gain = gain;
	CN_SetGain(Hb_Controller.gain, Hb_Controller.gain);

	Hb_Controller.status = Hb_IDLE;

	return STAT_OK;
}

stat_t HbSetCurrent(Hb_Buf *hb_buf)
{
	Hb_Controller.status = Hb_SetCurrent;

	hb_buf->val = constrain_float(hb_buf->val, 0.0, MAX_HB_LED_CURRENT);
	Hb_Controller.excitation_current = hb_buf->val;
	CN_SetExcitation(&DAC_1, Hb_Controller.excitation_current);
	Hb_Controller.status = Hb_IDLE;

	return STAT_OK;
}
stat_t HbCalibrate(Hb_Buf *hb_buf)
{
	Hb_Controller.status = Hb_Calib;
	/*Disable CAMERA Interrupt*/
	camera_disable();
	Run_Hb(calibration, HB_SCAN_X, HB_SCAN_Y);
	Hb_Controller.status = Hb_IDLE;
//	camera_enable();
	return STAT_OK;
}

void HbcalibrateSensorValues(GCODE_UNIT x_start, GCODE_UNIT y_start){

	Hb_Controller.status = Hb_calibrate_sensor_values;
	driveMotor(cm.steppers[AXIS_Y], cm.steppers[AXIS_Y]->Config.Steps_Per_mm*y_start*-1, cm.steppers[AXIS_Y]->Config.Steps_Per_mm * 10, ABSOLUTE_MODE);
	motor_running(cm.steppers[AXIS_Y]);
	driveMotor(cm.steppers[AXIS_X], cm.steppers[AXIS_X]->Config.Steps_Per_mm*x_start*-1, cm.steppers[AXIS_X]->Config.Steps_Per_mm * 10, ABSOLUTE_MODE);
	motor_running(cm.steppers[AXIS_X]);
	calibrate_sample_values(&ADC_1);
	Hb_Controller.status = Hb_IDLE;

}

stat_t HbMeasureAll(Hb_Buf *hb_buf)
{
	/*Disable CAMERA Interrupt*/
	camera_disable();
	Hb_Controller.status = Hb_MeasureAll;
	Run_Hb(measurement, HB_SCAN_X, HB_SCAN_Y);
	Hb_Controller.status = Hb_IDLE;
	/*Enable CAMERA Interrupt*/
	//camera_enable();

	return STAT_OK;
}
stat_t HbGetCaliVal(Hb_Buf *hb_buf)
{

	Hb_Controller.status = Hb_GetCalibVal;
	size_t len = 0;
	uint8_t crc = 0;
	uint32_t cmdIdx = 0;

    len+= sprintf(global_hb_string_buf + len,"H5 ");

	for (int chamber = 0; chamber < NUM_CHAMBERS; chamber++) {
	    for (int loc = 0; loc < NUM_LOCATIONS; loc++) {
	        for (int led = 0; led < NUM_LEDS; led++) {
	            float ref = hemo_data.chambers[chamber].location_data[loc][led].reference;
	            len += sprintf(global_hb_string_buf + len, " %.2f", ref);
	        }
	    }
	}

	cmdIdx = get_send_command_index();

	// Start with command index
	len += sprintf(global_hb_string_buf + len, " %ld", cmdIdx);

	// Calculate and append CRC
	crc = sending_data_calculate_crc8(global_hb_string_buf, len);
	len += sprintf(global_hb_string_buf + len, " %d\r\n", crc);

	// Store and queue
	storeLastCmd(global_hb_string_buf, len, cmdIdx);

	if (osMessageQueuePut(q_sendDataQueueId, global_hb_string_buf, 0, 0) != osOK) {
	    Error_Handler(); // Debug only
	}
	// notify thread handler
	osThreadFlagsSet(t_sendDataThread, 0x01);

	Hb_Controller.status = Hb_IDLE;
	return STAT_OK;
}

stat_t HbGetMeasurement(Hb_Buf *hb_buf)
{
    Hb_Controller.status = Hb_GetMeasurementVal;

    size_t len = 0;
    uint8_t crc = 0;
    uint32_t cmdIdx = 0;

    float result = hemo_data.diff_concentration[0];
    float hct = hemo_data.diff_concentration[1];

    // Start with command prefix and result values
    len += snprintf(global_hb_string_buf + len, MAX_MESSAGE_LEN - len, "H6 %.4f %.4f", result, hct);

    // Append all sample and absorbance values
    for (int chamber = 0; chamber < NUM_CHAMBERS; chamber++) {
        for (int loc = 0; loc < NUM_LOCATIONS; loc++) {
            for (int led = 0; led < NUM_LEDS; led++) {
                float sample = hemo_data.chambers[chamber].location_data[loc][led].sample;
                float absorbance = hemo_data.chambers[chamber].location_data[loc][led].absorbance;

                // Append safely with snprintf
                len += snprintf(global_hb_string_buf + len, MAX_MESSAGE_LEN - len, " %.2f %.4f", sample, absorbance);
            }
        }
    }

    // Append command index
    cmdIdx = get_send_command_index();
    len += snprintf(global_hb_string_buf + len, MAX_MESSAGE_LEN - len, " %ld", cmdIdx);

    // Calculate CRC (before appending CRC value)
    crc = sending_data_calculate_crc8(global_hb_string_buf, len);

    // Append CRC and line ending
    len += snprintf(global_hb_string_buf + len, MAX_MESSAGE_LEN - len, " %d\r\n", crc);

    // Store for retry/debug
    storeLastCmd(global_hb_string_buf, len, cmdIdx);

    // Put the full message into the transmission queue
    if (osMessageQueuePut(q_sendDataQueueId, global_hb_string_buf, 0, 0) != osOK) {
        Error_Handler(); // Debug only
    }

    // Notify the send data thread
    osThreadFlagsSet(t_sendDataThread, 0x01);
    Hb_Controller.status = Hb_IDLE;

    return STAT_OK;
}

stat_t HbConnection()
{
	int count =0;
	for(int i=0; i<100; i++){
		uint16_t id = ADC_readreg(&ADC_1, ID);
		if (id != 0xFFFF)
		{
			count++;
		}
	}

	if(count >1){
		h_status.spectro = true;
	}else{
		h_status.spectro = false;
	}
	return (STAT_OK);
}

stat_t HbGetStatus()
{

	return Hb_Controller.status;
}

stat_t HbPlotGraph()
{
	/*Disable CAMERA Interrupt*/
	camera_disable();
	Hb_Controller.status = Hb_PlotCalibrationGraph;
	Capture_LED_Intensity_Curve();
	Hb_Controller.status = Hb_IDLE;
	/*Enable CAMERA Interrupt*/
	camera_enable();
	return STAT_OK;
}

stat_t HbGetPlotValue()
{


	Hb_Controller.status = Hb_GetCalibrationGraphValues;

	size_t len = 0;
	uint8_t crc = 0;
	uint32_t cmdIdx = 0;

	len += sprintf(global_hb_string_buf + len, "H11 ");

	// Append all intensity values
	for (int led = 0; led < NUM_LEDS; led++) {
	    for (int i = 0; i < NUM_INTENSITIES; i++) {
	        float intensity = intensity_data[led][i];
	        len += sprintf(global_hb_string_buf + len, "%.2f ", intensity);
	    }
	}

	cmdIdx = get_send_command_index();

	// Append command index
	len += sprintf(global_hb_string_buf + len, "%ld", cmdIdx);

	// Calculate CRC for the buffer
	crc = sending_data_calculate_crc8(global_hb_string_buf, len);

	// Append CRC and line ending
	len += sprintf(global_hb_string_buf + len, " %d\r\n", crc);

	// Store and queue
	storeLastCmd(global_hb_string_buf, len, cmdIdx);

	if (osMessageQueuePut(q_sendDataQueueId, global_hb_string_buf, 0, 0) != osOK) {
	    Error_Handler(); // Debug only
	}

	// Notify sender thread
	osThreadFlagsSet(t_sendDataThread, 0x01);
	Hb_Controller.status = Hb_IDLE;

	return STAT_OK;

}

stat_t HbGetSensorValue(){

	Hb_Controller.status = Hb_GetCalibrationGraphValues;
	debug_data = take_reading(&ADC_1);
	filtered = IIR_ALPHA * debug_data + (1.0f - IIR_ALPHA) * filtered;

	size_t len = 0;
	uint8_t crc = 0;
	uint32_t cmdIdx = 0;

	len += sprintf(global_hb_string_buf + len, "H12 ");

	len += sprintf(global_hb_string_buf + len, "%.2f ",filtered);

	cmdIdx = get_send_command_index();

	// Append command index
	len += sprintf(global_hb_string_buf + len, "%ld", cmdIdx);

	// Calculate CRC for the buffer
	crc = sending_data_calculate_crc8(global_hb_string_buf, len);

	// Append CRC and line ending
	len += sprintf(global_hb_string_buf + len, " %d\r\n", crc);

	// Store and queue
	storeLastCmd(global_hb_string_buf, len, cmdIdx);

	if (osMessageQueuePut(q_sendDataQueueId, global_hb_string_buf, 0, 0) != osOK) {
	    Error_Handler(); // Debug only
	}

	// Notify sender thread
	osThreadFlagsSet(t_sendDataThread, 0x01);
	Hb_Controller.status = Hb_IDLE;

	return STAT_OK;
}

void CN_SetGain(int ref_gain, int sample_gain)
{
	if (ref_gain)
	{
		HAL_GPIO_WritePin(GAIN0_GPIO_Port, GAIN0_Pin, GPIO_PIN_SET);
	}
	else
	{
		HAL_GPIO_WritePin(GAIN0_GPIO_Port, GAIN0_Pin, GPIO_PIN_RESET);
	}

	if (sample_gain)
	{
		HAL_GPIO_WritePin(GAIN1_GPIO_Port, GAIN1_Pin, GPIO_PIN_SET);
	}
	else
	{
		HAL_GPIO_WritePin(GAIN1_GPIO_Port, GAIN1_Pin, GPIO_PIN_RESET);
	}
}

void CN_SetExcitation(Hb_DAC_Handle *dac, uint16_t cur)
{
//	float value = cur / 1000.0;										 // Convert the current in Amperes.
//	value = (value * SENSE_RESISTOR * DAC_RESOLUTION) / REF_VOLTAGE; // Set the DAC value from the current.
//
//	uint8_t dac_value = round(value);
	uint8_t dac_value = cur;
	__HAL_SPI_DISABLE(HB_SPI_HANDLERPtr);

	(dac->hspi)->Init.DataSize = SPI_DATASIZE_8BIT;
	(dac->hspi)->Init.CLKPolarity = SPI_POLARITY_LOW;
	(dac->hspi)->Init.CLKPhase = SPI_PHASE_1EDGE;
	uint32_t baud_rate = (dac->hspi)->Init.BaudRatePrescaler;
	(dac->hspi)->Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;

	Set_SPI3_ClockPin_Pull(GPIO_PULLDOWN);

	if (HAL_SPI_Init((dac->hspi)) != HAL_OK)
	{
		Error_Handler();
	}

	GPIO_Write_Pin(dac->cs_port, dac->cs_pin, PIN_LOW);

	HAL_SPI_Transmit((dac->hspi), (uint8_t *)&dac_value, 1, HAL_MAX_DELAY);

	GPIO_Write_Pin(dac->cs_port, dac->cs_pin, PIN_HIGH);

	__HAL_SPI_DISABLE((dac->hspi));

	__HAL_SPI_DISABLE(&hspi3);

	(dac->hspi)->Init.DataSize = SPI_DATASIZE_8BIT;
	(dac->hspi)->Init.CLKPolarity = SPI_POLARITY_HIGH;
	(dac->hspi)->Init.CLKPhase = SPI_PHASE_2EDGE;
	(dac->hspi)->Init.BaudRatePrescaler = baud_rate;

	Set_SPI3_ClockPin_Pull(GPIO_PULLUP);

	if (HAL_SPI_Init(dac->hspi) != HAL_OK)
	{
		Error_Handler();
	}

}

stat_t ADC_readID(){
	uint16_t id = ADC_readreg(&ADC_1, ID);
	if (id != 0xFFFF)
	{
		return STAT_OK;
	}

	return STAT_ERROR;
}

void CN_SetLED(int led)
{
	switch (led)
	{
	case 0:
		ADC_writereg(&ADC_1, GPIOCON, 0x080C);
		break;

	case 1:
		ADC_writereg(&ADC_1, GPIOCON, 0x080D);
		break;
	case 2:
		ADC_writereg(&ADC_1, GPIOCON, 0x080E);
		break;
	case 3:
		ADC_writereg(&ADC_1, GPIOCON, 0x080F);
		break; /* need to implement if new led added*/
	default:
		ADC_writereg(&ADC_1, GPIOCON, 0x080F);
		break;
	}
}

void CN_EnableLED(bool on)
{
	if (on)
	{
		 HAL_TIM_PWM_Start(&htim23, TIM_CHANNEL_4);
	}
	else
	{
		CN_SetExcitation(&DAC_1, 0);
		HAL_TIM_PWM_Stop(&htim23, TIM_CHANNEL_4);
	}
}

/* check HB led center */
void HbLedCheckCenter(Hb_Buf *hb_buf){

	CN_SetExcitation(&DAC_1, hb_intensity_levels[(int)hb_buf->val]);
	CN_SetLED((int)hb_buf->val);
	CN_EnableLED(true);
}

/* off led */
void HbLedOff(){

	CN_SetExcitation(&DAC_1, 0);
	CN_EnableLED(false);
}

#if(NEW_SPECTRO_BOARD)==1

uint32_t reading = 0;
float dummy_buffer[255];
void spectro_init(ADC_Handle *handle) {

	HAL_GPIO_WritePin(handle->cs_port, handle->cs_pin, GPIO_PIN_SET); // High the CS pin of the ADC
    //=========================//
    // Configure IFMODE Register
    //=========================//

    IFMODE_Reg_t h_ifmode = {0};                    // Initialize IFMODE register with zero
    h_ifmode.CRC_EN     = CRC_CHECKSUM_ENABLED;     // Enable or disable CRC checking
    h_ifmode.DOUT_RESET = DISABLE;                  // Disable data output reset
    h_ifmode.IOSTRENGTH = DISABLE;                  // Set I/O strength to default
    h_ifmode.ALT_SYNC   = DISABLE;                  // Disable alternate sync
    h_ifmode.CONTREAD   = DISABLE;                  // Disable continuous read
    ADC_writereg(handle, IFMODE, h_ifmode.value);   // Write configuration to IFMODE register

    //===========================//
    // Configure ADCMODE Register
    //===========================//

    ADCMODE_Reg_t h_adcmode = {0};                  // Initialize ADCMODE register with zero
    h_adcmode.REF_EN    = true;                     // Enable internal reference voltage
    h_adcmode.CLOCKSEL  = INTERNAL_OSC_OUTPUT;             // Select internal oscillator as clock
    h_adcmode.DELAY     = DELAY_0us;                // Set conversion delay to 0 microseconds
    h_adcmode.SING_CYC  = false;                    // Continuous conversion (not single cycle)
    h_adcmode.MODE      = SINGLE_CONVERSION;        // Set ADC to single conversion mode
    ADC_writereg(handle, ADCMODE, h_adcmode.value); // Write configuration to ADCMODE register

    //=============================//
    // Configure SETUPCON Registers
    //=============================//

    SETUPCON_Reg_t setup_0 = {                      // Setup 0 configuration
        .AINBUF_NEG  = true,                        // Enable negative input buffer
        .AINBUF_POS  = true,                        // Enable positive input buffer
        .REF_SEL     = REF_INTERNAL_2V5,            // Use internal 2.5V reference
        .BI_UNIPOLAR = false                        // Bipolar mode
    };

    SETUPCON_Reg_t setup_1 = setup_0;               // Duplicate setup_0 to setup_1
    setup_1.BI_UNIPOLAR = false;                    // (Same as setup_0, but explicitly set again if needed)

    SETUPCON_Reg_t setup_2 = setup_0;               // Copy setup_0 to setup_2
    setup_2.BI_UNIPOLAR = false;                    // Setup 2 remains bipolar

    SETUPCON_Reg_t setup_3 = setup_0;               // Copy setup_0 to setup_3
    setup_3.BI_UNIPOLAR = true;                     // Setup 3 uses unipolar mode

    ADC_writereg(handle, SETUPCON0, setup_0.value); // Write setup_0 to SETUPCON0 register
    ADC_writereg(handle, SETUPCON1, setup_1.value); // Write setup_1 to SETUPCON1 register
    ADC_writereg(handle, SETUPCON2, setup_2.value); // Write setup_2 to SETUPCON2 register
    ADC_writereg(handle, SETUPCON3, setup_3.value); // Write setup_3 to SETUPCON3 register

    //===========================//
    // Configure Channel Registers
    //===========================//

    CH_Reg_t channel_0 = {0};                       // Channel 0: AIN0-AIN1, enabled
    channel_0.AINPOS    = AINPOS_AIN0;              // Positive input = AIN0
    channel_0.AINNEG    = AINNEG_AIN1;              // Negative input = AIN1
    channel_0.SETUP_SEL = SETUP_0;                  // Use setup_0
    channel_0.CH_EN     = ENABLE_CHANNEL_0;                     // Enable channel

    CH_Reg_t channel_1 = {0};                       // Channel 1: AIN2-AIN3, disabled
    channel_1.AINPOS    = AINPOS_AIN2;
    channel_1.AINNEG    = AINNEG_AIN3;
    channel_1.SETUP_SEL = SETUP_0;
    channel_1.CH_EN     = ENABLE_CHANNEL_1;

    CH_Reg_t channel_2 = {0};                       // Channel 2: AIN4-LED CURRENT SENSE, disabled
    channel_2.AINPOS    = AINPOS_AIN4;
    channel_2.AINNEG    = AINNEG_REF_NEG;
    channel_2.SETUP_SEL = SETUP_2;
    channel_2.CH_EN     = ENABLE_CHANNEL_2;

    CH_Reg_t channel_3 = {0};                       // Channel 3: Temp Sensor, disabled
    channel_3.AINPOS    = AINPOS_TEMP_SENSOR_POS;
    channel_3.AINNEG    = AINNEG_TEMP_SENSOR_NEG;
    channel_3.SETUP_SEL = SETUP_3;
    channel_3.CH_EN     = ENABLE_CHANNEL_3;

    ADC_writereg(handle, CH0, channel_0.value);     // Write channel_0 config to CH0
    ADC_writereg(handle, CH1, channel_1.value);     // Write channel_1 config to CH1
    ADC_writereg(handle, CH2, channel_2.value);     // Write channel_2 config to CH2
    ADC_writereg(handle, CH3, channel_3.value);     // Write channel_3 config to CH3


    Hb_current_status = Get_Hb_current_status(handle);
    if(!Hb_current_status){
    	Hb_Controller.status = Hb_IDLE ;
    }
    else{
    	Hb_Controller.status = Hb_IDLE ;
    }

//    calibrate_intensity_values(handle);

}


uint32_t take_reading(ADC_Handle *handle){

//	STATUS_Reg_t status = {0};

    ADC_writereg(handle, ADCMODE, 0x8014); // Write configuration to ADCMODE register
//    delay_us(4);
	return (ADC_readreg(handle, DATA));
//    uint32_t data = ADC_readreg(handle, DATA);
//    return (map_24_to_17(data));
}

bool Get_Hb_current_status(ADC_Handle *handle) {
    // Configure Channel 0 (disabled)
    CH_Reg_t channel_0 = {0};
    channel_0.AINPOS    = AINPOS_AIN0;
    channel_0.AINNEG    = AINNEG_AIN1;
    channel_0.SETUP_SEL = SETUP_0;
    channel_0.CH_EN     = DISABLE;

    // Configure Channel 2 (enabled for current sensing)
    CH_Reg_t channel_2 = {0};
    channel_2.AINPOS    = AINPOS_AIN4;
    channel_2.AINNEG    = AINNEG_REF_NEG;
    channel_2.SETUP_SEL = SETUP_2;
    channel_2.CH_EN     = ENABLE;

    // Write configurations to ADC
    ADC_writereg(handle, CH0, channel_0.value);
    ADC_writereg(handle, CH2, channel_2.value);

    // LED and excitation setup
    CN_SetLED(GREEN_LED);
    CN_SetExcitation(&DAC_1, HB_CURRENT);
    CN_EnableLED(true);

    // ADC reading and averaging (skip first 400)
    uint32_t sum = 0;
    size_t valid_readings = 0;

    for (size_t i = 0; i < 1000; i++) {
        uint32_t reading = take_reading(handle);
        if (i >= 400) {
            sum += reading;
            valid_readings++;
        }
    }

    uint32_t adc_voltage = sum / valid_readings;
    float current = GetCurrentFromADC(adc_voltage)*2.0;  // Convert to physical current

    // Clean-up (reset channels and turn off LED)
    channel_0.CH_EN = ENABLE;
    channel_2.CH_EN = DISABLE;

    ADC_writereg(handle, CH0, channel_0.value);
    ADC_writereg(handle, CH2, channel_2.value);

    CN_SetLED(IR_LED);
    CN_SetExcitation(&DAC_1, 0);
    CN_EnableLED(false);

    // Threshold check (±5% of HB_CURRENT)
    float lower_limit = HB_CURRENT * 0.93f;
    float upper_limit = HB_CURRENT * 1.07f;

    if (current >= lower_limit && current <= upper_limit) {
        return true;
    } else {
        return false;
    }
}

float hb_get_current_value(ADC_Handle *handle){

    CH_Reg_t channel_0 = {0};
    channel_0.AINPOS    = AINPOS_AIN0;
    channel_0.AINNEG    = AINNEG_AIN1;
    channel_0.SETUP_SEL = SETUP_0;
    channel_0.CH_EN     = DISABLE;

    // Configure Channel 2 (enabled for current sensing)
    CH_Reg_t channel_2 = {0};
    channel_2.AINPOS    = AINPOS_AIN4;
    channel_2.AINNEG    = AINNEG_REF_NEG;
    channel_2.SETUP_SEL = SETUP_2;
    channel_2.CH_EN     = ENABLE;

    // Write configurations to ADC
    ADC_writereg(handle, CH0, channel_0.value);
    ADC_writereg(handle, CH2, channel_2.value);

    // ADC reading and averaging (skip first 400)
    uint32_t sum = 0;
    size_t valid_readings = 0;

    for (size_t i = 0; i < 1000; i++) {
        uint32_t reading = take_reading(handle);
        if (i >= 400) {
            sum += reading;
            valid_readings++;
        }
    }

    uint32_t adc_voltage = sum / valid_readings;
    float current = GetCurrentFromADC(adc_voltage)*2.0;  // Convert to physical current

    channel_0.CH_EN = ENABLE;
    channel_2.CH_EN = DISABLE;

    ADC_writereg(handle, CH0, channel_0.value);
    ADC_writereg(handle, CH2, channel_2.value);

    return current;
}

#endif
