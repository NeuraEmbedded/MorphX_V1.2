/* HB Driver configuration file
 * contain HB structure
 * function to initialize HB
 * */


#ifndef _CN0363_H
#define _CN0363_H

#include "stdbool.h"
#include "capture.h"
#include <Driver_Config.h>


#define HB_LED_PORT HB_LED_CLK_GPIO_Port
#define HB_LED_PIN  HB_LED_CLK_Pin

//#define HB_LED_PORT GAIN1_GPIO_Port
//#define HB_LED_PIN  GAIN1_Pin

#define LED_CNT 17 //Number of time led can be ON and OFF, used  for Proper modulation and demodulation of spectro data

#define MAX_HB_LED_CURRENT 100 // Maximum Led current of the Hb led

#define DAC_RESOLUTION 255      // Maximum value of the DAC
#define REF_VOLTAGE 2.5        // Refrence voltage to the DAC
#define SENSE_RESISTOR 25       // Value of the sense resistor in the ohms.

#define NUM_LEDS 4             // Total number of the Hb leds.
#define NUM_CHAMBERS 3         // Total number of the Hb chambers.
#define NUM_READINGS 2         // Number of reading per chamber
#define NUM_PHOTODIODE 2       // Number of Photodiodes using but currently we are not using it.
#define NUM_LOCATIONS  8


#define MOLAR_MASS_HB 64500.0  // Molat mass of the HB
#define PATH_LENGTH 0.01       // Differential Height between the second and the third chamber in cm.

#define ENABLE_CHANNEL_0   0  // Set to 1 to enable, 0 to disable
#define ENABLE_CHANNEL_1   0
#define ENABLE_CHANNEL_2   1
#define ENABLE_CHANNEL_3   0

/***************** HB LED ********************/



typedef enum{
	Hb_SetGain = 0,
	Hb_SetCurrent,
	Hb_Calib,
	Hb_MeasureAll,
	Hb_GetStatus,
	Hb_GetCalibVal,
	Hb_GetMeasurementVal,
	Hb_Connection,
	Hb_MeasureLED1,
	Hb_MeasureLED2,
	Hb_MeasureLED3,
	Hb_MeasureLED4,
	Hb_LedCheckCenter,
	Hb_LedCheckCenterOff,
	Hb_PlotCalibrationGraph,
	Hb_GetCalibrationGraphValues,
	Hb_GetSensorValue,
	Hb_calibrate_sensor_values,
	Hb_Intensity_Error,
	Hb_IDLE,/* No valid command*/
}Hb_Command;


typedef struct{

	Hb_Command	command;
	float val; /* define set current */

}Hb_Buf;



enum
{
	LED_RED=0,
	LED_IR = 0,
	LED_GREEN=1,
	LED_BLUE=2,
	
	LED_OFF=100,

};

typedef enum
{
	GAIN_33k=0,
	GAIN_1M=1,
	MAX_GAIN
}Gain;




typedef struct {
    float reference;   // Averaged reference value for a given LED at a location
    float sample;      // Averaged sample value
    float absorbance;  // Derived absorbance
    float current;
} LED_Data;

typedef struct {
    float intercept[NUM_CHAMBERS];             // Calibration intercepts per chamber
    float slope[NUM_LEDS];                     // Per-LED slope
    float offset;                              // Global offset for the chamber
    LED_Data location_data[NUM_LOCATIONS][NUM_LEDS]; // 4 locations × 4 LEDs
    LED_Data average[NUM_LEDS] ;
} Chamber_Data;

typedef struct {
    float diff_height[NUM_CHAMBERS - 1];       // Between chambers
    float diff_concentration[NUM_CHAMBERS - 1];
    Chamber_Data chambers[NUM_CHAMBERS];
} Hb_data;


typedef struct{
	Gain  gain;				/* Current Gain setting of the system*/
	uint16_t excitation_current;/* Current Excitation current of the system*/
	Hb_Command status; /* current status of the Hb controller */

}Hb_Handler;

typedef struct
{
    GPIO_TypeDef *cs_port;       // Chip Select (CS) GPIO port
    uint32_t cs_pin;             // Chip Select (CS) GPIO pin number
    SPI_HandleTypeDef *hspi;     // Pointer to the SPI handle for communication

} Hb_DAC_Handle;

/*
 * Initializing the Hb driver
 */


void Hb_Driver_init();

void CN_SetExcitation(Hb_DAC_Handle *dac,uint16_t cur);
void CN_Init(void);
void CN_SetLED(int led);
void CN_StartSample(uint32_t *buf, int len);
void CN_EnableLED(bool on);
void CN_SetGain(int ref_gain,int sample_gain);
stat_t ADC_readID(); //can be used  to check HB board connection
void HbLedCheckCenter(Hb_Buf *hb_buf); // glow led to check HB center
void HbLedOff(); //off led'
void HbcalibrateSensorValues();

extern const char *nutrient_name[];

extern volatile Hb_Handler Hb_Controller;

stat_t Hb_Process_Command(Hb_Buf* hb_buf);

stat_t HbSetGain(Hb_Buf* hb_buf);
stat_t HbSetCurrent(Hb_Buf* hb_buf);
stat_t HbCalibrate(Hb_Buf* hb_buf);
stat_t HbMeasureAll(Hb_Buf* hb_buf);
stat_t HbGetCaliVal(Hb_Buf* hb_buf);
stat_t HbGetMeasurement(Hb_Buf* hb_buf);
stat_t HbGetStatus();
stat_t HbPlotGraph();
stat_t HbGetPlotValue();
stat_t HbGetSensorValue();

uint32_t take_reading();
void spectro_init(ADC_Handle *handle) ;
void MX_usart_init(void);
uint32_t take_reading(ADC_Handle *handle);
void correct_deviation_samples_and_reference(Hb_data* data);
bool Get_Hb_current_status(ADC_Handle *handle);
float hb_get_current_value(ADC_Handle *handle);

#endif
