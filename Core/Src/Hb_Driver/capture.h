/*
 * capture.h
 *
 *  Created on: Apr 1, 2024
 *      Author: Ajith Pinninti
 */

#include "system_controller.h"
#include "AD7175.h"


#ifndef INC_CAPTURE_H_
#define INC_CAPTURE_H_

#define IIR_ALPHA 0.1
#define NUM_INTENSITIES 10
#define THRESHOLD_PERCENT 5.0f

#define PATH_DIFF_CM 0.01f  // 100µm in cm

#define SCALE_17BIT   (131071.0f / 6000000.0f)   // ≈ 0.021845

#define MAP_TO_17BIT_FLOAT(x)   ((x) * SCALE_17BIT)

#ifndef DAC_MIN_CODE
#define DAC_MIN_CODE       0
#endif

#ifndef DAC_MAX_CODE
#define DAC_MAX_CODE       255      // e.g., 12-bit DAC
#endif

#ifndef CAL_MAX_ITERS
#define CAL_MAX_ITERS      8        // ~log2(4096)
#endif

#ifndef CAL_LOCAL_SWEEP
#define CAL_LOCAL_SWEEP    2         // refine ±3 codes around best
#endif

#ifndef CAL_TOL_PCT
#define CAL_TOL_PCT        0.5f      // stop early if within ±1% of target
#endif

#ifndef CAL_TOL_ABS
#define CAL_TOL_ABS        0.0f      // or add an absolute tolerance if useful
#endif

extern ADC_Handle ADC_1;

typedef enum {

	calibration = 0,
	measurement

}Hb_Running_Status;



//double average_array(double array[NUM_LEDS][NUM_READINGS],uint8_t led);
void add_to_array(double sample, double ref);
void initialize_arrays();
void free_arrays();
void calculate_values();
void motor_running(TMC5160STEPPER* stepper);
void CP_Init();
void Run_Hb(Hb_Running_Status running_status,GCODE_UNIT x_start , GCODE_UNIT y_start);
void Measure_All();
void calculate_hemoglobin();
void Measure_Red();
void Measure_Green();
void Measure_Blue();
void Show_Prev_val();
uint16_t removeAndResize(uint32_t *buffer, int size);
void set_array(double *value1,double *value2);
void replace_values(uint32_t *buffer, int size) ;

void Capture_LED_Intensity_Curve(void);
void compute_fit_and_r_squared(uint8_t led,
                                float *slope_out,
                                float *intercept_out,
                                float *r_squared_out);

float average_without_outliers(const float* buffer, int size);
float compare_and_correct(float *buff);
void detect_bubbles() ;
void verify_and_correct_data(Hb_Running_Status running_status);
bool is_sample_error();
void inject_dummy_bubbles();
void calculate_hb_and_hbo2_concentration();
float compute_median(float *arr, int size);
void sort_float_array(float *arr, int size);

float get_average_intensity(ADC_Handle *adc,uint8_t led);
void calibrate_intensity_values(ADC_Handle *h_adc);
void calibrate_sample_values(ADC_Handle *h_adc);
uint32_t map_24_to_17(uint32_t input);
#endif /* INC_CAPTURE_H_ */
