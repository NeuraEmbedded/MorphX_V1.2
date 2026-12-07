#include "stdio.h"
#include "stdbool.h"
#include "main.h"
#include <float.h>
#include <math.h>

#include <global.h>
#include "capture.h"
#include "Hb_Driver.h"


extern uint8_t hb_data_send_status_flag;

double PR_ChDataProcess(int ch);
double PR_Absorbance(double ref, double sample, double k);
double UI_GetPPM(int type, double ab);

int reading_index = 0;
extern volatile int sample_len;
bool flag = true;

extern Hb_data hemo_data;
extern Hb_DAC_Handle DAC_1;
double ref_average_buf[NUM_LEDS][NUM_READINGS];
double sample_average_buf[NUM_LEDS][NUM_READINGS];

const uint8_t intensity_levels[NUM_INTENSITIES] = {8, 16, 24, 32, 40, 48, 56, 64, 72, 80};
uint8_t hb_intensity_levels[NUM_LEDS] = {HB_CURRENT,HB_CURRENT,HB_CURRENT,HB_CURRENT};



// Max intensities allowed per LED
const uint8_t max_intensity_index[NUM_LEDS] = {
    NUM_INTENSITIES,  // LED 0 → all 10
    NUM_INTENSITIES,  // LED 1 → all 10
    NUM_INTENSITIES,  // LED 2 → all 10
    5                 // LED 3 → only up to index 4 (value 40)
};
float intensity_data[NUM_LEDS][NUM_INTENSITIES];  // Stores raw ADC readings

bool deviation_buffer[NUM_LEDS*NUM_LOCATIONS*NUM_CHAMBERS] = {0};
bool bubble_flags[NUM_CHAMBERS][NUM_LOCATIONS] = {false};

uint8_t  scan_index = 0;

// Extinction coefficients at 502, 536, 660 nm for Hb, HbO2, MetHb

const float extinction_inv[2][3] = {
    {  0.354f,  0.149f, -0.405f },  // HbO2
    { -0.143f,  0.170f,  1.857f }   // Hb
};

double offset[2];

typedef enum{

	GREEN =0,
	CYAN,
	IR,
	VIOLET

}LED_ENUM;


//double average_array(double array[NUM_LEDS][NUM_READINGS], uint8_t led) {
//    if (NUM_READINGS != 2) {
//        return -1;
//    }
//
//    double val1 = array[led][0];
//    double val2 = array[led][1];
//
//
//    double max_val = (val1 > val2) ? val1 : val2;
//    double min_val = (val1 < val2) ? val1 : val2;
//
//    if (min_val < (0.9 * max_val)) {
//        return max_val;
//    }
//
//    return (val1 + val2) / 2.0;
//}


//void send_adc_raw_data(uint8_t led, uint32_t rawData[], uint32_t len){
//	int packet_len = 0;
//	int data_len = 0;
//	char strtData[40] = {0};
//	hb_data_send_status_flag = 1; //enable flag which  will prevent the other data send from different routine which might cause data corruption
//	__DSB(); //for task SYNC
//	osDelay(10);
//	/* data format : H7 LED SQUARE FREQ DUTY_CYCYLE CURRENT_GAIN ....Values(uint32_t) \r\n */
//	if(led == 0){
//		sprintf(strtData, "H7 ir ");
//	}else if(led == 1){
//		sprintf(strtData, "H7 green ");
//	}else if(led == 2){
//		sprintf(strtData, "H7 cyan ");
//	}else if(led == 3){
//		sprintf(strtData, "H7 red ");
//	}else{
//		sprintf(strtData, "H7 dark ");
//	}
//	sprintf(strtData + strlen(strtData), "square 1000 50 100 33 ");
//	/* message queue to send data message queue */
//	if(osMessageQueuePut(q_sendDataQueueId, strtData, 0, 0) != 0){
//	//	Error_Handler(); //debug
//	}
//	/* Notify send data thread */
//	osThreadFlagsSet(t_sendDataThread, 0x01);
//	osDelay(1);
//	for(int i=0; i<len; i++){
//		data_len += sprintf(global_hb_string_buf + data_len, "%ld ", rawData[i]);
//		packet_len++;
//
//		if(packet_len > 10){
//					//send data
//					packet_len = 0;
//					data_len = 0;
//					/* message queue to send data message queue */
//					osStatus_t st = osMessageQueuePut(q_sendDataQueueId, global_hb_string_buf, 0, 0);
//					if(st != 0){
//						//Error_Handler(); //debug
//					}
//					/* Notify send data thread */
//					osThreadFlagsSet(t_sendDataThread, 0x01);
//					osDelay(1);
//					memset(global_hb_string_buf, '\0',MAX_MESSAGE_LEN);
//					//osDelay(100);
//		}
//
//
//	}
//	/* send CR and NEWLINE character */
//	char nw[] = " \r\n";
//	if(osMessageQueuePut(q_sendDataQueueId, nw, 0, 0) != osOK){
//		Error_Handler();
//	}
//	osThreadFlagsSet(t_sendDataThread, 0x01);
//	osDelay(500); //send all data to
//	/* disable hb_data_send_status_flag  : used to avoid sending other data from MCU as it can mix with adc raw data which can lead to  corrupt data */
//	hb_data_send_status_flag = 0;
//	osDelay(1);
//	__DSB(); //for task SYNC
//
//}


void Run_Hb(Hb_Running_Status running_status, GCODE_UNIT x_start, GCODE_UNIT y_start)
{
    const float LOCATION_PITCH_MM = 0.2f;   // step between locations inside a chamber
    const float CHAMBER_GAP_MM    = 5.3f;   // next chamber starts 4 mm after previous chamber's last position

    if (!running_status) {
        driveMotor(cm.steppers[AXIS_Y], cm.steppers[AXIS_Y]->Config.Steps_Per_mm*y_start*-1, cm.steppers[AXIS_Y]->Config.Steps_Per_mm * 10, ABSOLUTE_MODE);
        motor_running(cm.steppers[AXIS_Y]);
        driveMotor(cm.steppers[AXIS_X], cm.steppers[AXIS_X]->Config.Steps_Per_mm*x_start*-1, cm.steppers[AXIS_X]->Config.Steps_Per_mm * 10, ABSOLUTE_MODE);
        motor_running(cm.steppers[AXIS_X]);
        calibrate_intensity_values(&ADC_1);
    }

    driveMotor(cm.steppers[AXIS_Y],
               cm.steppers[AXIS_Y]->Config.Steps_Per_mm * y_start * -1,
               cm.steppers[AXIS_Y]->Config.Steps_Per_mm * 20,
               ABSOLUTE_MODE);
    motor_running(cm.steppers[AXIS_Y]);

    CN_EnableLED(true);

    float chamber_x_start = x_start;           // start of current chamber in mm
    for (uint8_t chamber_id = 0; chamber_id < NUM_CHAMBERS; chamber_id++)
    {
        // Scan this chamber’s locations
        for (uint8_t location = 0; location < NUM_LOCATIONS; location++)
        {
            float location_x_mm = chamber_x_start + (float)location * LOCATION_PITCH_MM;
            float target_steps_f = cm.steppers[AXIS_X]->Config.Steps_Per_mm * location_x_mm * -1.0f;
            int32_t steps = (int32_t)(target_steps_f);

            driveMotor(cm.steppers[AXIS_X], steps,
                       cm.steppers[AXIS_X]->Config.Steps_Per_mm * 10,
                       ABSOLUTE_MODE);
            motor_running(cm.steppers[AXIS_X]);

            for (uint8_t led = 0; led < NUM_LEDS; led++)
            {
                CN_SetExcitation(&DAC_1, hb_intensity_levels[led]);
                CN_SetLED(led);
                float average = get_average_intensity(&ADC_1, led);

                LED_Data *led_data = &hemo_data.chambers[chamber_id].location_data[location][led];

                if (running_status == calibration)
                {
                    led_data->reference = average;
                }
                else
                {
                    led_data->sample = average;

                    if (led_data->reference > 0.0f && average > 0.0f)
                        led_data->absorbance = log10f(led_data->reference / average);
                    else
                        led_data->absorbance = 0.0f;
                }
            }
        }

        float last_x_mm_of_this_chamber = chamber_x_start + ((float)(NUM_LOCATIONS - 1)) * LOCATION_PITCH_MM;
        chamber_x_start = last_x_mm_of_this_chamber + CHAMBER_GAP_MM;
    }

    verify_and_correct_data(running_status);
    if (running_status == measurement) {
        detect_bubbles();
        calculate_hemoglobin();
    }

    CN_SetExcitation(&DAC_1, 0);
    CN_EnableLED(false);
}


void calculate_hemoglobin() {
    float adjusted_sum = 0.0f;

    for (int chamber = 0; chamber < NUM_CHAMBERS; ++chamber) {
        for (int led = 0; led < NUM_LEDS; ++led) {
            float ref = hemo_data.chambers[chamber].average[led].reference;
            float sample = hemo_data.chambers[chamber].average[led].sample;

            float absorbance = (ref > 0.0f && sample > 0.0f)
                                ? log10f(ref / sample)
                                : 0.0f;

            hemo_data.chambers[chamber].average[led].absorbance = absorbance;
        }

        // Now calculate (Cyan - IR) for this chamber
        float cyan = hemo_data.chambers[chamber].average[CYAN_LED].absorbance;
        float ir   = hemo_data.chambers[chamber].average[IR_LED].absorbance;

        float corrected = cyan - ir;
        if (corrected < 0.0f) corrected = 0.0f;  // Optional clamp

        adjusted_sum += corrected;
    }

//    adjusted_sum = adjusted_sum*CORRECTION_SLOPE + CORRECTION_INTERCEPT ;

    hemo_data.diff_concentration[0] = adjusted_sum * HB_SLOPE + HB_INTERCEPT;  // Hemoglobin
    hemo_data.diff_concentration[1] = adjusted_sum * HCT_SLOPE + HCT_INTERCEPT;  // Hematocrit

//    hemo_data.diff_concentration[0] = hemo_data.diff_concentration[0] * CORRECTION_K + CORRECTION_F;  // Hemoglobin
//    hemo_data.diff_concentration[1] = hemo_data.diff_concentration[1] * CORRECTION_K + CORRECTION_F;  // Hematocrit

//    calculate_hb_and_hbo2_concentration();
}


void motor_running(TMC5160STEPPER* stepper){
	uint8_t moving_flag = 1;
	while(moving_flag){
		if(ismoving(stepper) == false){
			moving_flag = 0;
		}
	}
}


void Capture_LED_Intensity_Curve(void)
{
    CN_EnableLED(true);

    for (uint8_t led = 0; led < NUM_LEDS; led++)
    {

        CN_SetLED(led);
        delay_us(100);

        uint8_t max_idx = max_intensity_index[led];

        for (uint8_t intensity_idx = 0; intensity_idx < max_idx; intensity_idx++)
        {
            uint8_t intensity = intensity_levels[intensity_idx];
            CN_SetExcitation(&DAC_1, intensity);
            delay_us(100);

            // Discard first 400 readings
            for (uint16_t i = 0; i < 400; i++) {
                take_reading(&ADC_1);
                delay_us(20);
            }

            // Average last 600 readings
            uint64_t sum = 0;
            for (uint16_t i = 0; i < 600; i++) {
                sum += take_reading(&ADC_1);
                delay_us(20);
            }

            float average = (float)sum / 600.0f;
            intensity_data[led][intensity_idx] = average;

        }
    }

    CN_EnableLED(false);
    CN_SetExcitation(&DAC_1, 0);
}


void verify_and_correct_data(Hb_Running_Status running_status) {
    float dummy_buffer[NUM_LOCATIONS];
    scan_index = 0;

    for (int chamber = 0; chamber < NUM_CHAMBERS; ++chamber) {
        for (int led = 0; led < NUM_LEDS; ++led) {

            for (int loc = 0; loc < NUM_LOCATIONS; ++loc) {
                LED_Data *data = &hemo_data.chambers[chamber].location_data[loc][led];
                dummy_buffer[loc] = (running_status == calibration) ? data->reference : data->sample;
            }

            float average = compare_and_correct(dummy_buffer);

            if (running_status == calibration) {
                hemo_data.chambers[chamber].average[led].reference = average;
            } else {
                hemo_data.chambers[chamber].average[led].sample = average;
            }
        }
    }
}

void sort_float_array(float *arr, int size) {
    for (int i = 1; i < size; ++i) {
        float key = arr[i];
        int j = i - 1;
        while (j >= 0 && arr[j] > key) {
            arr[j + 1] = arr[j];
            j--;
        }
        arr[j + 1] = key;
    }
}

// Helper: Compute median from a float array
float compute_median(float *arr, int size) {
    float temp[NUM_LOCATIONS];
    for (int i = 0; i < size; ++i) {
        temp[i] = arr[i];
    }

    sort_float_array(temp, size);

    if (size % 2 == 0) {
        return (temp[size / 2 - 1] + temp[size / 2]) / 2.0f;
    } else {
        return temp[size / 2];
    }
}

float compare_and_correct(float *buff) {
    float median = compute_median(buff, NUM_LOCATIONS);
    float filtered_sum = 0.0f;
    int valid_count = 0;

    for (int i = 0; i < NUM_LOCATIONS; ++i) {
        float deviation = ((buff[i] - median) / median) * 100.0f;
        bool is_deviation = (deviation < -THRESHOLD_PERCENT || deviation > THRESHOLD_PERCENT);

        deviation_buffer[scan_index++] = is_deviation;

        if (!is_deviation) {
            filtered_sum += buff[i];
            valid_count++;
        }
    }

    return (valid_count > 0) ? (filtered_sum / valid_count) : 0.0f;
	float sum =0;
	for(uint8_t i=0;i<NUM_LOCATIONS;i++){
	  sum+=buff[i];
	}
	return sum/8.0f;
}


void detect_bubbles() {
    for (int chamber = 0; chamber < NUM_CHAMBERS; ++chamber) {
        for (int loc = 0; loc < NUM_LOCATIONS; ++loc) {
            int deviation_count = 0;
            int base_index = chamber * NUM_LEDS * NUM_LOCATIONS + loc;

            for (int led = 0; led < NUM_LEDS; ++led) {
                int index = base_index + led * NUM_LOCATIONS;
                if (deviation_buffer[index]) {
                    deviation_count++;
                }
            }

            bubble_flags[chamber][loc] = (deviation_count == NUM_LEDS);
        }
    }
}

bool is_sample_error() {
    int bubble_count = 0;

    for (int chamber = 0; chamber < NUM_CHAMBERS; ++chamber) {
        for (int loc = 0; loc < NUM_LOCATIONS; ++loc) {
            if (bubble_flags[chamber][loc]) {
                bubble_count++;
                if (bubble_count > 2) {
                    return true;  // Early exit if threshold exceeded
                }
            }
        }
    }

    return false;  // No error if 2 or fewer bubbles
}

void inject_dummy_bubbles() {
    memset(deviation_buffer, 0, sizeof(deviation_buffer));  // Clear all entries

    // Simulate bubble at chamber 0, location 1
    for (int led = 0; led < NUM_LEDS; ++led) {
        int index = 0 * NUM_LEDS * NUM_LOCATIONS + led * NUM_LOCATIONS + 1;
        deviation_buffer[index] = true;
    }

    // Simulate bubble at chamber 1, location 3
    for (int led = 0; led < NUM_LEDS; ++led) {
        int index = 1 * NUM_LEDS * NUM_LOCATIONS + led * NUM_LOCATIONS + 3;
        deviation_buffer[index] = true;
    }

    // Simulate bubble at chamber 1, location 4
    for (int led = 0; led < NUM_LEDS; ++led) {
        int index = 1 * NUM_LEDS * NUM_LOCATIONS + led * NUM_LOCATIONS + 4;
        deviation_buffer[index] = true;
    }
}

void calculate_hb_and_hbo2_concentration() {
    float delta_A[3];  // For 502, 536, 660 nm (LEDs 1, 2, 3)

    for (int i = 0; i < 3; ++i) {
        int led_index = i + 1;  // LEDs 1, 2, 3 correspond to 502, 536, 660
        float A_ch3 = hemo_data.chambers[2].average[led_index].absorbance - hemo_data.chambers[2].average[IR_LED].absorbance;
        float A_ch2 = hemo_data.chambers[1].average[led_index].absorbance - hemo_data.chambers[1].average[IR_LED].absorbance;
        delta_A[i] = (A_ch3 - A_ch2) / PATH_DIFF_CM;  // Convert to per cm
    }

    float hbO2 = 0.0f, hb = 0.0f;

    for (int i = 0; i < 3; ++i) {
        hbO2 += extinction_inv[0][i] * delta_A[i];
        hb   += extinction_inv[1][i] * delta_A[i];
    }

    hemo_data.diff_concentration[0] = hb;    // Hb
    hemo_data.diff_concentration[1] = hbO2;  // HbO2
}


float get_average_intensity(ADC_Handle *adc,uint8_t led)
{
	uint16_t skip_samples = 400;
	if (led == CYAN_LED || led == GREEN_LED){
		skip_samples = 2000;
	}

    for (uint16_t i = 0; i < skip_samples; i++) {
        take_reading(adc);
        delay_us(20);
    }

    float filtered = 0.0f;
    float sum_filtered = 0.0f;
    uint16_t sample_count = 1000;

    // Apply IIR filtering on next 600 samples and average the filtered values
    for (uint16_t i = 0; i < sample_count; i++) {
        float sample = (float)take_reading(adc);

        if (i == 0)
            filtered = sample;
        else
            filtered = IIR_ALPHA * sample + (1.0f - IIR_ALPHA) * filtered;

        sum_filtered += filtered;
        delay_us(20);
    }

    // Return average of the filtered signal
    return sum_filtered / (float)sample_count;
//    return filtered;
}


//void calibrate_intensity_values(ADC_Handle *h_adc){
//
//	const float target[NUM_LEDS] = LED_STANDARD_VALUES;
//	CN_EnableLED(true);
//
//	for (int i = 0; i < NUM_LEDS; i++) {
//
//		CN_SetLED(i);
//		CN_SetExcitation(&DAC_1, hb_intensity_levels[i]);
//		float intensity = get_average_intensity(h_adc, i);
//
//		if(intensity > target[i]){
//			while(intensity > target[i]){
//				hb_intensity_levels[i]--;
//				CN_SetExcitation(&DAC_1, hb_intensity_levels[i]);
//				intensity = get_average_intensity(h_adc, i);
//			}
//
//		}
//		else{
//			while(intensity < target[i]){
//				hb_intensity_levels[i]++;
//				CN_SetExcitation(&DAC_1, hb_intensity_levels[i]);
//				intensity = get_average_intensity(h_adc, i);
//			}
//
//		}
//	}
//
//	CN_EnableLED(false);
//}

uint32_t map_24_to_17(uint32_t input)
{
    if (input > 0xFFFFFF) input = 0xFFFFFF; // clamp
    return (uint32_t)(((uint64_t)input * 0xFFFFF) / 0xFFFFFF);
}


static inline int clamp_i32(int v, int lo, int hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline float measure_intensity(ADC_Handle *h_adc, int led, int dac_code) {
    CN_SetExcitation(&DAC_1, (uint16_t)dac_code);
    // If your analog chain needs it, add a tiny settle delay here.
    return get_average_intensity(h_adc, led);
}

void calibrate_intensity_values(ADC_Handle *h_adc)
{
    const float target[NUM_LEDS] = LED_STANDARD_VALUES;

    CN_EnableLED(true);

    for (int led = 0; led < NUM_LEDS; ++led) {
        CN_SetLED(led);

        // Initial search bounds and starting guess
        int lo  = DAC_MIN_CODE;
        int hi  = DAC_MAX_CODE;

        // If you already have a reasonable previous code, optionally narrow the window a bit
        int seed = (int)hb_intensity_levels[led];
        if (seed >= DAC_MIN_CODE && seed <= DAC_MAX_CODE) {
            const int window = 256; // shrink initial search if desired
            lo = clamp_i32(seed - window, DAC_MIN_CODE, DAC_MAX_CODE);
            hi = clamp_i32(seed + window, DAC_MIN_CODE, DAC_MAX_CODE);
        }

        const float t      = target[led];
        const float tol    = fmaxf(fabsf(t) * (CAL_TOL_PCT * 0.01f), CAL_TOL_ABS);

        // Track the best code seen (handles noise & non-ideal monotonicity)
        int   best_code = seed;
        float best_err  = INFINITY;

        // Optional: evaluate seed first
        if (seed >= lo && seed <= hi) {
            float y0   = measure_intensity(h_adc, led, seed);
            float err0 = fabsf(y0 - t);
            best_err   = err0;
            best_code  = seed;
            if (err0 <= tol) {
                hb_intensity_levels[led] = (uint16_t)seed;
                continue; // already good enough
            }
        }

        // Binary search toward target
        for (int it = 0; it < CAL_MAX_ITERS && lo <= hi; ++it) {
            int mid   = lo + ((hi - lo) >> 1);
            float y   = measure_intensity(h_adc, led, mid);
            float err = y - t;

            // Keep best-so-far
            float aerr = fabsf(err);
            if (aerr < best_err) {
                best_err  = aerr;
                best_code = mid;
                if (best_err <= tol) {
                    break; // good enough
                }
            }

            // Move bounds assuming monotonic: higher DAC -> higher intensity
            if (err < 0.0f) {
                lo = mid + 1;
            } else {
                hi = mid - 1;
            }
        }

        // Final small local sweep around best to truly pick the nearest code
        int sweep_lo = clamp_i32(best_code - CAL_LOCAL_SWEEP, DAC_MIN_CODE, DAC_MAX_CODE);
        int sweep_hi = clamp_i32(best_code + CAL_LOCAL_SWEEP, DAC_MIN_CODE, DAC_MAX_CODE);
        for (int code = sweep_lo; code <= sweep_hi; ++code) {
            float y   = measure_intensity(h_adc, led, code);
            float err = fabsf(y - t);
            if (err < best_err) {
                best_err  = err;
                best_code = code;
                if (best_err <= tol) break;
            }
        }

        // Apply the chosen code
        best_code = clamp_i32(best_code, DAC_MIN_CODE, DAC_MAX_CODE);
        hb_intensity_levels[led] = (uint16_t)best_code;
        CN_SetExcitation(&DAC_1, (uint16_t)best_code);
        // (Optional) you could verify one last reading here if you want
    }

    CN_EnableLED(false);
}

void calibrate_sample_values(ADC_Handle *h_adc){

    const float target[NUM_LEDS] = SAMPLE_STANDARD_INTENSITY_VALUES;

    CN_EnableLED(true);

    for (int led = 0; led < NUM_LEDS; ++led) {
        CN_SetLED(led);

        // Initial search bounds and starting guess
        int lo  = DAC_MIN_CODE;
        int hi  = DAC_MAX_CODE;

        // If you already have a reasonable previous code, optionally narrow the window a bit
        int seed = (int)hb_intensity_levels[led];
        if (seed >= DAC_MIN_CODE && seed <= DAC_MAX_CODE) {
            const int window = 256; // shrink initial search if desired
            lo = clamp_i32(seed - window, DAC_MIN_CODE, DAC_MAX_CODE);
            hi = clamp_i32(seed + window, DAC_MIN_CODE, DAC_MAX_CODE);
        }

        const float t      = target[led];
        const float tol    = fmaxf(fabsf(t) * (CAL_TOL_PCT * 0.01f), CAL_TOL_ABS);

        // Track the best code seen (handles noise & non-ideal monotonicity)
        int   best_code = seed;
        float best_err  = INFINITY;

        // Optional: evaluate seed first
        if (seed >= lo && seed <= hi) {
            float y0   = measure_intensity(h_adc, led, seed);
            float err0 = fabsf(y0 - t);
            best_err   = err0;
            best_code  = seed;
            if (err0 <= tol) {
                hb_intensity_levels[led] = (uint16_t)seed;
                continue; // already good enough
            }
        }

        // Binary search toward target
        for (int it = 0; it < CAL_MAX_ITERS && lo <= hi; ++it) {
            int mid   = lo + ((hi - lo) >> 1);
            float y   = measure_intensity(h_adc, led, mid);
            float err = y - t;

            // Keep best-so-far
            float aerr = fabsf(err);
            if (aerr < best_err) {
                best_err  = aerr;
                best_code = mid;
                if (best_err <= tol) {
                    break; // good enough
                }
            }

            // Move bounds assuming monotonic: higher DAC -> higher intensity
            if (err < 0.0f) {
                lo = mid + 1;
            } else {
                hi = mid - 1;
            }
        }

        // Final small local sweep around best to truly pick the nearest code
        int sweep_lo = clamp_i32(best_code - CAL_LOCAL_SWEEP, DAC_MIN_CODE, DAC_MAX_CODE);
        int sweep_hi = clamp_i32(best_code + CAL_LOCAL_SWEEP, DAC_MIN_CODE, DAC_MAX_CODE);
        for (int code = sweep_lo; code <= sweep_hi; ++code) {
            float y   = measure_intensity(h_adc, led, code);
            float err = fabsf(y - t);
            if (err < best_err) {
                best_err  = err;
                best_code = code;
                if (best_err <= tol) break;
            }
        }

        // Apply the chosen code
        best_code = clamp_i32(best_code, DAC_MIN_CODE, DAC_MAX_CODE);
        hb_intensity_levels[led] = (uint16_t)best_code;
        CN_SetExcitation(&DAC_1, (uint16_t)best_code);
        // (Optional) you could verify one last reading here if you want
    }

    CN_EnableLED(false);

}

