/*
 * TMC4361_eval.h
 *
 *  Created on: Mar 27, 2024
 *      Author: Ajith Pinninti
 */

#ifndef SRC_TMC4361_EVAL_H_
#define SRC_TMC4361_EVAL_H_
//#include "Stepper_Drivers/BoardAssignment.h"
#include "TMC4361A.h"
//#include "Hardware_Abstraction/fastio.h"
#include "main.h"
//#include "stm32f4xx_hal.h"
#include "TMCStepper.h"

extern void TMC4361A_write_datagram(TMC4361ATypeDef *tmc4361A, uint8_t address, uint8_t x1, uint8_t x2, uint8_t x3, uint8_t x4);

// Initialize TMC4361A function
void TMC4361A_init(TMC4361ATypeDef* tmc4361A);

// Callback function for configuration
void configCallback(TMC4361ATypeDef *tmc4361A, ConfigState state);

// SPI read-write function
void tmc4361A_readWriteArray(uint8_t channel, uint8_t *data, size_t length);

// just to test the IC ( it'll out the step and dir output in the pins of the tmc6214
void tmc4361A_test_IC();

void tmc4361A_conn_test(TMC4361ATypeDef* tmc4361A);//testing the data communication
void tmc4361A_test_IC(); // testing the IC by giving bare registers values


/* configurng the register int he tmc4361 along with encoders */
void tmc4361_encoder_config(TMC4361ATypeDef* tmc4361A);

/* finding encoder compensation values */
stat_t TMC4361_Encoder_Triangular_wave_compensation(TMC4361ATypeDef* tmc4361A);
/* testing the different motion profiles */
void tmc4361_movement_test(TMC4361ATypeDef* tmc4361A);

/* setting up the back emf beta and sramp setting for movement */
void tmc4361A_closed_loop_calib(TMC4361ATypeDef* tmc4361A);

/* setting up the interrupt */
void tmc4361_intr_config(TMC4361ATypeDef* tmc4361A);

/* setting up all the paratmeter for movemen with closed loop */
void tmc4361A_closed_loop_setup(TMC4361ATypeDef* tmc4361A);


/*
 * Helper functions
 */

void TMC4361A_write_datagram(TMC4361ATypeDef *tmc4361A, uint8_t address, uint8_t x1, uint8_t x2, uint8_t x3, uint8_t x4);

void TMC4361A_send_data(uint8_t address, uint32_t value);
#endif /* SRC_TMC4361_EVAL_H_ */
