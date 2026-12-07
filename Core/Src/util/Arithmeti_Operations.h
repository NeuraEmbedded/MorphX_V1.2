/*
 * Arithmeti_Operations.h
 *
 *  Created on: Jan 6, 2024
 *      Author: Ajith Pinninti
 */

#ifndef SRC_UTIL_ARITHMETI_OPERATIONS_H_
#define SRC_UTIL_ARITHMETI_OPERATIONS_H_
#include "stdint.h"

int32_t constrain(int32_t value, int32_t lowerBound, int32_t upperBound);

float constrain_float(float value, float lowerBound, float upperBound);
#endif /* SRC_UTIL_ARITHMETI_OPERATIONS_H_ */
