/*
 * bit_operations.h
 *
 *  Created on: 20-Jul-2023
 *      Author: Ajith Pinninti
 */

#ifndef SRC_UTIL_BIT_OPERATIONS_H_
#define SRC_UTIL_BIT_OPERATIONS_H_

/* Bit operations */

uint32_t firstSetBitPosition(uint32_t number);

uint32_t countSetBits(uint32_t number);

uint32_t setMotionFlag(uint32_t motionState,int32_t* flag_array, uint32_t flag_array_len);

#endif /* SRC_UTIL_BIT_OPERATIONS_H_ */
