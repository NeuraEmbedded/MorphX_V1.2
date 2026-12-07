/*
 * bit_operation.c
 *
 *  Created on: 15-Jul-2023
 *      Author: Ajith Pinninti
 */

/* return first apperance of 1 in number */
#include "stdio.h"
#include "stdint.h"
#include "util.h"

uint32_t firstSetBitPosition(uint32_t number) {
    if (number == 0) {
        return -1;  // No set bit found
    }

    uint32_t position = 0;
    while ((number & 1) == 0) {
        number >>= 1;
        position++;
    }

    return position;
}

uint32_t countSetBits(uint32_t number) {
    uint32_t count = 0;
    while (number != 0) {
        count += number & 1;
        number >>= 1;
    }
    return count;
}
/*
 * This will replace 1 in the motionState bits each bit position represet axis from LSB
 * flag_array contains current moving axis
 * flag_array_len - lenght of valid axis in flag array ( flag_array consists -1 to represent no axis )
 */
uint32_t setMotionFlag(uint32_t motionState,int32_t* flag_array, uint32_t flag_array_len){

	for(uint32_t i=0;i<flag_array_len;i++){
		motionState = (motionState) | ( 1 << flag_array[i]); /* adding flag 1 to motion axis flags*/
	}

	return motionState;
}
