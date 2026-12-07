

#include "Array_operations.h"



/**
 * Checks if the first array is a subset of the second array up to the given length.
 *
 * @param array1 The first array to check as a subset.
 * @param array2 The second array to check against.
 * @param length1 The length of the first array.
 * @param length2 The length of the second array.
 *
 * @return 1 if array1 is a subset of array2 up to the given length, 0 otherwise.
 */
bool isSubset_flag(int32_t* array1, int32_t* array2, int32_t length1, int32_t length2) {
    // Check if the length of the first array is greater than the length of the second array
    if (length1 > length2) {
        return false;
    }
    int8_t found=true;
    int found_per_iter;

    // Check if each element of the first array is present in the second array
    for (int i = 0; i < length1; i++) {
    	if(array1[i]<0)
    		continue;
    	found_per_iter = 0;
        for (int j = 0; j < length2; j++) {

            if (array1[i] == array2[j]) {
            	found_per_iter = true;
            	array2[j] = -1; //removing found element
                break;
            }
        }
        if (found_per_iter == 0) {
        	found = false;
        }
    }

    return found; // All elements of the first array found in the second array
}


/**
 * Calculates the length of the array without a negative element.
 *
 * @param array The array to calculate the length for.
 *
 * @return The length of the array up to the occurrence of a negative element.
 */

uint32_t num_of_pos(int32_t* array,uint32_t length_of_array){
	uint32_t len=0;
	for(uint32_t i=0;i<length_of_array;i++){
		if(array[i] >=0 )
			len++;
	}
	return len;
}


