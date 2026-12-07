#ifndef ARRAY_OPERATIONS_H
#define ARRAY_OPERATIONS_H

#include <stdbool.h>
#include <stdint.h>

/**
 * Checks if the first array is a subset of the second array up to the given length.
 *
 * @param array1 The first array to check as a subset.
 * @param array2 The second array to check against.
 * @param length1 The length of the first array.
 * @param length2 The length of the second array.
 *
 * @return true if array1 is a subset of array2 up to the given length, false otherwise.
 */

bool isSubset_flag(int32_t* array1, int32_t* array2, int32_t length1, int32_t length2);

/**
 * Calculates the length of the array up to the occurrence of a negative element.
 *
 * @param array The array to calculate the length for.
 *
 * @return The length of the array up to the occurrence of a negative element.
 */

uint32_t num_of_pos(int32_t* array,uint32_t length_of_array);

#endif /* ARRAY_OPERATIONS_H */
