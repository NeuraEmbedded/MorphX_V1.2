/*
 * util.h
 *
 *  Created on: 13-Jul-2023
 *      Author: Ajith Pinninti
 */

#ifndef SRC_UTIL_UTIL_H_
#define SRC_UTIL_UTIL_H_

#include "Array_operations.h"
#include "linkedlist.h"
#include "bit_operations.h"
#include "Arithmeti_Operations.h"
#include "error_status.h"
#include "global.h"

/* delay function */
#define Delay_ms(ms) osDelay(osKernelGetTickFreq() * (ms) / 1000)

/* Get time stamp after */
uint32_t getKernelTickCount();
/* Array Operations */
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
uint32_t Length_upto_neg(int32_t* array);

/****** Global Scope Variables and Functions ******/
#include "Driver_Config.h"
//*** vector utilities ***

extern float vector[AXES]; // vector of axes for passing to subroutines

#define clear_vector(a) (memset(a,0,sizeof(a)))
#define	copy_vector(d,s) (memcpy(d,s,sizeof(d)))

float get_axis_vector_length(const float a[], const float b[]);
uint8_t vector_equal(const float a[], const float b[]);
float *set_vector(float x, float y, float z, float a, float b, float c);
float *set_vector_by_axis(float value, uint8_t axis);

//*** math utilities ***

float min3(float x1, float x2, float x3);
float min4(float x1, float x2, float x3, float x4);
float max3(float x1, float x2, float x3);
float max4(float x1, float x2, float x3, float x4);
//float std_dev(float a[], uint8_t n, float *mean);

//*** string utilities ***

//#ifdef __ARM
//char_t * strcpy_U( char_t * dst, const char_t * src );
//#endif

uint8_t isnumber(char_t c);
char_t *escape_string(char_t *dst, char_t *src);
char_t *pstr2str(const char *pgm_string);
char_t fntoa(char_t *str, float n, uint8_t precision);
uint16_t compute_checksum(char_t const *string, const uint16_t length);

//*** other utilities ***

uint32_t SysTickTimer_getValue(void);

//**** Math Support *****

#ifndef square
#define square(x) ((x)*(x))		/* UNSAFE */
#endif

// side-effect safe forms of min and max
#ifndef max
#define max(a,b) \
   ({ __typeof__ (a) termA = (a); \
      __typeof__ (b) termB = (b); \
	  termA>termB ? termA:termB; })
#endif

#ifndef min
#define min(a,b) \
	({ __typeof__ (a) term1 = (a); \
	   __typeof__ (b) term2 = (b); \
	   term1<term2 ? term1:term2; })
#endif

#ifndef avg
#define avg(a,b) ((a+b)/2)
#endif

#ifndef EPSILON
#define EPSILON		((float)0.00001)		// allowable rounding error for floats
//#define EPSILON 	((float)0.000001)		// allowable rounding error for floats
#endif

#ifndef fp_EQ
#define fp_EQ(a,b) (fabs(a-b) < EPSILON)	// requires math.h to be included in each file used
#endif
#ifndef fp_NE
#define fp_NE(a,b) (fabs(a-b) > EPSILON)	// requires math.h to be included in each file used
#endif
#ifndef fp_ZERO
#define fp_ZERO(a) (fabs(a) < EPSILON)		// requires math.h to be included in each file used
#endif
#ifndef fp_NOT_ZERO
#define fp_NOT_ZERO(a) (fabs(a) > EPSILON)	// requires math.h to be included in each file used
#endif
#ifndef fp_FALSE
#define fp_FALSE(a) (a < EPSILON)			// float is interpreted as FALSE (equals zero)
#endif
#ifndef fp_TRUE
#define fp_TRUE(a) (a > EPSILON)			// float is interpreted as TRUE (not equal to zero)
#endif

// Constants
#define MAX_LONG (2147483647)
#define MAX_ULONG (4294967295)
#define MM_PER_INCH (25.4)
#define INCHES_PER_MM (1/25.4)
#define MICROSECONDS_PER_MINUTE ((float)60000000)
#define uSec(a) ((float)(a * MICROSECONDS_PER_MINUTE))

#define RADIAN (57.2957795)
//		M_PI is pi as defined in math.h
//		M_SQRT2 is radical2 as defined in math.h
#ifndef M_SQRT3
#define M_SQRT3 (1.73205080756888)
#endif


#endif /* SRC_UTIL_UTIL_H_ */
