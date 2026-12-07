
#include "Arithmeti_Operations.h"

/**************Helper Functions ****************/

int32_t constrain(int32_t value, int32_t lowerBound, int32_t upperBound) {

	return (value < lowerBound) ? lowerBound : ((value > upperBound) ? upperBound : value);

}

/* limiting the value beween lower and upper bound given for floating values */
float constrain_float(float value, float lowerBound, float upperBound){
	return (value < lowerBound) ? lowerBound : ((value > upperBound) ? upperBound : value);
}
