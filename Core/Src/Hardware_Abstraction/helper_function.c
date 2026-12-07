#include "hardware_layer.h"


/**
 * @brief delay function.
 *
 * @param  param1  duration in microsecond.
 * @return         None.
 *
 * @note
 * @retval
 */
void delay_us(uint32_t us) {
    // The number of cycles required for a 1 µs delay
	//// Estimate: 1 iteration = ~4 cycles, so adjust accordingly
	uint32_t iterations_per_us = SystemCoreClock / 1000000 / 4;
    uint32_t cycles = us * iterations_per_us;

    // Delay loop
    for (volatile uint32_t i = 0; i < cycles; i++) {
        // Do nothing
    }
}
