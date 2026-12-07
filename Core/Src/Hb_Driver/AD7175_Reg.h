/*
 * AD7175_Reg.h
 *
 *  Created on: May 24, 2024
 *      Author: Sugam Patel
 */

#ifndef SRC_DRIVERS_INC_AD7175_REG_H_
#define SRC_DRIVERS_INC_AD7175_REG_H_

/*! AD7175 registers list*/

#include "stdint.h"

typedef struct _st_reg
{
	int32_t addr;
    int32_t size;
}ADC_reg_t;

static const ADC_reg_t ADC_registers[] = {
    {0x00, 1}, // STATUS
    {0x01, 2}, // ADCMODE
    {0x02, 2}, // IFMODE
    {0x03, 3}, // REGCHECK
    {0x04, 3}, // DATA
    {0x06, 2}, // GPIOCON
    {0x07, 2}, // ID
    {0x10, 2}, // CH0
    {0x11, 2}, // CH1
    {0x12, 2}, // CH2
    {0x13, 2}, // CH3
    {0x20, 2}, // SETUPCON0
    {0x21, 2}, // SETUPCON1
    {0x22, 2}, // SETUPCON2
    {0x23, 2}, // SETUPCON3
    {0x28, 2}, // FILTCON0
    {0x29, 2}, // FILTCON1
    {0x2A, 2}, // FILTCON2
    {0x2B, 2}, // FILTCON3
    {0x30, 3}, // OFFSET0
    {0x31, 3}, // OFFSET1
    {0x32, 3}, // OFFSET2
    {0x33, 3}, // OFFSET3
    {0x38, 3}, // GAIN0
    {0x39, 3}, // GAIN1
    {0x3A, 3}, // GAIN2
    {0x3B, 3}  // GAIN3
};

typedef enum {
    STATUS = 0,
    ADCMODE,
    IFMODE,
    REGCHECK,
    DATA,
    GPIOCON,
    ID,
    CH0,
    CH1,
    CH2,
    CH3,
    SETUPCON0,
    SETUPCON1,
    SETUPCON2,
    SETUPCON3,
    FILTCON0,
    FILTCON1,
    FILTCON2,
    FILTCON3,
    OFFSET0,
    OFFSET1,
    OFFSET2,
    OFFSET3,
    GAIN0,
    GAIN1,
    GAIN2,
    GAIN3,
    NUM_REGS // Number of registers
} register_enum_t;


typedef union {
    uint8_t value;
    struct {
        uint8_t RA : 6,  // Read/Write Address
                RW : 1,  // Read/Write bit
                WEN : 1; // communication Enable
    };
} COMMS_Reg_t;


typedef union {
    uint8_t value;
    struct {
        uint8_t CHANNEL : 2,   // Channel number
                RESERVED : 2,  // Reserved bit
                REG_ERROR : 1, // Register Error
                CRC_ERROR : 1, // CRC Error
                ADC_ERROR : 1, // ADC Error
                RDY : 1;       // Ready
    };
} STATUS_Reg_t;


typedef union {
    uint16_t value;
    struct {
        uint16_t RESERVED3 : 2,  // Reserved bit
                 CLOCKSEL : 2,   // Clock Select
                 MODE : 3,       // Mode
                 RESERVED2 : 1,  // Reserved bits
                 DELAY : 3,      // Delay
                 RESERVED1 : 2,  // Reserved bit
                 SING_CYC : 1,   // Single Cycle
                 HIDE_DELAY : 1, // Hide Delay
                 REF_EN : 1;     // Reference Enable
    };
} ADCMODE_Reg_t;


typedef union {
    uint16_t value;
    struct {
        uint16_t WL16 : 1,        // Word Length 16
                 RESERVED4 : 1,   // Reserved bit
                 CRC_EN : 2,      // CRC Enable
                 RESERVED3 : 1,   // Reserved bits
                 REG_CHECK : 1,   // Register Check
                 DATA_STAT : 1,   // Data Status
                 CONTREAD : 1,    // Continuous Read
                 DOUT_RESET : 1,  // Data Output Reset
                 RESERVED2 : 2,   // Reserved bits
                 IOSTRENGTH : 1,  // IO Strength
                 ALT_SYNC : 1,    // Alternate Sync
                 RESERVED1 : 3;   // Reserved bits
    };
} IFMODE_Reg_t;


typedef union {
    uint32_t value;
    struct {
        uint32_t REGISTER_CHECK : 24; // Register Check
    };
} REGCHECK_Reg_t;


typedef union {
    uint32_t value;
    struct {
        uint32_t DATA : 24; // Data
    };
} DATA_Reg_t;


typedef union {
    uint16_t value;
    struct {
        uint16_t GP_DATA0 : 1, // General Purpose Data 0
                 GP_DATA1 : 1, // General Purpose Data 1
                 OP_EN0 : 1,   // Output Enable 0
                 OP_EN1 : 1,   // Output Enable 1
                 IP_EN0 : 1,   // Input Enable 0
                 IP_EN1 : 1,   // Input Enable 1
                 RESERVED2 : 2,// Reserved bits
                 ERR_DAT : 1,  // Error Data
                 ERR_EN : 2,   // Error Enable
                 SYNC_EN : 1,  // Sync Enable
                 MUX_IO : 1,   // MUX IO
                 RESERVED1 : 3;// Reserved bits
    };
} GPIOCON_Reg_t;


typedef union {
    uint16_t value;
    struct {
        uint16_t ID : 16; // ID
    };
} ID_Reg_t;


typedef union {
    uint16_t value;
    struct {
        uint16_t AINNEG : 5,    // Analog Input Negative
                 AINPOS : 5,    // Analog Input Positive
                 RESERVED2 : 2, // Reserved bit
                 SETUP_SEL : 2, // Setup Selection
                 RESERVED1 : 1, // Reserved bit
                 CH_EN : 1;     // Channel Enable
    };
} CH_Reg_t;


typedef union {
    uint16_t value;
    struct {
        uint16_t RESERVED3 : 4,
		         REF_SEL : 2,    // Reference Select
                 RESERVED2 : 1,  // Reserved bit
                 BURNOUT_EN : 1, // Burnout Enable
                 AINBUF_NEG : 1, // Analog Input Buffer Negative
                 AINBUF_POS : 1, // Analog Input Buffer Positive
                 REFBUF_NEG : 1, // Reference Buffer Negative
                 REFBUF_POS : 1, // Reference Buffer Positive
                 BI_UNIPOLAR : 1,// Bipolar/Unipolar
                 RESERVED1 : 3;  // Reserved bits
    };
} SETUPCON_Reg_t;


typedef union {
    uint16_t value;
    struct {
        uint16_t ODR : 5,        // Output Data Rate
                 ORDER : 2,      // Filter Order
                 RESERVED2 : 1,  // Reserved bit
                 ENHFILT : 3,    // Enhanced Filter
                 ENHFILTEN : 1,  // Enhanced Filter Enable
                 RESERVED1 : 3,  // Reserved bit
                 SINC3_MAP : 1;  // SINC3 Map
    };
} FILTCON_Reg_t;


typedef union {
    uint32_t value;
    struct {
        uint32_t OFFSET : 24; // Offset
    };
} OFFSET_Reg_t;


typedef union {
    uint32_t value;
    struct {
        uint32_t GAIN : 24; // Gain
    };
} GAIN_Reg_t;


typedef enum {
    DELAY_0us   = 0x0, // 0 µs
    DELAY_4us   = 0x1, // 4 µs
    DELAY_16us  = 0x2, // 16 µs
    DELAY_40us  = 0x3, // 40 µs
    DELAY_100us = 0x4, // 100 µs
    DELAY_200us = 0x5, // 200 µs
    DELAY_500us = 0x6, // 500 µs
    DELAY_1ms   = 0x7  // 1 ms
} ADCMODE_Delay;


typedef enum {
    CONTINUOUS_CONVERSION = 0x0, // Continuous conversion mode
    SINGLE_CONVERSION     = 0x1, // Single conversion mode
    STANDBY               = 0x2, // Standby mode
    POWER_DOWN            = 0x3, // Power-down mode
    INTERNAL_OFFSET_CALIB = 0x4, // Internal offset calibration
    SYSTEM_OFFSET_CALIB   = 0x6, // System offset calibration
    SYSTEM_GAIN_CALIB     = 0x7  // System gain calibration
} ADCMODE_Mode;


typedef enum {
    INTERNAL_OSC           = 0x0, // Internal oscillator
    INTERNAL_OSC_OUTPUT    = 0x1, // Internal oscillator output on XTAL2/CLKIO pin
    EXTERNAL_CLOCK_INPUT   = 0x2, // External clock input on XTAL2/CLKIO pin
    EXTERNAL_CRYSTAL       = 0x3  // External crystal on XTAL1 and XTAL2/CLKIO pins
} ADCMODE_ClockSel;

typedef enum {
    CRC_DISABLED             = 0x0, // CRC disabled
    XOR_CHECKSUM_ENABLED     = 0x1, // XOR checksum enabled for register read transactions
    CRC_CHECKSUM_ENABLED     = 0x2  // CRC checksum enabled for read and write transactions
} IFMODE_CRC_En;

typedef enum {
    ERR_DISABLED              = 0x0, // Disabled
    ERR_INPUT                 = 0x1, // SYNC/ERROR is an error input
    ERR_OUTPUT_OPEN_DRAIN     = 0x2, // SYNC/ERROR is an open-drain error output
    ERR_GP_OUTPUT             = 0x3  // SYNC/ERROR is a general-purpose output
} GPIOCON_ERR_En;

typedef enum {
    SETUP_0 = 0x0, // Setup 0
    SETUP_1 = 0x1, // Setup 1
    SETUP_2 = 0x2, // Setup 2
    SETUP_3 = 0x3  // Setup 3
} CH_SETUP_SEL;

typedef enum {
    AINPOS_AIN0 = 0x00,            // AIN0 (default)
    AINPOS_AIN1 = 0x01,            // AIN1
    AINPOS_AIN2 = 0x02,            // AIN2
    AINPOS_AIN3 = 0x03,            // AIN3
    AINPOS_AIN4 = 0x04,            // AIN4
    AINPOS_TEMP_SENSOR_POS = 0x11, // Temperature sensor+
    AINPOS_TEMP_SENSOR_NEG = 0x12, // Temperature sensor−
    AINPOS_AVDD1_AVSS_DIV5_POS = 0x13, // ((AVDD1 − AVSS)/5)+ (analog input buffers must be enabled)
    AINPOS_AVDD1_AVSS_DIV5_NEG = 0x14, // ((AVDD1 − AVSS)/5)− (analog input buffers must be enabled)
    AINPOS_REF_POS = 0x15,         // REF+
    AINPOS_REF_NEG = 0x16          // REF−
} CH_AINPOS;

typedef enum {
    AINNEG_AIN0 = 0x00,            // AIN0
    AINNEG_AIN1 = 0x01,            // AIN1 (default)
    AINNEG_AIN2 = 0x02,            // AIN2
    AINNEG_AIN3 = 0x03,            // AIN3
    AINNEG_AIN4 = 0x04,            // AIN4
    AINNEG_TEMP_SENSOR_POS = 0x11, // Temperature sensor+
    AINNEG_TEMP_SENSOR_NEG = 0x12, // Temperature sensor−
    AINNEG_AVDD1_AVSS_DIV5_POS = 0x13, // ((AVDD1 − AVSS)/5)+
    AINNEG_AVDD1_AVSS_DIV5_NEG = 0x14, // ((AVDD1 − AVSS)/5)−
    AINNEG_REF_POS = 0x15,         // REF+
    AINNEG_REF_NEG = 0x16          // REF−
} CH_AINNEG;

typedef enum {
    REF_EXTERNAL       = 0x0, // External Reference
    REF_INTERNAL_2V5   = 0x2, // Internal 2.5 V Reference
    REF_AVDD1_AVSS     = 0x3  // AVDD1 − AVSS
} SETUPCON_REF_SEL;

typedef enum {
    ENHFILT_27SPS_47dB = 0x2,      // 27 SPS, 47 dB rejection, 36.7 ms settling
    ENHFILT_25SPS_62dB = 0x3,      // 25 SPS, 62 dB rejection, 40 ms settling
    ENHFILT_20SPS_86dB = 0x5,      // 20 SPS, 86 dB rejection, 50 ms settling
    ENHFILT_1667SPS_92dB = 0x6     // 16.67 SPS, 92 dB rejection, 60 ms settling
} FILTCON0_ENHFILT;

typedef enum {
    ORDER_SINC5_SINC1 = 0x0,  // Sinc5 + sinc1 (default)
    ORDER_SINC3 = 0x3         // Sinc3
} FILTCON0_ORDER;

// Enumeration for ODR0 field
typedef enum {
    ODR_250000 = 0x00,    // 250,000
    ODR_125000 = 0x01,    // 125,000
    ODR_62500  = 0x02,    // 62,500
    ODR_50000  = 0x03,    // 50,000
    ODR_31250  = 0x04,    // 31,250
    ODR_25000  = 0x05,    // 25,000
    ODR_15625  = 0x06,    // 15,625
    ODR_10000  = 0x07,    // 10,000
    ODR_5000   = 0x08,    // 5,000
    ODR_2500   = 0x09,    // 2,500
    ODR_1000   = 0x0A,    // 1,000
    ODR_500    = 0x0B,    // 500
    ODR_3975   = 0x0C,    // 397.5
    ODR_200    = 0x0D,    // 200
    ODR_100    = 0x0E,    // 100
    ODR_5992   = 0x0F,    // 59.92
    ODR_4996   = 0x10,    // 49.96
    ODR_20     = 0x11,    // 20
    ODR_1666   = 0x12,    // 16.66
    ODR_10     = 0x13,    // 10
    ODR_5      = 0x14     // 5
} FILTCON_ODR;

typedef enum{

	INTERNAL_ZERO_SCALE = 0,
	SYSTEM_ZERO_SCALE,
	SYSTEM_FULL_SCALE

}CALIBRATION_MODES;

#endif /* SRC_DRIVERS_INC_AD7175_REG_H_ */
