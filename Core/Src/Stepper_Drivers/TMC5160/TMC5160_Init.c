/*
MIT License

Copyright (c) 2016 Mike Estee

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
*/

#include "../TMCStepper.h"


#include "main.h"
#include "hardware_layer.h"



//const static  float default_RS = 0.075;

/* Memory Pool creation  for stepper structures */
/*
 * Here we are creating a static memory allocation for max motor driver to handle future conflicts
 */

TMC5160STEPPER StructPool[MAX_MOTOR_DRIVERS];
volatile int Current_motor_index = 0;

void Init_Stepper(void){

	Current_motor_index = 0;
}
/*
 * @note:- SPI should be CPOL 1 and CPHA 1 (SPIMODE03 in arduino)
 * MSBFIRST
 *
 * pinCS_port - CS_pin port
 * pinCS_pin  - CS_pin
 * Axis		  -  index of axis
 * is_ext_control - controlling by external controller or inbuilt motion controller
 * 					(e.g. true - controlling by external controller with step/dir signals )
 *
 */
TMC5160STEPPER* TMC5160Stepper( GPIO_TypeDef *pinCS_port, uint16_t pinCS_pin, uint16_t Axis, uint8_t is_ext_control)
{

		/* exceed number of motor drivers */
	if( Axis > MAX_MOTOR_DRIVERS ){
		return NULL;
	}
	TMC5160STEPPER* stepper = &StructPool[Axis];

	memset(stepper,0,sizeof(TMC5160STEPPER));

	stepper->Config._fclk = DEFAULT_F_CLK;// DEFAULT_F_CLK
	stepper->Config.vel_reg_const =((float)stepper->Config._fclk / (float)(1ul << 24)); // For unit conversion
	stepper->Config.accel_reg_const = ((float)stepper->Config._fclk * (float)stepper->Config._fclk / (512.0*256.0) / (float)(1ul<<24) ); // for unit conversion

	stepper ->Config.WRITE_ACCESS = 0x80;
	stepper ->Config._uStepCount = 256;
	stepper->Config.Steps_Per_mm = 1; /* Need to change based on the motor conversion factor */


	stepper->Status._lastRegisterReadSuccess =false;
	stepper->Status.Homed = true; /* todo:- Need to change to false, ( true during debugging only ) */

	if(Axis == 4){
		stepper->init.hspi = HB_SPI_HANDLERPtr;
	}
	else {
		stepper->init.hspi = TMC_SPI_Handle_ptr;
	}

	stepper->init.CS_pin_port = pinCS_port;
	stepper->init.CS_pin_num = pinCS_pin;

	stepper->Motion.CurrentPos = 0;
	stepper->Motion.NextPos = 0;
	stepper->Motion._currentRampMode = POSITIONING_MODE;


	GPIO_Write_Pin(pinCS_port, pinCS_pin, PIN_HIGH);
	return stepper;

}


void _Stepper_CS_Enable(TMC5160STEPPER* stepper)
{

	GPIO_Write_Pin(stepper->init.CS_pin_port, stepper->init.CS_pin_num, PIN_LOW);
}

void _Stepper_CS_Disable(TMC5160STEPPER* stepper)
{
	GPIO_Write_Pin(stepper->init.CS_pin_port, stepper->init.CS_pin_num, PIN_HIGH);
}

uint32_t readRegister(TMC5160STEPPER* stepper,uint8_t address)
{
	uint32_t value = 0;

	if(stepper == NULL)
		return 0;
#if ( IS_TMC4361_CONNECTED_TO_TMC5160_DIRECTLY == 1 )


	static uint8_t _address =0 ;
	static uint32_t _data = 0 ;
	if( stepper->init.is_ext_con == 1){
		/* requesting the required address */
			_address = (0x6D | 0x80);
			_data 	 = address;

			TMC4361A_write_datagram(stepper->init.ext_obj, _address, BYTE(_data, 3), BYTE(_data, 2), BYTE(_data, 1), BYTE(_data, 0));

			_address = (0x6C | 0x80);
			_data    = 0x00;
			TMC4361A_write_datagram(stepper->init.ext_obj, _address, BYTE(_data, 3), BYTE(_data, 2), BYTE(_data, 1), BYTE(_data, 0));
			/*
			 * Todo:- Need to implement auto interrupt based data transfer not based on the delay
			 */

		/* giving again to get the data */
			_address = (0x6D | 0x80);
			_data 	 = address;

			TMC4361A_write_datagram(stepper->init.ext_obj, _address, BYTE(_data, 3), BYTE(_data, 2), BYTE(_data, 1), BYTE(_data, 0));

			_address = (0x6C | 0x80);
			_data    = 0x00;
			TMC4361A_write_datagram(stepper->init.ext_obj, _address, BYTE(_data, 3), BYTE(_data, 2), BYTE(_data, 1), BYTE(_data, 0));

		/* reading data from the connected driver */
			value = tmc4361A_readInt(stepper->init.ext_obj,TMC4361A_COVER_DRV_LOW_RD);
			return value;

		}


#endif


	// request the read for the address
	_Stepper_CS_Enable(stepper);
	SPI_Transmit(stepper->init.hspi, &address,1 );
	uint8_t tx_data = 0x00;
	SPI_Transmit(stepper->init.hspi, &tx_data,1);
	SPI_Transmit(stepper->init.hspi, &tx_data,1);
	SPI_Transmit(stepper->init.hspi, &tx_data,1);
	SPI_Transmit(stepper->init.hspi, &tx_data,1);

	_Stepper_CS_Disable(stepper);

	delay_us(1);

	// read it in the second cycle
	_Stepper_CS_Enable(stepper);
	SPI_Transmit(stepper->init.hspi, &address,1);
	tx_data = 0x00;
	value |= (uint32_t)SPI_Transmit(stepper->init.hspi, &tx_data,1) << 24;
	value |= (uint32_t)SPI_Transmit(stepper->init.hspi, &tx_data,1) << 16;
	value |= (uint32_t)SPI_Transmit(stepper->init.hspi, &tx_data,1) << 8;
	value |= (uint32_t)SPI_Transmit(stepper->init.hspi, &tx_data,1);
	_Stepper_CS_Disable(stepper);

	stepper->Status._lastRegisterReadSuccess = true; // In SPI mode there is no way to know if the TMC5160 is plugged...


	return value;
}



uint8_t writeRegister( TMC5160STEPPER* stepper, uint8_t address, uint32_t data)
{


	uint8_t tx_data = 0x00;

	if(stepper == NULL){
		return STAT_ERROR;
		Error_Handler(); /* for debugging purposes */
	}
#if ( IS_TMC4361_CONNECTED_TO_TMC5160_DIRECTLY == 1 )
	static uint8_t _address =0 ;
	static uint32_t _data = 0 ;

	if( stepper->init.is_ext_con == 1){

			_address = (0x6D | 0x80);
			_data 	 = (address | 0x80); /* adding write bit */

			TMC4361A_write_datagram(stepper->init.ext_obj, _address, BYTE(_data, 3), BYTE(_data, 2), BYTE(_data, 1), BYTE(_data, 0));

			_address = (0x6C | 0x80);
			_data    = data;
			TMC4361A_write_datagram(stepper->init.ext_obj, _address, BYTE(_data, 3), BYTE(_data, 2), BYTE(_data, 1), BYTE(_data, 0));

			/*
			 * Todo:- Need to implement auto interrupt based data transfer not based on the delay
			 */

			return STAT_OK;
		}


#endif
	// address register
	_Stepper_CS_Enable(stepper);

	tx_data =  address | stepper->Config.WRITE_ACCESS;
	SPI_Transmit(stepper->init.hspi,&tx_data,1);

	//sending register values
	tx_data = (data & 0xFF000000) >> 24;
	SPI_Transmit(stepper->init.hspi, &tx_data,1);
	tx_data = (data & 0xFF0000) >> 16;
	SPI_Transmit(stepper->init.hspi, &tx_data,1 );
	tx_data = (data & 0xFF00) >> 8;
	SPI_Transmit(stepper->init.hspi, &tx_data,1);
	tx_data =  (data & 0xFF);
	SPI_Transmit(stepper->init.hspi, &tx_data,1);

	_Stepper_CS_Disable(stepper);


	return STAT_OK;
}

uint8_t writeValue( TMC5160STEPPER* stepper, uint64_t data)
{	uint8_t tx_data = 0x00;
	// address register
	_Stepper_CS_Enable(stepper);
	tx_data = (data & 0xFF00000000) >> 32;
	uint8_t status = 	SPI_Transmit(MOTOR_DRIVER_SPI_HANDLERPtr,&tx_data,1);
	//sending register values
	tx_data = (data & 0xFF000000) >> 24;
	SPI_Transmit(MOTOR_DRIVER_SPI_HANDLERPtr,&tx_data,1);
	tx_data = (data & 0xFF0000) >> 16 ;
	SPI_Transmit(MOTOR_DRIVER_SPI_HANDLERPtr,&tx_data,1);
	tx_data =  (data & 0xFF00) >> 8;
	SPI_Transmit(MOTOR_DRIVER_SPI_HANDLERPtr,&tx_data,1);
	tx_data = (data & 0xFF);
	SPI_Transmit(MOTOR_DRIVER_SPI_HANDLERPtr,&tx_data,1);

	_Stepper_CS_Disable(stepper);

	return status;
}


uint8_t TMC5160_SPI_readStatus(TMC5160STEPPER* stepper)
{
	uint8_t tx_data = 0x00;
 	// read general config
 	_Stepper_CS_Enable(stepper);
 	tx_data = GCONF;
	uint8_t status = SPI_Transmit(MOTOR_DRIVER_SPI_HANDLERPtr, &tx_data,1);
	tx_data = 0x00;
 	// send dummy data
	SPI_Transmit(MOTOR_DRIVER_SPI_HANDLERPtr, &tx_data,1);
	SPI_Transmit(MOTOR_DRIVER_SPI_HANDLERPtr,&tx_data,1);
	SPI_Transmit(MOTOR_DRIVER_SPI_HANDLERPtr,&tx_data,1);
	SPI_Transmit(MOTOR_DRIVER_SPI_HANDLERPtr, &tx_data,1);
 	_Stepper_CS_Disable(stepper);

	return status;
}

