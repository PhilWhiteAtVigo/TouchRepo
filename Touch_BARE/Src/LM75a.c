/**************************************************************************
 * project:		Touch_BARE
 * File:		LM75a.c
 * Synopsis:	Contains functionality set up, read from and write to the LM75a
 * 				   temperature sensor device
 * 				   Functions provided are:
 * 				         LM75aInit()	-	 initialise the device
 * 				         LM75aRead()	-	Read from the LM75aevide
 * 				         LM75aWrite	-	writeto the Lm75a device
 * 				         LM75aConvertTemp()	-	convert LM75a value to temperature
 * 				         *****************************************************/

/*****************************************************************************
 * Function:	LM75aInit
 * Synopsis:	Initialise (configure) the LM75a device for operation.
 * Argumentsa:	pointer to LM75a handler structure
 * Retval:	none
 * *************************************************************************/

#include "I2C_IO.h"
#include "LM75a.h"
#include "main.h"		// for 'Delay' function

#define LM75a_11BIT_RESOLUTION		0.125f		// deg C

void
LM75aInit(I2C_HandleTypeDef * phI2C)
{
    uint8_t config;

    // Set the LM75a configuration register
    config = LM75a_CONFIG_OSQUE_1     |		  // queue  value = 1
             LM75a_CONFIG_OSPOL_LO    |		  //  O/S active low
             LM75a_CONFIG_OSMODE_COMP |		  // O/S mode compaqrator, not interrupt
             LM75a_CONFIG_PWR_NORMAL;		  // device operation mode normal

    phI2C->u8CmdReg = LM75a_DEV_REG_CONFIG;     // point to the config register
    phI2C->u8TxBuff[0] = config;                   // configuration data byte
    phI2C->u16TxCount = 1;
    phI2C->u32ErrorCode = I2CMasterMemWrite(phI2C);
    Delay(1000);                       // wait 1ms to complete
    if (phI2C->u32ErrorCode != 0)
    {
    	I2CError("LM75a.c", "LM75aInit", "I2CMasterMemWrite", phI2C->u32ErrorCode);
    }
}

/*****************************************************************************
 * Function:	LM75aRun()
 * Synopsis:	Read the LM75a device temperature.
 * Arguments:	LM75a I2C handle
 * Retval:		none
 * ***************************************************************************/
void
LM75aRun(I2C_HandleTypeDef * phI2C)
{
	float fConversionRslt;
	int16_t i16Rslt;
	uint8_t u8MSB, u8LSB;

	// Reset the I2C Device Address
	phI2C->u8DevAddr = LM75A_I2C_DEVICE_ADDRESS;

	// Fetch the LM75a temperature value (16 bits)
	phI2C->u8CmdReg= LM75a_DEV_REG_TEMP;
	phI2C->u16TxCount = 0;
	phI2C->u16RxCount = 2;
	phI2C->u32ErrorCode = I2CMasterMemRead(phI2C);
	if (phI2C->u32ErrorCode != 0)
		{
		I2CError("LM75a.c", "LM75aRun", "Read Temp", phI2C->u32ErrorCode);
		}
	// Temperature is returned as high 11 bits of 16-bit value using 2-complement format
	u8MSB = phI2C->u8RxBuff[0];
	u8LSB = phI2C->u8RxBuff[1];
	i16Rslt = ((u8MSB << 8) | u8LSB) >> (16 - LM75a_TEMP_11BIT_BITS);

	fConversionRslt = LM75aConvertTemp(i16Rslt);
	__NOP();		// Set up dynamic breakpoint: "Temperature=%f\n", fConversionRslt
	(void)fConversionRslt;
}


 /****************************************************************************
  * Function:	LM75aConvertTemp(
  * Synopsis:	Convert LM75a returned value to temperature
  * Arguments:	Normalised 16-bit result
  * Retval:		Temperature as float
  *****************************************************************************/
 float
 LM75aConvertTemp(int16_t i16Rslt)
 {
	 int sign;
	 sign = +1;
	 if (i16Rslt & 0x400)
		 	 sign = -1;

	 float fConversionRslt = sign * i16Rslt * (LM75a_11BIT_RESOLUTION);

	 // code here
	 return fConversionRslt;
 }
