/*****************************************************************************
 * Project:		STM32PE811ouchScreen
 * File:		Touch.c
 * Synopsis:	Contains initial functionality for I2C TouchScreen.
 * 				This version uses Bare Metal (no HAL).
 * 				The functionality here is identical to the video but with the
 * 				HAL functions replaced by bare metal equivalents.
 * Author:		SB + PLW
 ***************************************************************************/

// Required header files
//#include "stm32f4xx_hal.h"
#include "main.h"
#include "I2C_IO.h"
#include "GlobalDefs.h"
#include "Touch.h"
#include "SysTick.h"
#include <string.h>
#include <stdint.h>
#include <sys/unistd.h>

// Local-only definitions
#define STMPE811_DEVICE_ADDRESS		0x41
#define STMPE811_DEVICE_ID 			0x811

// Register addresses
#define STMPE811_REG_CHIP_ID_MSB		0x00
#define STMPE811_REG_CHIP_ID_LSB		0x01
#define STMPE811_REG_SYS_CTRL1			0x03
#define STMPE811_REG_SYS_CTRL2			0x04
#define STMPE811_REG_INT_STA			0x0B
#define STMPE811_REG_IO_AF				0x17
#define STMPE811_REG_ADC_CTRL1			0x20
#define STMPE811_REG_ADC_CTRL2			0x21
#define STMPE811_REG_TSC_CTRL			0x40
#define STMPE811_REG_FIFO_TH			0x4A
#define STMPE811_REG_FIFO_STA			0x4B
#define STMPE811_REG_FIFO_SIZE			0x4C
#define STMPE811_REG_TSC_FRACT_XYZ		0x56
#define STMPE811_REG_TSC_I_DRIVE		0x58
#define STMPE811_REG_TSC_DATA_NON_INC	0xD7
// Register values
#define REG_SYS_CTRL2_ADC_FCT			0x01
#define REG_SYS_CTRL2_TSC_FCT			0x02
#define REG_SYS_CTRL2_IO_FCT			0x04
#define REG_SYS_CTRL2_TS_FCT			0x08
#define REG_SYS_CTRL1_SOFT_RESET_ON		0x02
#define REG_SYS_CTRL1_SOFT_RESET_OFF	0x00
#define REG_SYS_CTRL1_12_BIT_ADC		(0x01 << 3)
#define REG_SYS_CTRL1_SAMPLE_TIME_80CLK (0x04 << 4)
#define REG_ADC_CTRL2_3_25MHz			0x01
#define REG_TSC_CFG_4_SAMPLES			(0x02 << 6)
#define REG_TSC_CFG_TOUCH_DELAY_500uS	(0x03 << 3)
#define REG_TSC_CFG_SETTING_TIME_500uS	0x02
#define REG_TSC__TS_CTRL_STATUS			0x80
#define REG_TO_AF_TOUCH_ID_ALL			0xF0

#define I2CxTIMEOUT						10		// milli-sec

// Local variable declarations
// I2C interface to use
I2C_HandleTypeDef hI2C;
// ID returned for device
uint16_t STMPE811_ID;
// Touch info
uint16_t u16TouchPointX, u16TouchPointY;	// X/Y locations for touch feedback
uint8_t u8TouchPointZ;
uint32_t ulTouchCount;						// number of touch events
uint8_t Value[2];						// declare array to hold I2C responses

//Local-onlt function prototypes
// I2C Helpers
//void I2CxWriteData(uint8_t u8Addr, uint8_t u8Reg, uint8_t *u8Value);
//uint8_t I2CxReadBuffer(uint8_t u8Addr, uint8_t u8Reg, uint8_t *pBuffer, uint16_t u16Length);
// STMPE811 functionality
void STMPE811TSGetXY(I2C_HandleTypeDef * phI2C, uint16_t *u16X, uint16_t *u16Y, uint8_t *u8Z);
uint8_t STMPE811TSDetectTouch(I2C_HandleTypeDef * phI2C);
void STMPE811TSStart(I2C_HandleTypeDef * phI2C);
void STMPE811IOEnableAF(I2C_HandleTypeDef * phI2C, uint8_t u8IOPin);


/****************************************************************************
 * Function:	STMPE811IOEnableAF()
 * Synopsis:	Enable GPIO Alternate Functions for use as 4-wire touch interface.
 * Arguments:	Device address
 * 				Pins to set to AF
 * RetVal:		none
 ************************************************************************/
void STMPE811IOEnableAF (I2C_HandleTypeDef *phI2C, uint8_t u8IOPin)
{
	uint8_t u8Tmp = 0;

	// Get the current AF register value
	phI2C->u8CmdReg = STMPE811_REG_IO_AF;		// Command Register Address
	phI2C->u16RxCount = 1;
	phI2C->u32ErrorCode  = I2CMasterMemRead(phI2C);
	if (phI2C->u32ErrorCode != 0)			// Check for error
		I2CError("Touch.c", "STMPE811IOEnableAF", "Read AF", phI2C->u32ErrorCode);

	// Enable the selected pins for Alternate function
	u8Tmp = phI2C->u8RxBuff[0];
	u8Tmp &= ~u8IOPin;		// Clear bit for pin

	// Write back new register value
	phI2C->u8TxBuff[0] = u8Tmp;
	phI2C->u16TxCount = 1;
	phI2C->u32ErrorCode  = I2CMasterMemWrite(phI2C);
	if (phI2C->u32ErrorCode != 0)			// Check for error
	{
		I2CError("touch.c", "STMPE811IOEnableAF", "Write AF", phI2C->u32ErrorCode);
	}
}

/***********************************************************************
 * Function:	STMPE811TSGetXY()
 * Synopsis:	Get the X/Y touch coordinates
 * Arguments:	pointer to X
 * 				pointer to Y
 * RetVal:		none
 ***********************************************************************/
void STMPE811TSGetXY (I2C_HandleTypeDef *phI2C, uint16_t *u16X, uint16_t *u16Y, uint8_t *u8Z)
{
//	uint8_t u8DataXYZ[4] = {0, 0, 0, 0};
	uint32_t ulDataXYZ;

	phI2C->u32ErrorCode = 0;

	// Read the request register
	phI2C->u8CmdReg = STMPE811_REG_TSC_DATA_NON_INC;		// Command Register Address
	phI2C->u8RxBuff[0] = phI2C->u8RxBuff[1]
					   = phI2C->u8RxBuff[2]
					   = phI2C->u8RxBuff[3]
					   = phI2C->u8RxBuff[4]
					   = phI2C->u8RxBuff[5] = 0x0;							// Clear Rx Buffer
		phI2C->u16RxCount = 4;									// Expected to return 4 bytes

	phI2C->u32ErrorCode = I2CMasterMemRead(phI2C);
	if (phI2C->u32ErrorCode != 0)
		I2CError("Touch.c", "STMPE811GetXY", "Get XYZ", phI2C->u32ErrorCode);

	// Calculate position values
	ulDataXYZ = ((phI2C->u8RxBuff[0] << 24) | (phI2C->u8RxBuff[1] << 16)
			                          	    | (phI2C->u8RxBuff[2] << 8)
											| (phI2C->u8RxBuff[3] << 0));
	*u16X = (ulDataXYZ >> 20) & 0x00000FFF;
	*u16Y = (ulDataXYZ >> 8)  & 0x00000FFF;
	*u8Z  = ulDataXYZ         & 0x000000FF;

	// Reset FIFO
	phI2C->u32ErrorCode = 0;

	phI2C->u8CmdReg = STMPE811_REG_FIFO_STA;
	phI2C->u8TxBuff[0] = 0x01;
	phI2C->u16TxCount = 1;
	phI2C->u32ErrorCode = I2CMasterMemWrite(phI2C);
	if (phI2C->u32ErrorCode != 0)
		I2CError("Touch.c", "STMPE811GetXY", "Reset FIFO", phI2C->u32ErrorCode);
	// Enable FIFO signal again
	phI2C->u8TxBuff[0] = 0x00;
	phI2C->u32ErrorCode = I2CMasterMemWrite(phI2C);
	if (phI2C->u32ErrorCode != 0)
	{
		I2CError("Touch.c", "STMPE811GetXY", "Enable FIFO", phI2C->u32ErrorCode);
	}

	return;
}

/*************************************************************************
 * Function:	STMPE811DetectTouch()
 * Synopsis:	Return whether a touch has been detected.
 * Arguments:	Device address
 * RetVal:		Touch detected state (TRUE/FALSE  (bool_t)
 **********************************************************************/
bool_t STMPE811TSDetectTouch(I2C_HandleTypeDef *phI2C)
{
	bool_t bState;
	bool_t bTouched = FALSE;

	// Read the touch status register and check for the status of the Z-bit
	phI2C->u8CmdReg = STMPE811_REG_TSC_CTRL;		// Command Register Address
	phI2C->u16TxCount = 0;
	phI2C->u16RxCount = 1;
	phI2C->u32ErrorCode  = I2CMasterMemRead(phI2C);
	if (phI2C->u32ErrorCode != 0)
		I2CError("Touch.c", "STMPE811TSDetectTouch", "Read TS status", phI2C->u32ErrorCode);
	bState = (phI2C->u8RxBuff[0] & REG_TSC__TS_CTRL_STATUS) == REG_TSC__TS_CTRL_STATUS;

	// Test bit
	if (bState)
	{
		// Bit set
		phI2C->u8CmdReg = STMPE811_REG_FIFO_SIZE;		// Command Register Address
		phI2C->u16TxCount = 0;
		phI2C->u16RxCount = 1;
		phI2C->u32ErrorCode= I2CMasterMemRead(phI2C);
		if (phI2C->u32ErrorCode != 0)
			I2CError("Touch.c", "STMPE811TSDetectTouch", "Read TS touched", phI2C->u32ErrorCode);
		if (phI2C->u8RxBuff[0] > 0)
		{
			// Touch detected
			bTouched = TRUE;
		}
	}
	else
	{
		// No touch detected
		// Reset FIFO
		phI2C->u32ErrorCode = 0;
		phI2C->u8CmdReg = STMPE811_REG_FIFO_STA;
		phI2C->u8TxBuff[0] = 1;
		phI2C->u16TxCount = 1;
		phI2C->u32ErrorCode = I2CMasterMemWrite(phI2C);
		if (phI2C->u32ErrorCode != 0)
			I2CError("Touch.c", "STMPE811TSDetectTouch", "Reset FIFO", phI2C->u32ErrorCode);
		// Enable the FIFO again
		phI2C->u8TxBuff[1] = 0;
		phI2C->u32ErrorCode  = I2CMasterMemWrite(phI2C);
		if (phI2C->u32ErrorCode != 0)
			I2CError("Touch.c", "STMPE811TSDetectTouch", "Enable FIFO", phI2C->u32ErrorCode);
	}

	return bTouched;
}

/******************************************************************************
 * Function:	STMPE811TSStart
 * Synopsis:	Touch Screen operations - initialise as needed
 * Arguments:	Device address
 * RetVal:		none
 ****************************************************************************/
void STMPE811TSStart (I2C_HandleTypeDef * phI2C)
{

	// Get current register value for CTRL2
	phI2C->u8CmdReg = STMPE811_REG_SYS_CTRL2;
	phI2C->u16TxCount = 0;
	phI2C->u16RxCount = 1;
	// Read the Mode value into u8RxBuff[0]
	phI2C->u32ErrorCode= I2CMasterMemRead(phI2C);
	// Save result as u8Mode (local)
	uint8_t u8Mode = phI2C->u8RxBuff[0];

	//Set the functionalities to beEnabled
	// Touch Screen Controller (TSC), ADC  and Temperature Sensor (TS)
	u8Mode  &= ~(REG_SYS_CTRL2_IO_FCT);

	// Write the new register value
	phI2C->u8TxBuff[0] = u8Mode;
	phI2C->u16TxCount = 1;
	if ((phI2C->u32ErrorCode = I2CMasterMemWrite(phI2C) != 0))
			I2CError("Touch.c", "STMPE811TSStart", "Set Mode TS, ADC, TempSensor", phI2C->u32ErrorCode);

	// Select TSC pins in TSC Alternate mode
	STMPE811IOEnableAF(phI2C, REG_TO_AF_TOUCH_ID_ALL);

	// Set the functionalities to be Enabled
	u8Mode &= ~(REG_SYS_CTRL2_TSC_FCT | REG_SYS_CTRL2_ADC_FCT | REG_SYS_CTRL2_TS_FCT);

	// Set the new register value
	// Note: temperature sensor needed to compensate for touch screen parameter.
	// ADC is used for 4-wire touch screen operation
	phI2C->u8CmdReg = STMPE811_REG_SYS_CTRL2;	// Command Reg Addr
	phI2C->u8TxBuff[0] = u8Mode;
	phI2C->u16TxCount = 1;
	if ((phI2C->u32ErrorCode= I2CMasterMemWrite(phI2C)) != 0)
		I2CError("Touch.c", "STMPE811TSStart", "Set Mode TS, ADC, TempSensor", phI2C->u32ErrorCode);

	// Select sample time - bit numbers and DC Reference
	phI2C->u8CmdReg = STMPE811_REG_ADC_CTRL1;		// Command Register Address
	phI2C->u8TxBuff[0] = REG_SYS_CTRL1_12_BIT_ADC | REG_SYS_CTRL1_SAMPLE_TIME_80CLK;
	phI2C->u16TxCount = 1;
	phI2C->u32ErrorCode= I2CMasterMemWrite(phI2C);
	// Wait for 5 milli-secs as the above seems to take time to complete
	//   internally and another command won't work.
	// I've not been able to find this in the Ref. document but it fails
	//   to initiate without it.
	// The rest of the configuration can go at full speed.
	Delay(5000);
	if (phI2C->u32ErrorCode != 0)
		I2CError("Touch.c", "STMPE811TSStart", "Set sample time", phI2C->u32ErrorCode);

	//Select the ADC clock speed: 3.25MHz
	phI2C->u8CmdReg = STMPE811_REG_ADC_CTRL2;		// Command Register Address
	phI2C->u8TxBuff[0] = REG_ADC_CTRL2_3_25MHz;
	phI2C->u16TxCount = 1;
	phI2C->u32ErrorCode = I2CMasterMemWrite(phI2C);
	if (phI2C->u32ErrorCode != 0)
		I2CError("Touch.c", "STMPE811TSStart", "Set ADC clock", phI2C->u32ErrorCode);

	//Select 2nF filter capacitor
	/* Configuration:
	 * 		Touch averaging control		4 samples   (0x02 << 6)
	 * 		Touch delay time			500uSec     (0x03 << 3)
	 * 		Panel driver setting time:	500uSec     (0x02)
	 */
	phI2C->u8CmdReg =  STMPE811_REG_TSC_CTRL;		// Command Register Address
	phI2C->u8TxBuff[0] = REG_TSC_CFG_4_SAMPLES          |
			 	 	 	 REG_TSC_CFG_TOUCH_DELAY_500uS  |
						 REG_TSC_CFG_SETTING_TIME_500uS;
	phI2C->u16TxCount = 1;
	phI2C->u32ErrorCode = I2CMasterMemWrite(phI2C);
	if (phI2C->u32ErrorCode != 0)
			I2CError("Touch.c", "STMPE811TSStart", "touch samples, delay, panel driver", phI2C->u32ErrorCode);

	// Configure touch threshold: single point reading
	phI2C->u8CmdReg = STMPE811_REG_FIFO_STA;
	phI2C->u8TxBuff[0] = 0x01;
	phI2C->u16TxCount = 1;
	phI2C->u32ErrorCode = I2CMasterMemWrite(phI2C);
	if (phI2C->u32ErrorCode != 0)
		I2CError("Touch.c", "STMPE811Start", "touch threshold", phI2C->u32ErrorCode);

	// Put the FIFO back in operational mode
	phI2C->u8CmdReg = STMPE811_REG_FIFO_STA;
	phI2C->u8TxBuff[0] = 0x00;
	phI2C->u16TxCount = 1;
	phI2C->u32ErrorCode = I2CMasterMemWrite(phI2C);
	if (phI2C->u32ErrorCode != 0)
		I2CError("Touch.c", "STMPE811Start", "reenable FIFO", phI2C->u32ErrorCode);

	/* Set the range and accuracy of the  pressure measurement
	 * 		Fractional part:	7
	 * 		Whole part:			1
	 */
	phI2C->u8CmdReg = STMPE811_REG_TSC_FRACT_XYZ;
	phI2C->u8TxBuff[0] = 0x01;
	phI2C->u16TxCount = 1;
	phI2C->u32ErrorCode|= I2CMasterMemWrite(phI2C);
	if (phI2C->u32ErrorCode != 0)
		I2CError("Touch.c", "STMPE811Start", "touch pressure", phI2C->u32ErrorCode);

	//Set the driving current capability of the device for TSC pins: 50mA
	phI2C->u8CmdReg = STMPE811_REG_TSC_I_DRIVE;
	phI2C->u8TxBuff[0] = 0x01;
	phI2C->u16TxCount = 1;
	phI2C->u32ErrorCode = I2CMasterMemWrite(phI2C);
	if (phI2C->u32ErrorCode != 0)
		I2CError("Touch.c", "STMPE811Start", "touch drive current", phI2C->u32ErrorCode);

	/* touch Screen Configuration
	 * 			No window tracking index
	 * 			XYZ acquisition mode
	 */
	phI2C->u8CmdReg = STMPE811_REG_TSC_CTRL;
	phI2C->u8TxBuff[0] = 0x01;
	phI2C->u16TxCount = 1;
	phI2C->u32ErrorCode = I2CMasterMemWrite(phI2C);
	if (phI2C->u32ErrorCode != 0)
		I2CError("Touch.c", "STMPE811Start", "touch window/acquisition", phI2C->u32ErrorCode);

	// Clear all the status pending bits, if any
	phI2C->u8CmdReg = STMPE811_REG_INT_STA;
	phI2C->u8TxBuff[0] = 0xFF;
	phI2C->u16TxCount = 1;
	phI2C->u32ErrorCode = I2CMasterMemWrite(phI2C);
	Delay(2000);
	if (phI2C->u32ErrorCode != 0)
		I2CError("Touch.c", "STMPE811Start", "clear sending bits", phI2C->u32ErrorCode);

	// Wait for 2 milli-secs
	Delay(2000);
}
	/*********************************************************************
	 * **    The STMPE811 device is now ready for use     ****************
	 * *******************************************************************/


/****************************************************************************
 * Function:	TouchInit()
 * Synopsis:	Initialise touch screen I2C interface
 * Arguments:	Handle to I2C interface to use
 * RetVal:		none
 ****************************************************************************/
 void TouchInit(I2C_HandleTypeDef *phI2C)
 {


	 // I2C3 has already been initialised at this point
	 //  and the Buffer pointers point to static memoryin main.c

	  // Shut down and restart the device
	  phI2C->u8CmdReg = STMPE811_REG_SYS_CTRL1;
	  phI2C->u8TxBuff[0] = REG_SYS_CTRL1_SOFT_RESET_ON;
	  phI2C->u16TxCount = 1;
	  phI2C->u32ErrorCode = I2CMasterMemWrite(phI2C);
	  Delay(10000);			// Pause for reset
	  if (phI2C->u32ErrorCode != 0)
		  I2CError("Touch.c", "TouchInit", "Shutdown device", phI2C->u32ErrorCode);

	  phI2C->u8TxBuff[0] = REG_SYS_CTRL1_SOFT_RESET_OFF;
	  phI2C->u16TxCount = 1;
	  phI2C->u32ErrorCode = I2CMasterMemWrite(phI2C);
	  Delay(2000);		// Pause for reset
	  if (phI2C->u32ErrorCode != 0)
		  I2CError("Touch.c", "TiuchInit", "Restart device", phI2C->u32ErrorCode);

	 // Start the touch screen operations
	 STMPE811TSStart(phI2C);
// ***********************************************************************

	 uint8_t ID[2];
	 // Read the device ID and check it is 0x811 (16 bits)
	 phI2C->u8CmdReg = STMPE811_REG_CHIP_ID_MSB;		// Command Register Address
	 phI2C->u16RxCount = 1;
	 phI2C->u32ErrorCode = I2CMasterMemRead(phI2C);
	 if (phI2C->u32ErrorCode != 0)
		  I2CError("Touch.c", "TouchInit", "Read ID MSB", phI2C->u32ErrorCode);
	 ID[0] = phI2C->u8RxBuff[0];

	 phI2C->u8CmdReg = STMPE811_REG_CHIP_ID_LSB;
	 phI2C->u16RxCount = 1;
	 phI2C->u32ErrorCode = I2CMasterMemRead(phI2C);
	  if (phI2C->u32ErrorCode != 0)
		  I2CError("Touch.c", "TouchInit", "Read ID LSB", phI2C->u32ErrorCode);
	  ID[1] = phI2C->u8RxBuff[0];

	 STMPE811_ID = (ID[0] << 8) | ID[1];
	 __NOP();
	 // trap if ID is incorrect
	 if (STMPE811_ID != 0x811)
		 while(1);
	 // end of TouchInit() function
 }

 /**************************************************************************
  * Function:	TouchProcess()
  * Synopsis:	Run the touch interface
  * 			Called from within the main.c loop
  * 			Arguments:	none
  * 			RetVal:		none
  **************************************************************************/
 void TouchProcess(I2C_HandleTypeDef * phI2C)
 {
	 // Reset I2C Device address
	 phI2C->u8DevAddr = TOUCHSCREEN_I2C_DEVICE_ADDRESS;

	 // Has touch been indicated?
	 bool_t bTouchDetected = STMPE811TSDetectTouch(phI2C);
	 if (bTouchDetected)
	 {
		 // Increment touch count and fetch X/Y Values for the touch point
		 ulTouchCount++;
		 STMPE811TSGetXY(phI2C, &u16TouchPointX, &u16TouchPointY, &u8TouchPointZ);
		 __NOP();		// Set dynamic breakpoint "X=%d  Y=%d  Z=%d\n", u16TouchPointX, u16TouchPointY, u16TouchPointZ
	 }
 }

 // End of touch.c source file

