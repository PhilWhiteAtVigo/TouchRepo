/*****************************************************************************
 * Project:		STM32PE811ouchScreen
 * File:		Touch.c
 * Synopsis:	Contains initial functionality for I2C TouchScreen.
 * 				This version uses Bare Metal (no HAL).
 * 				The functionality here is identical to the video but with the
 * 				HAL functions replaced by bare metal equivalents.
 * Author:		SB + PLW
 ***************************************************************************/

// Required heder files
//#include "stm32f4xx_hal.h"
#include "I2C_IO.h"
#include "GlobalDefs.h"
#include "touch.h"
#include <stdint.h>

// Local-only definitions
#define STMPE811_DEVICE_ADDRESS		0x82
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
uint32_t ulTouchCount;						// number of touch events
uint8_t Value[2];						// declare array to hold I2C responses

//Local-onlt function prototypes
// I2C Helpers
void I2CxWriteData(uint8_t u8Addr, uint8_t u8Reg, uint8_t u8Value);
uint8_t I2CxReadBuffer(uint8_t u8Addr, uint8_t u8Reg, uint8_t *pBuffer, uint16_t u16Length);
void I2CxError(void);
// STMPE811 functionality
void STMPE811TSGetXY(uint16_t *u16X, uint16_t *u16Y);
uint8_t STMPE811TSDetectTouch(uint8_t u8DeviceAddress);
void STMPE811TSStart(uint8_t u8DeviceAdress);

/************************
 *     Helper Functions
 *     *****************/
//  Local for I2CxWriteData()
/*************************************************************************8*
 * Function:	I2CxWriteData()
 * Synopsis:	Write data via the I2C communications
 * Arguments:	Device Address
 * 				Register address to write to
 * RetVal:		none
 *****************************************************************************/
void I2CxWriteData( uint8_t u8Addr, uint8_t u8Reg, uint8_t *u8Value)
{
	bool_t I2CStatus;

	// Write to the required register
	I2CStatus = I2CMemWrite(&hI2C, u8Addr, (uint16_t)u8Reg, I2C_MEMADD_SIZE_8BIT,
			                   &u8Value, 1, I2CxTIMEOUT);
	// Check the communications status
	if (I2CStatus == FALSE)
	{
		// Indicate error
		I2CxError();
	}
}

/*************************************************************************8*
 * Function:	I2CxReadData()
 * Synopsis:	Read the data via the I2C communications
 * Arguments:	Device Address
 * 				Register address to read from
 * RetVal:		none
 *****************************************************************************/
uint8_t I2CxReadData(uint8_t u8Addr, uint8_t u8Reg)
{
	bool_t I2CStatus;
	uint8_t u8Value = 0;

	// Read the register
	I2CStatus = I2CMemRead (&hI2C, u8Addr, u8Reg, I2C_MEMADD_SIZE_8BIT,
			                   &u8Value, 1, I2CxTIMEOUT);
	// Check the communications status
	if (I2CStatus == FALSE)
	{
		// Indicate error
		I2CxError();
	}
	return u8Value;
}

/****************************************************************************
 * Function:	I2CxReadBuffer()
 * Synopsis:	Read a number of registers from the device
 * Arguments:	Address of the device
 * 				Register address to read from (start)
 * 				Buffer to load data read into
 * 				Number of registers to read
 * RetVal:		error indicator
 ************************************************************************* */
bool_t I2CxReadBuffer(uint8_t u8Addr, uint8_t u8Reg, uint8_t *pu8Buffer, uint16_t u16Length)
{
	bool_t bErrorState = FALSE;
	bool_t I2CStatus;

	// Perform the required reaad/length
	I2CStatus = I2CMemRead(&hI2C, u8Addr, u8Reg, I2C_MEMADD_SIZE_8BIT,
							 pu8Buffer, u16Length,I2CxTIMEOUT);
	// Check the communications status
	if (I2CStatus == FALSE)
	{
		// Indicate error
		bErrorState = TRUE;
	}
	return bErrorState;
}

/**************************************************************************
 * Function:	I2CxError()
 * Synopsis:	Calle if ever there's an I2C comms error.
 * Aruments:	none
 * RetVal:		none
 ***************************************************************************/
void I2CxError (void)
{
	// Debugging breakpoint trap
	asm("nop");
}

/****************************************************************************
 * Function:	STMPE811IOEnableAF()
 * Synopsis:	Enable GPIO Alternate Functions for use as 4-wire touch interface.
 * Arguments:	Device address
 * 				Pins to set to AF
 * RetVal:		none
 ************************************************************************/
void STMPE811IOEnableAF ( uint8_t u8DevAddr, uint8_t u8IOPin)
{
	uint8_t u8Tmp = 0;

	// Get the current register value
	u8Tmp = I2CxReadData(u8DevAddr, STMPE811_REG_IO_AF);

	// Enable tyhe selected pins for Alternate function
	u8Tmp &= ~(uint8_t)u8IOPin;

	// Write back new register value
	I2CxWriteData(u8DevAddr, STMPE811_REG_IO_AF, u8Tmp);
}

/***********************************************************************
 * Function:	STMPE811TSGetXY()
 * Synopsis:	Get the X/Y touch coordinates
 * Arguments:	pointer to X
 * 				pointer to Y
 * RetVal:		none
 ***********************************************************************/
void STMPE811TSGetXY ( uint16_t *u16X, uint16_t *u16Y)
{
	uint8_t u8DataXYZ[4];
	uint32_t ulDataXYZ;

	// Read the request register
	I2CxReadBuffer(STMPE811_DEVICE_ADDRESS, STMPE811_REG_TSC_DATA_NON_INC,
					u8DataXYZ, sizeof(u8DataXYZ));
	// Calculate position values
	ulDataXYZ = ((u8DataXYZ[0] << 24) | (u8DataXYZ[1] << 16)
			                          | (u8DataXYZ[2] << 8)
									  | (u8DataXYZ[3] << 0));
	*u16X = (ulDataXYZ >> 20) & 0x00000FFF;
	*u16Y = (ulDataXYZ >>8) & 0x00000FFF;

	// Reset FIFO
	I2CxWriteData(STMPE811_DEVICE_ADDRESS, STMPE811_REG_FIFO_STA, 0x001);
	// Enable FIFO signal again
	I2CxWriteData(STMPE811_DEVICE_ADDRESS, STMPE811_REG_FIFO_STA, 0x00);
}

/*************************************************************************
 * Function:	STMPE811DetectTouch()
 * Synopsis:	Return whether a touch has been detected.
 * Arguments:	Device address
 * RetVal:		Touch detected state (TRUE/FALSE  (bool_t)
 **********************************************************************/
bool_t STMPE811TSDetectTouch(uint8_t u8DeviceAddress)
{
	bool_t bState;
	bool_t bTouched = FALSE;

	// Read the touch status register and check for the status of the Z-bit
	uint8_t u8Reslt = I2CxReadData(u8DeviceAddress, STMPE811_REG_TSC_CTRL);
	bState = ( u8Reslt & REG_TSC__TS_CTRL_STATUS	)
			   == REG_TSC__TS_CTRL_STATUS;
	// Bit set
	if (bState)
	{
		if (I2CxReadData(u8DeviceAddress, STMPE811_REG_FIFO_SIZE) > 0)
		{
			// Touch detected
			bTouched = TRUE;
		}
	}
	else
	{
		// No touch detected
		// Reset FIFO
		I2CxWriteData(u8DeviceAddress, STMPE811_REG_FIFO_STA, 0x01);
		// Enable the FIFO again
		I2CxWriteData(u8DeviceAddress, STMPE811_REG_FIFO_STA, 0x00);
	}

	return bTouched;
}

/******************************************************************************
 * Function:	STMPE811TSStart
 * Synopsis:	Touch Screen operations - initialise as needed
 * Arguments:	Device address
 * RetVal:		none
 ****************************************************************************/
void STMPE811TSStart (uint8_t u8DeviceAddress)
{
	uint8_t u8Mode;

	// Get current register value for CTRL2
	u8Mode = I2CxReadData(u8DeviceAddress, STMPE811_REG_SYS_CTRL2);

	//Set the functionalities to beEnabled
	// Touch Screen Controller (TSC), ADC  and Temperature Sensor (TS)
	u8Mode &= ~(REG_SYS_CTRL2_IO_FCT);

	// Write the new register value
	I2CxWriteData(u8DeviceAddress, STMPE811_REG_SYS_CTRL2, u8Mode);

	// Select TSC pins in TSC Alternate mode
	STMPE811IOEnableAF(u8DeviceAddress, REG_TO_AF_TOUCH_ID_ALL);

	// Set the functionalities to be Enabled
	//u8Mode &= ~(REG_SYS_CTRL2_TSC_FCT | REG_SYS_CTRL2_ADC_FCT);
	u8Mode &= ~(REG_SYS_CTRL2_TSC_FCT | REG_SYS_CTRL2_ADC_FCT | REG_SYS_CTRL2_TS_FCT);

	// Set the new register value
	// Note: temperature sensor needed to compensate for touch screen parameter.
	// ADC is used for 4-wire touch screen operation
	I2CxWriteData(u8DeviceAddress, STMPE811_REG_SYS_CTRL2, u8Mode);

	// Select sample time - bit numbers and DC Reference
	I2CxWriteData(u8DeviceAddress, STMPE811_REG_ADC_CTRL1,
					REG_SYS_CTRL1_12_BIT_ADC | REG_SYS_CTRL1_SAMPLE_TIME_80CLK);

	// Wait for 5 milli-secs as the above seems to take time to complete
	//   internally and another command won't work.
	// I've not been able to find this in the Ref. document but it fails
	//   to initiate without it.
	// The rest of the configuration can go at full speed.
	//HAL_Delay(5);

	//Select the ADC clock speed: 3.25MHz
	I2CxWriteData(u8DeviceAddress, STMPE811_REG_ADC_CTRL2, REG_ADC_CTRL2_3_25MHz);

	//Select 2nF filter capacitor
	/* Configuration:
	 * 		Touch averaging control		4 samples   (0x02 << 6)
	 * 		Touch delay time			500uSec     (0x03 << 3)
	 * 		Panel driver setting time:	500uSec     (0x02)
	 */
	I2CxWriteData(u8DeviceAddress, STMPE811_REG_TSC_CTRL,
									REG_TSC_CFG_4_SAMPLES         |
									REG_TSC_CFG_TOUCH_DELAY_500uS |
									REG_TSC_CFG_SETTING_TIME_500uS  );
	// Configure touch threshold: single point reading
	I2CxWriteData(u8DeviceAddress, STMPE811_REG_FIFO_STA, 0x01);

	/* Set the range and accuracy of the pressure ****
	 * 		Fractional part:	7
	 * 		Whole part:			1
	 */
	I2CxWriteData(u8DeviceAddress, STMPE811_REG_TSC_FRACT_XYZ, 0x01);

	//Set thge driving current capability of the device for TSC pins: 50mA
	I2CxWriteData(u8DeviceAddress, STMPE811_REG_TSC_I_DRIVE, 0x01);

	/* touch Screen Configuration
	 * 			No window tracking index
	 * 			XYZ acquisition mode
	 */
	I2CxWriteData(u8DeviceAddress, STMPE811_REG_TSC_CTRL, 0x01);

	// Clear all the status pending bits, if any
	I2CxWriteData(u8DeviceAddress, STMPE811_REG_INT_STA, 0xFF);

	// Wait for 2 millio-secs
	usleep(2000)

	/*********************************************************************
	 * **    The STMPE811 device is noiw ready for use     ****************
	 * *******************************************************************/

}

/****************************************************************************
 * Function:	TouchInit()
 * Synopsis:	Initialise touch screen I2C interface
 * Arguments:	Hanle to I2C interface to use
 * RetVal:		none
 ****************************************************************************/
 void TouchInit(I2C_HandleTypeDef New_hI2C)
 {
	 // Store the handler to the relevant I2C interface to use
	 hI2C = New_hI2C;

	 //See if we can fetch the device ID
	 // Shut down and restart the device
	 I2CxWriteData(STMPE811_DEVICE_ADDRESS, STMPE811_REG_SYS_CTRL1,
	 	 	 	 	 	 	 	 	 	 	 REG_SYS_CTRL1_SOFT_RESET_ON);
	 usleep(10000);
	 I2CxWriteData(STMPE811_DEVICE_ADDRESS, STMPE811_REG_SYS_CTRL1,
	 	 	 	 	 	 	 	 	 	 	 REG_SYS_CTRL1_SOFT_RESET_OFF);
	 usleep(2000);

	 hI2C.ErrorCode = 0;		// ops above set ErrorCode to 32; reset


	 // Start the touch screen operations
	 STMPE811TSStart(STMPE811_DEVICE_ADDRESS);

	 // Read the device ID and check it is 0x811 (16 bits)
	 uint8_t ID[2] ={0,0};
	 ID[0] = I2CxReadData(STMPE811_DEVICE_ADDRESS,
			 	  	  	  STMPE811_REG_CHIP_ID_MSB);
	 ID[1] = I2CxReadData(STMPE811_DEVICE_ADDRESS,
			 	  	  	  STMPE811_REG_CHIP_ID_LSB);
	 STMPE811_ID = (ID[0] << 8) | ID[1];
	 __NOP();
	 // end of TouchInit() function
 }

 /********************************************************************************
  * Function:	Test811ID()
  * Synopsis:	Fetch the 811 device's two-byte ID and compare to the expected
  * 			 value., which is 0x*11.
  * Arguments:	Pointer to I2C3 handle.
  * RetVal:		bool_t, TRUE = OK, IDs match; FALSE IDs do not match.
  *******************************************************************************/
 bool_t Test811ID(I2C_HandleTypeDef *phI2C)
 {
	 // Fetch the STMPE811 device's ID (expected to be ox8011)
	 // Use the blocking (will wait until complete) HAL function to read data via I2C
	 // Read the least significant byte
	 bool_t I2CStatus;		// declare a 'status' variable

	I2CStatus = I2CMemRead ( phI2C,						// I2C interface
			 	 	 	 	 	STMPE811_DEVICE_ADDRESS,	// slave device address + write bit
								STMPE811_REG_CHIP_ID_LSB,	// device registeraddress
								I2C_MEMADD_SIZE_8BIT,		// mem. size perr address (8-bit)
								&Value[0],					// address of where to store value
								1,							// Number of addresses to read
								 I2CxTIMEOUT);				// Timeout period if slave
	 	 	 	 	 	 	 	 	 	 	 	 	 	 	//    doesn't respond
	 // Check the communications status
	 if (I2CStatus == FALSE)
	 {
		 // debug break point trap
		 __NOP();
	 }

	 // Read the most significant byte
	 I2CStatus = I2CMemRead ( &hI2C,						// I2C interface
			 	 	 	 	 	STMPE811_DEVICE_ADDRESS,	// slave device address + write bit
								STMPE811_REG_CHIP_ID_MSB,	// device register address
								I2C_MEMADD_SIZE_8BIT,		// mem. size perr address (8-bit)
								&Value[1],					// address of where to store value
								1,							// Number of addresses to read
								 I2CxTIMEOUT);				// Timeout period if slave
	 	 	 	 	 	 	 	 	 	 	 	 	 	 	//    doesn't respond
	 // Check the communications status
	 if (I2CStatus == FALSE)
	 {
		 // debug break point trap
		 asm("nop");
	 }

	 // Formulate the ID Value
	 STMPE811_ID = Value[0] | (Value[1] << 8);

	 return (STMPE811_ID == STMPE811_DEVICE_ID);		// return TRUE/FALSE

 }

 /**************************************************************************
  * Function:	TouchProcess()
  * Synopsis:	Run the touch interface
  * 			Called from within the main.c loop
  * 			Arguments:	none
  * 			RetVal:		none
  **************************************************************************/
 void TouchProcess(void)
 {
	 // Has touch been indicated?
	 bool_t bTouchDetected = STMPE811TSDetectTouch(STMPE811_DEVICE_ADDRESS);
	 if (bTouchDetected)
	 {
		 // Increment touch count and fetch X/Y Values for the touch point
		 ulTouchCount++;
		 STMPE811TSGetXY(&u16TouchPointX, &u16TouchPointY);
		 __NOP();		// Set dynamic breakpoint "X=%d  Y=%d\n", u16TouchPointX, u16TouchPointY
	 }
 }

 // End of touch.c source file
