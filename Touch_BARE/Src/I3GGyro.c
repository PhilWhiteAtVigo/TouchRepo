/************************************************************************
 * Project:		I3GGyro
 * Module:		I3GGyro.c
 * Synopsis:	This module provides functionality for the MEMS Gyroscope
 * 				device on the STM32F429 DISCOVERY-1 board.
 * 				This version uses bare metal programming without HAL support.
 * 				It meets the requirements of the training challenge for the
 * 				Gyroscope training video.
 * Author:		Phil White
 * Date:		06-Aug-2025
 *****************************************************************************/

/* Required header files */
#include "stm32f429xx.h"
#include <stdint.h>
#include <stddef.h>
#include <unistd.h>
#include "main.h"			// for pin configuration
#include "SysTick.h"
#include "I3GGyro.h"
#include "GlobalDefs.h"


#define GYRO_CMD_READ_or	0x80				// MSB to indicate 'read' command
#define GYRO_CMD_WRITE_and	0x7F	//~GYRO_CMD_READ_or	// MSB cleared to indicate 'write' command

// Simplify clearing and setting of CS pin, PC1
#define GYRO_CS_DISABLE		GPIOC->ODR |=  GPIO_ODR_OD1;		// Set PC1 (nCS) high; active low
#define GYRO_CS_ENABLE		GPIOC->ODR &= ~GPIO_ODR_OD1;		// Set PC1 (nCS) low; active low

// Values to configure into control registers
//  See documentation for bit relevance
#define GYRO_REG_CTRL1_SETTINGS	(CTRL1_DRBW_ODR800_BW110 |				\
								 CTRL1_PDSleepNormal     |				\
								 CTRL1_ZenEnable		 |  			\
								 CTRL1_YenEnable		 |				\
								 CTRL1_XenEnable)							// 0xFF
#define GYRO_REG_CTRL2_SETTINGS	(CTRL2_HPFilterMode1_0_Normal0		|	\
								 CTRL2_HPCutoffFreqODR800_56d00)			 // No filters
#define GYRO_REG_CTRL3_SETTINGS	 0x00								 // No interrupts enabled
#define GYRO_REG_CTRL4_SETTINGS	 (CTRL4_BLE_LSB 	|		\
								  CTRL4_FS1_0_2000	|		\
								  CTRL4_ST1_0_Normal)						// Little endian, 2000dps full-scale, 4-wire interface.	// 0x20
#define GYRO_REG_CTRL5_SETTINGS	 (CTRL5_BOOT_NormalBoot										|		\
								  CTRL5_FIFO_EN_Disable										|		\
								  CTRL5_HPen_Enable											|		\
								  CTRL5_INT1_Sel1_0_HPFilterDisabled_LPFilterDisabled		|		\
								  CTRL5_OUT_Sel1_0_HPFilterDisabled_LPFilterDisabled				\
								 )											// Normal boot, HP disabled,
																			//    no filters enabled	0x10
// WHOAMI command response
#define WHOAMI_RESPONSE			0xD3

// Two further GYRO constants
#define GYRO_SENSITIVITY	((float) 0.070)	// raw counts to degrees
#define GYRO_NOISE			((float) 1.0)		// ignore signals < or > than this level
//#define GYRO_NOISE			((float) 0.7)		// ignore signals < or > than this level [degrees/sec]
#define alpha				((float) 0.1)		// the exponential smoothing factor
// Define a macro to 'wrap signal outside 0-360 to 0-360
#if 0		// change to #if 0 to suppress wrapping
#define WRAP_ANGLE_AT_360(a) {				\
	while(a > 360.0) a -= 360.0;			\
	while(a < 0.0)   a += 360.0;			\
	}
#else
#define WRAP_ANGLE_AT_360(a)
#endif


// Enumerations

// Structures
SPI_HandleTypeDef * gphSPI;		// Static pointer to handle structure for SPI functionality

// Global references
// Module-wide variable declarations (static)
// Transmit and Receive buffers,
//		declared here as each 5 bytes long but only first bytes used
uint8_t u8TxBuff[5], u8RxBuff[5];
uint16_t u16TxBuffSize, u16RxBuffSize;
uint32_t u32Timeout = 50000;		// 50mSecs
bool_t bTimeoutErr = FALSE;		// Flag for timeout error

	// Angular Momentum raw data (signed 16-bit, twos complement)
int16_t s16RawAngMomX = 0;
int16_t s16RawAngMomY = 0;
int16_t s16RawAngMomZ = 0;
// Difference in time between changes in angular momentum data.
float fDiffTime;
// for testing
int16_t s16MaxMomX;
int16_t s16MaxMomY;
int16_t s16MaxMomZ;
int16_t s16MinMomX;
int16_t s16MinMomY;
int16_t s16MinMomZ;

// smoothed raw values
float fAvgAngMomX;
float fAvgAngMomY;
float fAvgAngMomZ;
float fPrevAvgAngMomX;
float fPrevAvgAngMomY;
float fPrevAvgAngMomZ;

// Actual angles
float fAngleX;
float fAngleY;
float fAngleZ;


// static inline (macro) declaration
/*************************************************************************************
 * Function:	GyroRead()
 * Synopsis:	A function to simplify reading register data from the Gyro chip.
 * 				The read command requires that bit 8 (of the 6-bit) address) be set.
 * 				The 'read' command must be transmitted to the device and the response
 * 				received back.
 * 				It invokes functions SPITransmit and SPIReceive to send/receive raw
 * 				bytes between the SPI Master (SPI5) and the SPI Slave (I3G4250D).
 * Args:		pointer to SPI handle (forSPI5)
 * 				uint8_t: register address to read from, with bit 8 set,
 * retval:		uint8_t: value read from register
 * *********************************************************************************/
static inline uint8_t GyroRead(SPI_HandleTypeDef *phSPI, uint8_t u8RegisterAddress)
{
	 bTimeoutErr = FALSE;

	 // Transmit the 'read' request and receive the response
	 GYRO_CS_ENABLE;

	 // Transmit one-byte message to the Gyro chip
	 u8TxBuff[0] = u8RegisterAddress | GYRO_CMD_READ_or;		// Set MSB
	 u16TxBuffSize = 1;
	 bTimeoutErr = SPITransmit(phSPI, &u8TxBuff[0], u16TxBuffSize, u32Timeout);

	 // Receive a one-byte response from the Gyro chip and return it
	 u16RxBuffSize = 1;
	 u16TxBuffSize = 1;
	 bTimeoutErr = SPIReceive(phSPI, u8RxBuff, u16RxBuffSize,  u32Timeout);

	GYRO_CS_DISABLE;

	// Trap timeout error from SPITransmit/SPIReceive.
	if (bTimeoutErr)
	{
		while(TRUE);
	}


	return u8RxBuff[0];			// Received response in u8RxBuff
}
/*************************************************************************************
 * Function:	GyroWrite()
 * Synopsis:	An inline function to simplify reading register data from the Gyro chip.
 * 				A two-byte message is transmitted to the device; no response is expected
 * 				but the data byte is stored in the addressed register and will affect
 * 				subsequent chip actions.
 * 				It invokes function SPITransmit to send raw bytes
 * 				between the SPI Master (SPI5) and rthe SPI Slave (I3G4250D).
 * 					The MSB of the register address must be clear.
 * Args:		pointer to SPI handle (SPI5)
 * 				uint8_t: register address to write to.
 * 				uint8_t: data to write into addressed register
 * retval:		none.
 * *********************************************************************************/
static inline void GyroWrite(SPI_HandleTypeDef *phSPI, uint8_t u8RegisterAddress, uint8_t u8DataToWrite)
{
	 bool_t bTimeoutErr = 0;
	// Enable CS, write data and disable CS
	GYRO_CS_ENABLE;

	// Create the array to send
	u8TxBuff[0] = u8RegisterAddress & GYRO_CMD_WRITE_and;		// Clear MSB
	u8TxBuff[1] = u8DataToWrite;
	uint16_t u16TxCount   = 2;

	// Transmit the 2-byte message to the Gyro chip
	bTimeoutErr = SPITransmit(phSPI, u8TxBuff, u16TxCount, u32Timeout);

	GYRO_CS_DISABLE;

	// Trap timeout error from SPITransmit.
	if (bTimeoutErr)
	{
		while(TRUE);
	}

	return;
}


/****************************************************************************
 * Function:	GyroInit()
 * Synopsis:	Set up and initialise the MEMS Gyroscope chip I3G4250D.
 * 				It sets all of the GPIO pins required by the SPI peripheral
 * 					as a Master.
 * 				It then configures the Gyro chip as an SPI Slave device.
 * 				It then tests the communication by reading the Gyro chip's
 * 				identifier: this is expected to be '0xD3'.
 * 				It finally sets up the Gyro chip for use by setting configuration
 * 				data in five Control registers.
 * 				The GPIO port/pins required are also initialised here rather
 * 				than in 'main.c'.
 * 				This function is called just once in main() via the
 * 				MicroInitialise function.
 * Arguments:	spiBase, address of base of SPI peripheral
 * RetVal:		None
 *****************************************************************************/

void GyroInit(SPI_HandleTypeDef * phSPI)
{
	// Test which SPI peripheral is bing initialised
	switch ((uint32_t) phSPI->Instance)
	{
	case SPI1_BASE:
		// ***** Place code to set up and initialise SPI1 here *****
		// Pins are: PA5  - SPI1:SCK
		//			 PA7  - SPI1:MOSI
		//			 PB4  - SPI1:MISO
		//			 PA15 - NSS
		break;
	case SPI2_BASE:
		// **** SPI2 is noat available on the DISCO1 bard ****
		break;
	case SPI3_BASE:
		// Place code here to set up and initialise SPI3
		// Pins are: PB3  - SCK
		//			 PC12 - MOSI
		//			 PC11 - MISO
		//			 PA15 - NSS
		break;
	case SPI4_BASE:
		// Place code here to set up and initialise SPI4
		// Pins are:  PE2  - SCK
		//            PE6  - MOSI
		//			  PE5  - MISO
		//			  PE4  - NSS
	case SPI5_BASE:
		// Set up SPI5 for MEMS Gyro and initialise
		// Initiate an Instance for the specified SPI peripheral
		// phSPI->Instance now points at the peripheral hardware
		phSPI->Instance = (SPI_TypeDef *) SPI5;		// 0x40015000;
		//

		//************************************************************************
		// ***** First, Set up GPIO port/pins required for the SPI5 peripheral ***
		//************************************************************************
		// Port/pins for SPI5 are allocated (on the STM32F429-DISCO-1 board):
		//		SPI SCK    clock						PF7		AF5
		//		SPI MISO   Master In Slave Out			PF8		AF5
		//		SPI MOSI   Master Out Slave In			PF9		AF5
		//		SPI /CS	   Chip Select (active low)		PC1

		// ****** Set up the GPIOF pins for SPI5  ******
		// Set up the SPI5 clock line SCK; this is PF7 in AF5, mode = '10' (AF)
		// Set mode (AF) = '10'
		GPIOF->MODER |=  GPIO_MODER_MODER7_1;
		GPIOF->MODER &= ~GPIO_MODER_MODER7_0;
		// Set AF5, '0101'; pin 7 is L, [0].7
		GPIOF->AFR[0] &= ~(GPIO_AFRL_AFRL7_3 | GPIO_AFRL_AFRL7_1);
		GPIOF->AFR[0] |=  (GPIO_AFRL_AFRL7_2 | GPIO_AFRL_AFRL7_0);
		// Set No Pullup/Down in this pin   '00'
		GPIOF->PUPDR &= ~(GPIO_PUPDR_PUPDR7_1 | GPIO_PUPDR_PUPDR7_0);
		// OTYPE defaults to P/P
		// Set speed to 'v.high '11'
		GPIOF->OSPEEDR |= (GPIO_OSPEEDER_OSPEEDR7_1 | GPIO_OSPEEDER_OSPEEDR7_0);

		// Set up the SPI5 MISO line; this is PF8 in AF5
		// Set mode, AF = '10'
		GPIOF->MODER |=  GPIO_MODER_MODER8_1;
		GPIOF->MODER &= ~GPIO_MODER_MODER8_0;
		// Set AF5, '0101'; pin 8 is H, [1].0
		GPIOF->AFR[1] &= ~(GPIO_AFRH_AFRH0_3 | GPIO_AFRH_AFRH0_1);
		GPIOF->AFR[1] |=  (GPIO_AFRH_AFRH0_2 | GPIO_AFRH_AFRH0_0);
		// Pull-up/down defaults to 'none'
		// Set speed to 'v.high' '11'
		GPIOF->OSPEEDR |= (GPIO_OSPEEDER_OSPEEDR8_1 | GPIO_OSPEEDER_OSPEEDR8_0);

		// Set up the SPI5 MOSI line; this is PF9 in AF5, mode = '10'
		GPIOF->MODER |=  GPIO_MODER_MODER9_1;
		GPIOF->MODER &= ~GPIO_MODER_MODER9_0;
		// Set AF5, '0101', pin 9 = H, [1].1
		GPIOF->AFR[1] &= ~(GPIO_AFRH_AFRH1_3 | GPIO_AFRH_AFRH1_1);
		GPIOF->AFR[1] |=  (GPIO_AFRH_AFRH1_2 | GPIO_AFRH_AFRH1_0);
		// Pull-up/down defaults to 'none'
		// Set speed to 'v.high' '11'
		GPIOF->OSPEEDR |= (GPIO_OSPEEDER_OSPEEDR9_1 | GPIO_OSPEEDER_OSPEEDR9_0);

		// Set up the CS (Chip Select) line on PC1, gen I/O, mode = '01',
		GPIOC->MODER &= ~GPIO_MODER_MODER1_1;
		GPIOC->MODER |=  GPIO_MODER_MODER1_0;
		// type = P/P '0'
		GPIOC->OTYPER &= ~GPIO_OTYPER_OT1;
		// speed v.high '11'
		GPIOC->OSPEEDR |= (GPIO_OSPEEDER_OSPEEDR1_1 | GPIO_OSPEEDER_OSPEEDR1_0);
		// Set PullUp/Down to NoPullUp '00'
		GPIOC->PUPDR &= ~(GPIO_PUPDR_PUPDR1_1  | GPIO_PUPDR_PUPDR1_0);
		// Set pin PC1 high, disable nCS
		GPIOC->ODR |= GPIO_ODR_OD1;

		//********************************************************
		// ********  Now, set up the SPI5 peripheral  ********
		//********************************************************
		// Enable clock for SPI5 peripheral
		RCC->APB2ENR |= RCC_APB2ENR_SPI5EN;

		// Disable SPI5
		phSPI->Instance->CR1 &= ~SPI_CR1_SPE;		// Reset SPI_CR1:SPE

		// Configure SPI as Master, the Gyro chip is Slave) '1'
		phSPI->Instance->CR1 |= SPI_CR1_MSTR;

		// Configure the SPI clock: SysFreq=72MHz, PCLK=72MHZ
		uint32_t ulSysClock = mainFetchSysClock();
		if(ulSysClock == 72000000)
		{
			//  max I3G4250D freq is 10MHz: PCLK=72MHz, require PCLK/8 = 9MHz; BR is '010'
			//		phSPI->Instance->CR1 &= ~(SPI_CR1_BR_2 | SPI_CR1_BR_0);
			//		phSPI->Instance->CR1 |=   SPI_CR1_BR_1;
			// for testing, PCLK = 72000000, PCLK/32 = 2.25MHz, BR is '100'
			phSPI->Instance->CR1 |=  SPI_CR1_BR_2;
			phSPI->Instance->CR1 &= ~(SPI_CR1_BR_1 | SPI_CR1_BR_0);
		}
		else	// SysClock = 180MHZ, PCLK=90MHz; require PCLK/16=5.625Mhz, BR is '011'
		{
			phSPI->Instance->CR1 &= ~SPI_CR1_BR_2;
			phSPI->Instance->CR1 |= (SPI_CR1_BR_1 | SPI_CR1_BR_0);
		}

		// Set the clock polarity and phase:
		//    I3G4250D Ref.Man. shows: clock normally high on idle, CPOL=1
		//					           data sampled on rising (2nd) edge, CPHA=1
		//    HAL example shows CPOL=0 (clock low on idle), CPHA=0 (capture on 1st transition)
		phSPI->Instance->CR1 &= ~(SPI_CR1_CPOL | SPI_CR1_CPHA);	// As HAL example

		// Set Frame format, MSB first '0'
		phSPI->Instance->CR1 &= ~SPI_CR1_LSBFIRST;

		// Configure full duplex mode '0'
		phSPI->Instance->CR1 &= ~SPI_CR1_RXONLY;

		// Configure slave management: software control, SSM '1', SSI='1'
		phSPI->Instance->CR1 |=  (SPI_CR1_SSM | SPI_CR1_SSI);

		// Configure the 2-line uini-directional mode '0'
		phSPI->Instance->CR1 &= ~SPI_CR1_BIDIMODE;
		// BIDIOE is zero by default

		// Disable the Cyclic Redundancy Check (CRC) '0'
		phSPI->Instance->CR1 &= ~SPI_CR1_CRCEN;

		// Define an 8-bit data frame format '0'
		phSPI->Instance->CR1 &= ~SPI_CR1_DFF;

		// SPI5->CR2 is left at default: no interrupts no DMA --- might change later

		// Clear the SR register
		phSPI->Instance->SR = 0;


		// Enable the SPI5 peripheral
		phSPI->Instance->CR1 |= SPI_CR1_SPE;

		// The Gyro chip is now ready for use
		break;
	default:
		while(TRUE);			// error trap - SPI_BASE invalid
	}




	//***********************************************************
	// Check the chip identity
	//**************************************************************
	// Cycle the Gyro CS to indicate start of transmission
	GYRO_CS_DISABLE;
	GYRO_CS_ENABLE;

	// ***** Test the I3G4250D Gyroscope chip's verification (WHOAMI) *****
	// Create the required message and send it to the Gyro chip
	uint8_t u8TxBuff[2], u8RxBuff[21];

	u8TxBuff[0] = GYRO_REG_WHOAMI | GYRO_CMD_READ_or;
	u16TxBuffSize = 1;
	bTimeoutErr = SPITransmit(phSPI, u8TxBuff, u16TxBuffSize, u32Timeout);

	// Receive back the response
	u8RxBuff[0] = '\0';			// space to receive response
	u16RxBuffSize = 1;
	bTimeoutErr = bTimeoutErr || SPIReceive(phSPI, u8RxBuff, u16RxBuffSize, u32Timeout);

	// Disable the CS line as comms are now finished.
	GYRO_CS_DISABLE;

	//  Check for timeout error
	if (bTimeoutErr)
	{
			// Error trap
		while(1);
	}

	// Is the WHOAMI response correct?
	if  (u8RxBuff[0] != WHOAMI_RESPONSE)
	{		// Error trap
		while(1);
	}
	// WHOAMI test successful, continue

	// Write required configuration data to the I3G chip via CTRLn registers
	//   to set up Angular Momentum measurements
	GyroWrite(phSPI, GYRO_REG_CTRL1, GYRO_REG_CTRL1_SETTINGS);
	GyroWrite(phSPI, GYRO_REG_CTRL2, GYRO_REG_CTRL2_SETTINGS);
	GyroWrite(phSPI, GYRO_REG_CTRL3, GYRO_REG_CTRL3_SETTINGS);
	GyroWrite(phSPI, GYRO_REG_CTRL4, GYRO_REG_CTRL4_SETTINGS);
	GyroWrite(phSPI, GYRO_REG_CTRL5, GYRO_REG_CTRL5_SETTINGS);

// The I3G4250D gyroscope chip is now ready to process Angular Momenta

}

/****************************************************************************
 * Function:	GyroRun()
 * Synopsis:	Uses SPI to read the MEM I3G4250D Gyroscope chip.
 * 				It reads angular momentum on three axes and then numerically
 * 				integrates the respective momenta to yield angles of rotation
 * 					for each axis.
 * 				This function is called repeatedly from within the main loop.
 * 				It also reads the MEMS chip temperature but the result is only
 * 					available by debugging.
 * Arguments:	SPI handle
 * Retval:	None
 *****************************************************************************/
void GyroRun(SPI_HandleTypeDef * phSPI)
{
	// Timestamps for when previous and new data arrive.
	uint64_t ullDataNowTimeStamp;
	static uint64_t ullDataPreviousTimeStamp;			// initially zero

	// Retained last-time momenta values.
	static float fLastAngleRateX = 0;
	static float fLastAngleRateY = 0;
	static float fLastAngleRateZ = 0;


	// Here, we are going to read the Status register and also read raw data when available
	// The I3GInt1EventFlag is set whenever the I3G chip raises an interrupt (Int1)
	//	to indicate that XYZ data is ready.
	if (GyroRead(phSPI, GYRO_REG_STATUS) & GYRO_STATUS_ZYX_DATA_AVAILABLE_BIT)
	{
		// Emit a short test pulse on pin PA8.
		GPIOA->ODR |= GPIO_ODR_OD8;			// set test pin PA8 high
		for (int x=0; x<5; x++) __NOP();	// widen pulse
		GPIOA->ODR &= ~GPIO_ODR_OD8;		// set test pin PA8 low

		// New ZYX data is available.
		// Fetch new XYZ data and note time (and difference since last change).
		ullDataNowTimeStamp = SysTickGetTimeStamp();
		// Fetch XYZ data; two SPI 8-bit accesses to yield a 16-bit result
		s16RawAngMomX = GyroRead(phSPI, GYRO_REG_OUT_X_L) | (GyroRead(phSPI, GYRO_REG_OUT_X_H) << 8);
		s16RawAngMomY = GyroRead(phSPI, GYRO_REG_OUT_Y_L) | (GyroRead(phSPI, GYRO_REG_OUT_Y_H) << 8);
		s16RawAngMomZ = GyroRead(phSPI, GYRO_REG_OUT_Z_L) | (GyroRead(phSPI, GYRO_REG_OUT_Z_H) << 8);
		// testing - Note Max and Min Momenta, X, Y, Z
		if (s16RawAngMomX > s16MaxMomX)
			s16MaxMomX = s16RawAngMomX;
		if (s16RawAngMomY > s16MaxMomY)
			s16MaxMomY = s16RawAngMomY;
		if (s16RawAngMomZ > s16MaxMomZ)
			s16MaxMomZ = s16RawAngMomZ;

		if (s16RawAngMomX < s16MinMomX)
			s16MinMomX = s16RawAngMomX;
		if (s16RawAngMomY < s16MinMomY)
			s16MinMomY = s16RawAngMomY;
		if (s16RawAngMomZ < s16MinMomZ)
			s16MinMomZ = s16RawAngMomZ;
		__NOP();

//		// exponentially smooth these Raw values to reduce noise - we use floating point, not int16_t
//		fAvgAngMomX =	(alpha * s16RawAngMomX) + ((1.0 - alpha) * fPrevAvgAngMomX);
//		fPrevAvgAngMomX = fAvgAngMomX;
//		fAvgAngMomY =	(alpha * s16RawAngMomY) + ((1.0 - alpha) * fPrevAvgAngMomY);
//		fPrevAvgAngMomY = fAvgAngMomY;
//		fAvgAngMomZ =	(alpha * s16RawAngMomZ) + ((1.0 - alpha) * fPrevAvgAngMomZ);
//		fPrevAvgAngMomZ = fAvgAngMomZ;
		// no smoothing
//		fAvgAngMomX = s16RawAngMomX;
//		fAvgAngMomY = s16RawAngMomY;
//		fAvgAngMomZ = s16RawAngMomZ;


		// Now calculate actual angles by integrating over time.  'fDiffTime' is in Secs
		fDiffTime = (float)SysTickPeriodMicroseconds(ullDataPreviousTimeStamp, ullDataNowTimeStamp) / ((float)ONE_MILLION);
		ullDataPreviousTimeStamp = ullDataNowTimeStamp;

			// Calculate calibrated angle rates (angular momenta)  [degrees/sec]
		float fAngleRateX = ((float)s16RawAngMomX * GYRO_SENSITIVITY);
		float fAngleRateY = ((float)s16RawAngMomY * GYRO_SENSITIVITY);
		float fAngleRateZ = ((float)s16RawAngMomZ * GYRO_SENSITIVITY);

		// If Angular Momentum is below GYRO_Noise level, ignore it,
		//	otherwise, integrate Angular Momemntum wrt time to calculate Absolute Angle.
		//	for X, Y and Z axes, respectively.
		if (fAngleRateX > GYRO_NOISE || (fAngleRateX < -GYRO_NOISE))
		{
			// Integrate with respect to time.
			fAngleX += ((fAngleRateX + fLastAngleRateX) * fDiffTime) / 2.0f;
			fLastAngleRateX = fAngleRateX;
		}
		if (fAngleRateY > GYRO_NOISE || (fAngleRateY < -GYRO_NOISE))
		{
			fAngleY += ((fAngleRateY + fLastAngleRateY) * fDiffTime) / 2.0f;
			fLastAngleRateY = fAngleRateY;
		}
		if (fAngleRateZ > GYRO_NOISE || (fAngleRateZ < -GYRO_NOISE))
		{
			fAngleZ += ((fAngleRateZ + fLastAngleRateZ) * fDiffTime) / 2.0f;
			fLastAngleRateZ = fAngleRateZ;
		}
		__NOP();
		// Lastly, check for a requirement o zero all angles if user button pressed.
		// Lazy implementation with no d-ebouncing.
		if (GPIOA->IDR & 0x01)
		{
			fAngleX = 0.0;
			fAngleY = 0.0;
			fAngleZ = 0.0;
		}

		// To finish, wrap all angles to 360 deg.
		WRAP_ANGLE_AT_360(fAngleX);
		WRAP_ANGLE_AT_360(fAngleY);
		WRAP_ANGLE_AT_360(fAngleZ);
		__NOP();

		// Emit a short test pulse on pin PA8.
		GPIOA->ODR |= GPIO_ODR_OD8;			// set test pin PA8 high
		for (int x=0; x<5; x++) __NOP();	// widen pulse
		GPIOA->ODR &= ~GPIO_ODR_OD8;		// set test pin PA8 low


	}
}
//*******************************************************************
// **********  SPI and  Gyro read/write functions  ****************
// ****************************************************************

