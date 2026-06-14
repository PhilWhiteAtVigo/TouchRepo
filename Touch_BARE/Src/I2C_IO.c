/******************************************************************************
 * Project:		Touch_BARE
 * File:		I2C_IO.c
 * Synopsis:	This file contains the functionality to read and write to the
 * 				   I2C peripheral directly via Bare Metal registers.
 * 				   It contains the following procedures:
 * 				   		I2CMemWrite()
 * 				   		I2CMemRead ()
 * 				   		I2CInit()
 * Author:		Phil White
 * Date:		17Mar2026
 *****************************************************************************/

// local includes
#include "I2C_IO.h"
#include<stdint.h>
#include <unistd.h>
#include "stm32f429xx.h"
#include "stm32f4xx.h"   // CMSIS device header for STM32F429
#include "SysTick.h"
#include "main.h"
#include "Touch.h"
#include "GlobalDefs.h"

// local defines
#define I2C_READ_BIT		0x1
#define I2C_WRITE_BIT		0x0
#define FLAG_SET			TRUE
#define FLAG_NOT_SET		FALSE
#define	I2C_TIMEOUT_uSec	50000		// 50mSec

// Local function declarations
void I2C3ClockRecover(void);

/*****************************************************************************
 * Function:		I2CMasterMemWrite()
 * Synopsis:		A bare metal procedure to write data from the Peripheral
 * 					  Master into the Slave's internal registers.
 * 					The transfer is made in three steps:
 * 					    . Set START condition, send Device slave address
 * 					    . Send Command byte to I2C slave
 * Arguments:	. Pointer to phI2C (the I2C Handle); this handle contains all
 * 				    of the data required for the write operation.
 * RetVal:			Error number (negative), zero if OK.
 *****************************************************************************/

int I2CMasterMemWrite(I2C_HandleTypeDef *phI2C)
{
	uint64_t ullI2CTimeStamp = SysTickGetTimeStamp();

	 // START
	 phI2C->Instance->CR1 |= I2C_CR1_START;
	 while (!(phI2C->Instance->SR1 & I2C_SR1_SB))
	 {
		 // check for timeout
		if (SysTickElapsedMicroseconds(ullI2CTimeStamp) > I2C_TIMEOUT_uSec)
		{
			// timed out

		}
	 }

	 // Send Slave Address
	 I2C3->DR = (phI2C->u8DevAddr << 1) | I2C_WRITE_BIT;
	 while (!(phI2C->Instance->SR1 & I2C_SR1_ADDR))
	 {
		 // Check for timeout
		if (SysTickElapsedMicroseconds(ullI2CTimeStamp) > I2C_TIMEOUT_uSec)
		{
			// timed out
			return -2;
		}
	 }
	 (void) phI2C->Instance->SR2;		// Clear ADDR

	 // Send Command Byte
	 while(!(phI2C->Instance->SR1 & I2C_SR1_TXE))
	 {
		 // Check for timeout
		if (SysTickElapsedMicroseconds(ullI2CTimeStamp) > I2C_TIMEOUT_uSec)
		{
			// timed out
			return -3;
		}
	 }

	 // Send the command byte
	 I2C3->DR = phI2C->u8CmdReg;


	 // Send data bytes, if any
	 for (int i=0; i<phI2C->u16TxCount; i++)
	 {
		 while(!(phI2C->Instance->SR1 & I2C_SR1_TXE))
		 {
			 // Check for timeout
			if (SysTickElapsedMicroseconds(ullI2CTimeStamp) > I2C_TIMEOUT_uSec)
			{
				// timed out
				return -4;
			}
		 }

		 // Send the next byte
		 I2C3->DR = phI2C->u8TxBuff[i];
	 }

	 // Wait until transfer finished
	 while(!(phI2C->Instance->SR1 & I2C_SR1_BTF))
	 {
		 // Check for timeout
		if (SysTickElapsedMicroseconds(ullI2CTimeStamp) > I2C_TIMEOUT_uSec)
		{
			// timed out
			return -5;
		}
	 }
	 // STOP
	 phI2C->Instance->CR1 |= I2C_CR1_STOP;

	 return 0;
}


/*****************************************************************************
 * Function:		I2CMasterMemRead()
 * Synopsis:		A bare metal procedure to read data from the I2C peripheral,
 *					   as Master, from the addressed slave.
 * 					The function action is in three steps:
 * 						. Send a START condition, send the Slave Address, send a
 * 						       command byte to the I2C slave, which
 * 						       indicates the type of data to be read back.
 * 						. perform a restart
 * 						. reads the requested data from the peripheral.
 * 					Data is passed in and out via a buffer array, pointed to by pRxBuffPtr.
 * 					The number of bytes to transfer is u16RxCount.
 * 					The slave device is given by 'u8DevAddr'; this is 7 bits..
* Arguments:	. Pointer to the I2C Handle (phI2C); this handle contains all
 * 					of the data required for the read operation:]
 * 						. I2C device slave address
 * 						. I2C Command register value
 * 						. a pointer to the array to hold the value(s) read
 * 						. the number of bytes (in the array), the read procedure
 * 				    		differentiates between reading a single byte and more
 * 				    		than one byte,
 * 				    	. the Device register
  * RetVal:			Error number (negative), zero if OK.
 *****************************************************************************/

int I2CMasterMemRead (I2C_HandleTypeDef *phI2C)
{
	int i;
	uint16_t u16RxCount = 0;

	// Fetch a current TimeStamp; this value is used for all timeouts.
	uint64_t u64I2CTimeStamp = SysTickGetTimeStamp();

	// Check for zero count
	if (phI2C->u16RxCount == 0)
		return 0;

	// Set START condition
	I2C3->CR1 |= I2C_CR1_START;

	// Event EV5
	//wait until SR1:SB flag is set (or timeout)
	while (!(phI2C->Instance->SR1 & I2C_SR1_SB))
	{
		// Not yet set, check for timeout
		if (SysTickElapsedMicroseconds(u64I2CTimeStamp) > I2C_TIMEOUT_uSec)
		{
			// timeout
			phI2C->Instance->CR1 |= I2C_CR1_STOP;
			return -51;
		}
	}

	// Clear the SR1:SB flag
	(void)phI2C->Instance->SR1;
	(void)phI2C->Instance->SR2;

	// Send slave address (write mode)
	phI2C->Instance->DR = (phI2C->u8DevAddr << 1) | I2C_WRITE_BIT;

	 // Wait until SR1:ADDR flag is set
	while (!(phI2C->Instance->SR1 & I2C_SR1_ADDR))
	{
		// Flag not set yet, check for imeout
		if (SysTickElapsedMicroseconds(u64I2CTimeStamp) > I2C_TIMEOUT_uSec)
		{
			// timeout
			phI2C->Instance->CR1 |= I2C_CR1_STOP;
			return -52;
		}
	}

	// Clear the ADDR flag
	(void)phI2C->Instance->SR1;
	(void)phI2C->Instance->SR2;

	// wait on TXE flag to set
	while (!(phI2C->Instance->SR1 & I2C_SR1_TXE))		// wait on TXE flag
	{
		// TXE flag not set yet, check for timeout
		if (SysTickElapsedMicroseconds(u64I2CTimeStamp) > I2C_TIMEOUT_uSec)
		{
			// timeout
			phI2C->Instance->CR1 |= I2C_CR1_STOP;
			return -53;
		}
	}

	// Send the Command Register Address
	phI2C->Instance->DR = phI2C->u8CmdReg;

	// Wait on BTF flag
	while (!(phI2C->Instance->SR1 & I2C_SR1_BTF))		// wait on txe flag
	{
		// TXE flag not set yet, check for timeout
		if (SysTickElapsedMicroseconds(u64I2CTimeStamp) > I2C_TIMEOUT_uSec)
		{
			// timeout
			phI2C->Instance->CR1 |= I2C_CR1_STOP;
			return -54;
		}
	}

	// RESTART
	phI2C->Instance->CR1 |= I2C_CR1_START;
	// Event EV5
	//wait until SR1:SB flag is set (or timeout)
	while (!(phI2C->Instance->SR1 & I2C_SR1_SB))
	{
		// Not yet set, check for timeout
		if (SysTickElapsedMicroseconds(u64I2CTimeStamp) > I2C_TIMEOUT_uSec)
		{
			// timeout
			phI2C->Instance->CR1 |= I2C_CR1_STOP;
			return -55;
		}
	}

	// Clear the SR1:SB flag
	(void)phI2C->Instance->SR1;
	(void)phI2C->Instance->SR2;

	// Send slave address (read mode)
	phI2C->Instance->DR = (phI2C->u8DevAddr << 1) | I2C_READ_BIT;   // Read or Write??

	 // Wait until SR1:ADDR flag is set
	while (!(phI2C->Instance->SR1 & I2C_SR1_ADDR))
	{
		// Flag not set yet, check for timeout
		if (SysTickElapsedMicroseconds(u64I2CTimeStamp) > I2C_TIMEOUT_uSec)
		{
			// timeout
			phI2C->Instance->CR1 |= I2C_CR1_STOP;
			return -56;
		}
	}

	// Clear the ADDR flag
	(void)phI2C->Instance->SR1;
	(void)phI2C->Instance->SR2;

	// ****  Read data from device  ****
	// If only one byte expected, prepare ACK immediately
//	if (phI2C->u16RxCount == 1)
//	{
//		phI2C->Instance->CR1 &= ~I2C_CR1_ACK;		// NACK
//		// Clear
//		(void)phI2C->Instance->SR2;
//		phI2C->Instance->CR1 |= I2C_CR1_STOP;
//		// wait on RXNE flag
//		while (!(phI2C->Instance->SR1 & I2C_SR1_RXNE))
//		{
//			// check for timeout
//			if (SysTickElapsedMicroseconds(u64I2CTimeStamp) > I2C_TIMEOUT_uSec)
//			{
//				// timeout
//				phI2C->Instance->CR1 |= I2C_CR1_STOP;
//				return -57;
//			}
//		}
//
//		// Save the byte just read, end transmit session
//		*phI2C->pRxBuffPtr = phI2C->Instance->DR;
//		phI2C->u16RxCount = 1;
//		return 0;
//	}
//
//	// More than one byte

	// Send remaining bytes, setting NACK/STOP on the penultimate byte
	for(i=0; i<phI2C->u16RxCount; i++)
	{
		phI2C->Instance->CR1 |= I2C_CR1_ACK;		// ACK all but next to last
		(void)phI2C->Instance->SR2;

		if (i == (phI2C->u16RxCount - 1))		//  last byte
		{
			// Prepare NACK/STOP
			phI2C->Instance->CR1 &= ~I2C_CR1_ACK;
//			phI2C->Instance->CR1 |= I2C_CR1_STOP;
		}
		// Wait on RXNE flag
		while (!(phI2C->Instance->SR1 & I2C_SR1_RXNE))
			// Check for timeout
			if (SysTickElapsedMicroseconds(u64I2CTimeStamp) > I2C_TIMEOUT_uSec)
			{
				// timeout
				phI2C->Instance->CR1 |= I2C_CR1_STOP;
				return -58;
			}
		// Record value and actual count; this clears RXNE flag
		phI2C->u8RxBuff[i] = phI2C->Instance->DR;
		u16RxCount++;
	}

	// All data read. Note actual number of bytes received
	phI2C->u16RxCount = u16RxCount;
	return 0;
}
//
//

/*****************************************************************************
 * Function:	I2CInit()
 * Synopsis:	Initialise the I2C peripheral passed in
 * 					Initialise clock for GPIOs A and C
 * 					Initialise GPIO PA8 (I2C3_SCL) and PC9 (I2C3_SDA)
 * 					Set up I2C timing (from Init structure)
 * Arguments:		Handle to I2C3 peripheral (contains Init data)
 * RertVal:			none
 ******************************************************************************/
void I2CInit(I2C_HandleTypeDef *phI2C)
{
#define MAX_SCL_RISE_TIME		1000		// nsecs

	// Enable GPIO and I2C clocks
	if (phI2C->Instance == I2C1)
	{
		// the I2C1 peripheral is not accessible on the STM321F429-DISC1 board
	}
	else
	if (phI2C->Instance == I2C2)
	{
		// the I2C2 peripheral is not accessible on the STM321F429-DISC1 board
	}
	else
	if (phI2C->Instance == I2C3)
	{

		//	 I2C3
		// Since pin PC9 has been previously configured as Clock Out (MCO2),
		//   we must reset it before we reconfigure it as I2C3:SDA.
		// PC9 is the only pin used on Port C so no further configuration is necessary.

		// Enable I2C3 clock but disable the peripheral
		RCC->APB1ENR |= RCC_APB1ENR_I2C3EN;
		phI2C->Instance->CR1 &= ~ I2C_CR1_PE;

		// Configure the GPIOs PA8 (=SCL) and PC9 (=SDA)
		GPIOA->MODER &= ~GPIO_MODER_MODE8;		// Reset
		GPIOC->MODER &= ~GPIO_MODER_MODE9;

		GPIOA->OTYPER |= GPIO_OTYPER_OT8;		// open drain
		GPIOC->OTYPER |= GPIO_OTYPER_OT9;

		GPIOA->PUPDR &= ~GPIO_PUPDR_PUPD8;		// no pulll-up/down
		GPIOC->PUPDR &= ~GPIO_PUPDR_PUPD9;

		GPIOA->OSPEEDR |= (GPIO_OSPEEDR_OSPEED8_0 |		// v. high
						   GPIO_OSPEEDR_OSPEED8_1);
		GPIOC->OSPEEDR |= (GPIO_OSPEEDR_OSPEED9_0 |
						   GPIO_OSPEEDR_OSPEED9_1);

		GPIOA->AFR[1] &= ~(GPIO_AFRH_AFRH0_3 | 	// Set AF yo 4 (I2C3)
				           GPIO_AFRH_AFRH0_1 |
						   GPIO_AFRH_AFRH0_0);
		GPIOA->AFR[1] |=  GPIO_AFRH_AFRH0_2;
		GPIOC->AFR[1] &= ~(GPIO_AFRH_AFRH1_3 | 	// Set AF yo 4 (I2C3)
				           GPIO_AFRH_AFRH1_1 |
						   GPIO_AFRH_AFRH1_0);
		GPIOC->AFR[1] |=  GPIO_AFRH_AFRH1_2;

		GPIOA->MODER |= GPIO_MODER_MODE8_1;		// Set to AF mode
		GPIOC->MODER |= GPIO_MODER_MODE9_1;

		// Check if SDA is stuck low
		if ((GPIOC->IDR & GPIO_IDR_ID9) == 0)
		{
			I2C3ClockRecover();
		}


		// Configure I2C timing (standard mode)
		uint32_t u32CCR;
		uint32_t u32Pclk1 = mainFetchAPB1Clock();		// 36MHz
		phI2C->Instance->CR1 |=  I2C_CR1_SWRST;			// Reset device
		phI2C->Instance->CR1 &= ~I2C_CR1_SWRST;
		phI2C->Instance->CR1 |= I2C_CR1_ACK;

		// Configure peripheral input clock frequency (CR2 FREQ)
		phI2C->Instance->CR2 |= (u32Pclk1/ONE_MILLION) & I2C_CR2_FREQ;

		// Configure the  CCR register
		if ( phI2C->Init.BusMode == I2C_CCR_MODE_Sm )
		{		// I2C bus
			if (phI2C->Init.ClockSpeed <= ONE_HUNDRED_THOUSAND)
			{		// Standard mode I2C, <=100kHz; CCR = PCLK1/(2*I2C_SPEED)
				phI2C->Instance->CCR &= ~I2C_CCR_FS;				// Set F/S to standard mode
				phI2C->Instance->CCR &= ~I2C_CCR_DUTY;				// zero, ignored in standard mode
				u32CCR = (u32Pclk1 / (phI2C->Init.ClockSpeed * 2U));
				if(u32CCR < 4) u32CCR = 4;
				phI2C->Instance->CCR = u32CCR & I2C_CCR_CCR;
				// Set maximum clock rise time in I2C3:TRISE
				float fPclkPeriod = 1e9f / u32Pclk1;					// 27.7, in nsec
				phI2C->Instance->TRISE = (MAX_SCL_RISE_TIME / fPclkPeriod) + 1;

				// Set CCR:FLTR to Analog only, no digital
				phI2C->Instance->FLTR &= ~I2C_FLTR_ANOFF;	// analogue filter ON
				phI2C->Instance->FLTR &= ~I2C_FLTR_DNF;		// Digital filter OFF
			}
			else
			{		// I2C, Fast mode, Fm
				phI2C->Instance->CCR |= I2C_CCR_FS;					// Set F/S to fast mode
				phI2C->Instance->CCR |= phI2C->Init.DutyCycle;		// Set to '2' or '16/9'
				phI2C->Instance->CCR &= ~I2C_CCR_FS;				// Set F/S zero
				phI2C->Instance->CCR &= ~I2C_CCR_DUTY;				// Set Duty Cycle to zero
				// more code needed
			}
		}
		else
		{
			// SMB bus
			phI2C->Instance->CCR |= I2C_CCR_FS;					// Set F/S to fast mode
			phI2C->Instance->CCR |= phI2C->Init.DutyCycle;		// Set Duty Cycle to '2' or '16/9'
			// more code needed
		}

		// Enable peripheral
		phI2C->Instance->CR1 = I2C_CR1_PE;
	}
	else
	{
		// Error: wrong I2Cx value.
		while(1);		// trap
	}
	// THe I2C3 peripheral is now ready to use.

}

/*****************************************************************************
 * Function:		I2C3ClockRecove()
 * Synopsis:		This procedure toggles the  I2C3 SCL line 9 times to free
 * 					  it if it becomes stuck.
 * Arguments:		None.
 * etVal:			None
 ***************************************************************************/
void I2C3ClockRecover(void)
{
	// Put SCL (PA8) in output, open-drain mode
	GPIOA->MODER &= ~(3U << (8*2));		// Clear mode
	GPIOA->MODER |=  (1U << (8*2));		// mode: output

	GPIOA->OTYPER|= GPIO_OTYPER_OT8;	// open drain
	GPIOA->OSPEEDR |= (3U << (8*2));	// v. high

	// Make sure SDA is still low, otherwise no need to recover
	if (GPIOC->IDR & GPIO_IDR_ID9)
	{
		// SDA is high, bus is free
		goto lRestoreAF;
	}

	// Pulse SCL 9 times
	for (int i=0; i<9; i++)
	{
		// Drive SCL low
		GPIOA->BSRR = GPIO_BSRR_BR8;		// Set low
		for (volatile int i=0; i<30; i++);	// short delay
		GPIOA->BSRR = GPIO_BSRR_BS8;		// release high
		for (volatile int i=0; i<30; i++);	// short delay
		// Test SDA again
		if (GPIOC->IDR & GPIO_IDR_ID9)
		{
			goto lRestoreAF;
		}
	}
lRestoreAF:
	// Restore PA8 to AF4
	GPIOA->MODER &= ~(3U << (8*2));			// Clear mode
	GPIOA->MODER |= (3U << (8*2));			// Restore mode to AF4
	GPIOA->AFR[1] &= ~(0xF << 0);
	GPIOA->AFR[1] |=  (4U << 0);
}

/**************************************************************************
 * Function:	I2CError()
 * Synopsis:	Calle if ever there's an I2C comms error.
 * Aruments:	none
 * RetVal:		none
 ***************************************************************************/
void I2CError (char *ztsModule, char *ztsFunction, char *ztsCommand, uint32_t u32ErrCode)
{
	// Debugging breakpoint trap
	asm("nop");
}
