/******************************************************************************
 * Project:		Touch_BARE
 * File:		SPI_IO.c
 * Synopsis:	This module isolates the SPI Bare Metal access functions.
 * 				This module is, hopefully, reusable
 * Author:		Phil White
 * Date:		17Mar2026
 */

#include "SPI_IO.h"
#include "Systick.h"
#include "stm32f429xx.h"
#include <stdint.h>

/******************************************************************************
 * Function:		SPITransmit()
 * Synopsis:		Write the given number of bytes to the Gyro chip.
 * 					Wait until transmission is compete (blocks).
 * 					The routine times out if any bit teting fails.
 * Arguments:		Address of handle structure,
 * 					Array of bytes to be transmitted,
 * 					number of bytes to transmit,
 * 					Timeout(uSecs).
 * RetVal:			Timeout error flag
 *****************************************************************************/
 bool_t SPITransmit(SPI_HandleTypeDef * phSPI,
		 	 	 	uint8_t * pData,
		 	 	 	uint16_t u16Size,
					uint32_t u32Timeout)
 {
	 bool_t bTimeoutErr = FALSE;
	 volatile uint32_t tmpreg_ovr;
	 uint8_t u8Zero = 0;
	 uint8_t * pZero = &u8Zero;

	 // Note the time we start this operation
	 uint64_t ullSPIStartTimeStamp = SysTickGetTimeStamp();

	 phSPI->pTxBuffPtr = (uint8_t *) pData;
	 phSPI->u16TxCount = u16Size;
	 phSPI->u16TxSize  = u16Size;
	 phSPI->pRxBuffPtr = (uint8_t *) pZero;
	 phSPI->u16RxCount = 0;
	 phSPI->u16RxSize  = 0;

	  // Transmit any further characters in TX buffer
	 while(phSPI->u16TxCount > 0)
	 {
		// wait while any previous TX completes, TXE must be 1
		if (((phSPI->Instance->SR) & SPI_SR_TXE) == SPI_SR_TXE)
		{		// TXE is set, place next character to send in DR
//			*((volatile uint8_t *) &phSPI->Instance->DR) =
//										*((const uint8_t *) phSPI->pTxBuffPtr);
			phSPI->Instance->DR = *pData;
			pData += sizeof(uint8_t);
			phSPI->u16TxCount--;
		}
		else		// TXE not yet set.  Test for timeout.
		{
			if (SysTickElapsedMicroseconds(ullSPIStartTimeStamp) > u32Timeout)
			{
			// Timeout has occurred.
				bTimeoutErr = TRUE;
			}
				// No timeout but TXE not yet set, wait in while loop.

		}
	 }

	 // Check the end of the transaction

	 // Wait until TXE flag set; transmission is complete
	 while( !(((phSPI->Instance->SR) & SPI_SR_TXE) == SPI_SR_TXE))
	{
		 if (SysTickElapsedMicroseconds (ullSPIStartTimeStamp) >= u32Timeout)
		{
			 // Timeout has occurred
			 return (bTimeoutErr = TRUE);
		}
	}
	 // Wait until BSY flag is clear
	 while( (((phSPI->Instance->SR) & SPI_SR_BSY) == SPI_SR_BSY))
	{
		 // Busy, check for timeout and loop to wait.  This blocks.
		 if (SysTickElapsedMicroseconds (ullSPIStartTimeStamp) >= u32Timeout)
		{
			 // Timeout has occurred
			 return (bTimeoutErr = TRUE);
		}
	}

	 // All OK
	 // Reset the OVR flag (if set) by reading the DR and SR registers
	 tmpreg_ovr = phSPI->Instance->DR;
	 tmpreg_ovr = phSPI->Instance->SR;
	 ErrNull(tmpreg_ovr);

	 return bTimeoutErr;
 }			// End of SPI_Transmit procedure

 /*****************************************************************************
  * Function:		SPIReceive()
  * Synopsis:		1. Wait for SR:BSY to clear
  * 				2. Send single dummy data byte before reading data
  * 				3. Wait for SR:RXNE to set - data available (blocks)
  * 				4. Read data from DR
  * Arguments:		Address of Handle structure,
  * 				address of data array,
  * 				length of data in array,
  * 				Timeout (uSecs).
  * RetVal:			Timeout error flag;  data returned indirectly
  *******************************************************************************/
 bool_t SPIReceive(SPI_HandleTypeDef * phSPI,
		 	 	   uint8_t * pRxData,
				   uint16_t u16RxSize,
				   uint32_t u32Timeout)
 {
	 uint16_t u16InitialTxCount;
	 uint64_t ullSPIStartTimeStamp;
	 bool_t bTxAllowed = TRUE;	// Initially in transmit state;  this is a state variable
	 bool_t bTimeoutErr = FALSE;		// No timeout yet
	 volatile uint32_t u32Count;

//	 // Note the time we start this operation
	 ullSPIStartTimeStamp = SysTickGetTimeStamp();
	 u32Count = u32Timeout;

	 uint8_t u8Zero = 0;
	 uint8_t * pZero = &u8Zero;

	 // Save work variables in (volatile) structure
	 u16InitialTxCount = 1;

	 phSPI->pRxBuffPtr = (uint8_t *) pRxData;
	 phSPI->u16RxCount = u16RxSize;
	 phSPI->u16RxSize  = u16RxSize;
	 phSPI->pTxBuffPtr = pZero;		// Transmit a 'dummy' zero.
	 phSPI->u16TxCount = 1;
	 phSPI->u16TxSize  = 1;


	 // ***** Transmit the TxBuffer*****

	 if (u16InitialTxCount == 1)
	 {
		 // Set up first character to transmit; this is always zero
		 *((volatile uint8_t *) &phSPI->Instance->DR) = *((const uint8_t *)phSPI->pTxBuffPtr);
		 phSPI->pTxBuffPtr += sizeof(uint8_t);
		 phSPI->u16TxCount--;
		 bTxAllowed = FALSE;
	 }

	 // Transmit any remaining characters
	 while (phSPI->u16TxCount > 0 || phSPI->u16RxCount > 0)
	 {
		 // Check that the TXE flag is set
		 if ( ((phSPI->Instance->SR & SPI_SR_TXE) == SPI_SR_TXE)		// Is TXE set
				 	 	 	 	 &&										//     .and.
						(phSPI->u16TxCount > 0)							// are there characters still to send
								&&										//     .and.
							(bTxAllowed)  )								// are we in transmit sttate
		 {
			 // TXE == 1, send next character.
			 *((volatile uint8_t *) &phSPI->Instance->DR) = *((const uint8_t *) phSPI->pTxBuffPtr);
			 phSPI->pTxBuffPtr++;
			 phSPI->u16TxCount--;
			 // Next data is a receive(Rx), Tx not allowed
			 bTxAllowed = FALSE;										// Switch to receive state
		 }
		 // else - TXE not set, Tx buffer full, transmit state, continue loop until TXE is set

		 // If RXNE flag is set, read and save DR to clear flag
		 if (// ( ((phSPI->Instance->SR & SPI_SR_RXNE) == SPI_SR_RXNE))	// Is RXNE set
			 //	 	 	 	 	 	 	 &&								//    .and.
								(phSPI->u16RxCount > 0)					// are there characters still to receive
										&&								//    .and.
									!bTxAllowed	)						// are we in receive state?
		 {
			 // Rx buffer is full, store the received character in Rx buffer.
			 *(uint8_t *) phSPI->pRxBuffPtr = phSPI->Instance->DR;
			 phSPI->pRxBuffPtr++;
			 phSPI->u16RxCount--;
			 // Next  data is a transmission, Tx is allowed
			 bTxAllowed = TRUE;											// switch to transmit state
		 }
		// else  -  RXNE not set, buffer empty, receive state, continue loop and wait for RXNE to clear.

		// Check for timeout
		if (SysTickElapsedMicroseconds(ullSPIStartTimeStamp) > u32Timeout)
		{
			bTimeoutErr = TRUE;
			break;
		 }
		 //else - not timed out, continue loop.

	 }		// end while counts > 0 loop

	 // Check for end of transaction.
	 // Wait until TXEis set.
	 while ( !((phSPI->Instance->SR & SPI_SR_TXE) == SPI_SR_TXE) )		// Is TXE set?
	 {
		 // No.  Has transaction timed out?
		 if (SysTickElapsedMicroseconds(ullSPIStartTimeStamp) > u32Timeout)
		 {		// Yes
			 bTimeoutErr = TRUE;
			 return bTimeoutErr;
		 }
	 	 else 	// TXE not set and loop not timed out.
	 	 {
	 		 // Control the BSY flag.
			 do
			 {
				 if (u32Count == 0)
				 {
			 	 	 break;
				 }
				 u32Count--;
			 } while ( (phSPI->Instance->SR & SPI_SR_BSY) == SPI_SR_BSY);
	 	 }
		 // BSY is now clear.
	 }
	 // TXE is now set, continue

	 // Save the result in the TX buffer
	 *pRxData = phSPI->Instance->DR;

	 // Clear the OVRFLAG flag, if necessary, by reading the SR and DR registers.
	 volatile uint32_t tmpreg_ovr = phSPI->Instance->DR;
	 	 	 	 	   tmpreg_ovr = phSPI->Instance->SR;
	 ErrNull(tmpreg_ovr);

	 return bTimeoutErr;		// Received characters are in phSPI->pRxBuffPtr
 }

 // Stub procedure to suppress 'unused variable' compiler messages
 void ErrNull (volatile uint32_t x)
 {
 	// do  nothing, ignore x.
 	return;
}
