/****************************************************************************
 * Project:		Waveform Generator - Standard Waveforms - Custom Command - 2
 * File:		USART.c
 * Author:		Phil White
 * Synopsis:	Provides DMA functionality
 * 			The DMA mechanism will replace the use of interrupts.
 *			This version fixes the message corruption bug.
 *			Modifications made ready forCommand version.
 *****************************************************************/
#include "stm32f429xx.h"
#include "GlobalDefs.h"
#include "WaveformGenerator.h"
#include "main.h"
#include "SysTick.h"
#include "USART.h"
#include <stdint.h>
#include <ctype.h>
#include <math.h>

/********************** local definitions ************************/
#define RX_TIMEOUT		50000
#define RX_BUFF_SIZE    (MAX_CUSTOM_DATA_LENGTH * 6)  + 13
		// Up to 5 characters per number plus comma + length of command.warning


/********************** enumerations  ******************************/
typedef enum
{
	RxIdle = 0,
	Receiving,
	RxOverflow,
	RxMsgCompleted,
	TransmissionStart,
	WaitingTransmissionEnd
} eUSART_STATE;

/************************* local variables ********************/
eUSART_STATE USARTState = RxIdle;
char cRxData[RX_BUFF_SIZE];		// Rx input buffer
uint32_t RxDataCount = 0;		// count of character received
char *pTxData;					// pointer to TX data
uint32_t TxDataCount;			// count of character to send
uint8_t bRxProcessingCompleted = FALSE;
uint8_t bTransmissionRequired  = FALSE;
RxData_t ReceivedData;			// Received data structure
uint32_t ulFclock;

/************************************************************
 * Functions defined elsewhere    */

/****************************************************************
 * Function	:		USARTInit
 * Synopsis	:	Initialise the USART peripheral with the
 * 			 given Baud Rate and other default parameters
 * Arguments:	Baud Rate, bits/sec
 * Retval	:	none
 * ****************************************************************/

void USARTInit (uint32_t ulBaudRate)
{
	// Disable bus etc since we may reinitialise
	RCC->APB2ENR &= ~RCC_APB2ENR_USART1EN;
	USART1->CR1 &= ~(USART_CR1_TE | USART_CR1_RE | USART_CR1_UE);
	NVIC_DisableIRQ (USART1_IRQn);

	// Fetch System Clock value
//	uint32_t ulSysClockFreq = mainFetchSysClock();

	// Enable clock for USART1
	RCC->APB2ENR |= RCC_APB2ENR_USART1EN;		// clock 180 or 72Mhz

	// Baud Rate calculation
	// USARTDivisor = Fclk / 8 x (2 - Over8) x BaudRate
	// USARTDivisor = 72000000 / 8 * (2 - O) x 2000000

	//	 // Establish the MAX_NUM_DMA_DATA_POINTS constant as a variable
	//	//    (that initialises to the constant)
	//	uint16_t u16NumDMADataPoints = NUM_DMA_DATA_POINTS;

	// Take fractional part x 16 and whole part as Mantissa
	// USART1->BRR = (Mantissa <<4) | Fractional
//	ulFclock = mainFetchSysClock();
	ulFclock = mainFetchAPB2PeriphClock();
	float USARTDivisor = (float)ulFclock / (8 * 2 * ulBaudRate);
	int32_t Mantissa = floor(USARTDivisor);
	uint8_t u8Fraction = (uint8_t)((USARTDivisor - Mantissa) * 16);
	USART1->BRR = (Mantissa << 4) | u8Fraction;

	// Hardware flow control is disabled, by default
	// 8-bit, 1 start bit, 1 stop bit, no parity are as defaults
	// Enable the USART1
	USART1->CR1 |= USART_CR1_UE;

	// Enable Tx and Rx functions
	USART1->CR1 |= USART_CR1_TE | USART_CR1_RE;

	// Initialise the flag to indicate any previous Rx,
	//   processing has been blocked.
	//   Thus prompt resetting to RX mode
	bRxProcessingCompleted = TRUE;

	// Rx/Tx interrupt flags are clear on reset
	// Enable interrupts for USART1
	NVIC_EnableIRQ (USART1_IRQn);


}			// end of USARTInit function source file

/*************************************************************
 * Function	:		USARTClearRx()
 * Synopsis	:		Clear the Rx Processing flag
  * Arguments:		none
 * Retval	:		none
 * ****************************************************************/
void USARTClearRx (void)
{
	// Simply set the flag to be picked up by the state machine
	bRxProcessingCompleted = TRUE;

}        // End of USARTClearRx procedure

/*************************************************************
 * Function	:		DMA2Stream7IRQHandler()
 * Synopsis	:		Handle the DMAStream7interrupts
 * 				DMA2 Stream 7 set to raise an
 * 				  interrupt on the transfer of  the last
 * 				  byte to USART Tx.
  * Arguments:		none
 * Retval	:		none
 * ****************************************************************/
void DMA2_Stream7_IRQHandler(void)
{
	// DMA Tx complete on USART1?
	if (DMA2->HISR & DMA_HISR_TCIF7)
	{
		// Clear DMA interrupt flag
		DMA2->HIFCR |= DMA_HIFCR_CTCIF7;

		// We are here because the last byte has been passed to the
		//   USART.  We must now detect the end of the transmission
		//   when the Tx buffer becomes empty.
		// DMA only signals the start of last byte.  Set the UART
		//   interrupt to detect actual transmission completion.

		// Enable the USART Tx Completed flag interrupt to capture
		//   the end of the final byte transmission.
		USART1->CR1 |= USART_CR1_TCIE;

	}
}        // End of DMA2_Stream7_IRQ_Handler procedure

/*************************************************************
 * Function	:		DMA2_Stream2_IRQHandler()
 * Synopsis	:		Handle the DMA_Stream2 interrupts
 * 				DMA2 set to raise an interrupt when the
 * 				   Rx buffer is full.
  * Arguments:		none
 * Retval	:		none
 * ****************************************************************/
void DMA2_Stream2_IRQHandler(void)
{
	// Has DMA Rx filled Rx buffer?
	if (DMA2->LISR & DMA_LISR_TCIF2)
	{
		// Simply 'ack' the interrupt - state machine will handle
		//   the rest.
		DMA2->LIFCR |= DMA_LIFCR_CTCIF2;
	}
}		// end of DMA2_Stream2_IRQHandler procedure

/*************************************************************
 * Function	:		USART1_IRQHandler()
 * Synopsis	:		Handle the USART1 interrupts
 *				  (only TC with DMA)
 * Arguments:		none
 * Retval	:		none
 * ****************************************************************/
void USART1_IRQHandler (void)
{
	// Has last byte been sent after DMA transfer completed?
	if (USART1->SR & USART_SR_TC)
	{
		// Clear the interrupt(
		USART1->SR &= ~USART_SR_TC;

		// Also, disable the interrupt until needed further.
		USART1->CR1 &= ~USART_CR1_TCIE;

		// Declare transmission complete by clearing the number of
		//   bytes to transmit
		TxDataCount = 0;
	}
}    // end of USART1_IRQHandler procedure

/*************************************************************
 * Function	:		RxViaDMA()
 * Synopsis	:		Configure receiving via DMA
 * Arguments:		pointer to destination,
 *                 	length of data to transfer
 * Retval	:		none
 * ****************************************************************/
void RxViaDMA (uint32_t pDest, uint32_t len)
{
	// Disable DMA2, Stream2 while configuring it.
	DMA2_Stream2->CR &= ~DMA_SxCR_EN;

	// Wait until DMA Stream2 is disabled
	while (DMA2_Stream2->CR & DMA_SxCR_EN);

	// Clear all interrupt flags to ensure  no misfiring when enabling.


	DMA2->LIFCR |= (DMA_LIFCR_CTCIF2 |	// stream transfer interrupt flag
			    DMA_LIFCR_CHTIF2 |	// stream half transfer interrupt flag
			    DMA_LIFCR_CTEIF2 |  // stream transfer error int’rptflag
			    DMA_LIFCR_CDMEIF2|  // direct mode error interrupt flag
			    DMA_LIFCR_CFEIF2) ;	// FIFO error interrupt flag

	// Set peripheral address - where to store the data received
	DMA2_Stream2->PAR = (uint32_t) &USART1->DR;

	// Set destination address - for data coming from USART1 data register
	DMA2_Stream2->M0AR = pDest;

	// Set length - maximum
	DMA2_Stream2->NDTR = len;

	// Select stream channel (Stream2, channel 4 = USART1_Rx)
	DMA2_Stream2->CR |= DMA_SxCR_CHSEL_2;

	// Configure for memory increment
	DMA2_Stream2->CR |= DMA_SxCR_MINC;

	// Configure MSIZE/PSIZE   '00' = 8 bits
	DMA2_Stream2->CR &= ~(DMA_SxCR_MSIZE_1 | DMA_SxCR_PSIZE_1);
	DMA2_Stream2->CR &= ~(DMA_SxCR_MSIZE_1 | DMA_SxCR_PSIZE_1);

	// Configure transfer direction (clear bits 0 and 1) '00'
	//   - peripheral to memory
	DMA2_Stream2->CR &= ~(DMA_SxCR_DIR_0 | DMA_SxCR_DIR_1);

	// Enable 'transfer complete' interrupt - to trap overrun
	DMA2_Stream2->CR |= DMA_SxCR_TCIE;

	// Enable the DMA interrupt in NVIC
	NVIC_EnableIRQ (DMA2_Stream2_IRQn);

	// Enable direct mode and disable FIFO
	DMA2_Stream2->FCR = 0;

	// Configure USART to use DMA for Rx
	USART1->CR3 |= USART_CR3_DMAR;		// DMA controls USART

	// Enable DMA2 Stream
	DMA2_Stream2->CR |= DMA_SxCR_EN;
}

/*************************************************************
 * Function	:		TxViaDMA()
 * Synopsis	:		Configure and initiates transmission of
 * 				  data via DMA controller.
 * 				Note: USART1 Tx is on DMA2, Stream7,
 * 				  (see Sect 10.3.3 table 42/43 of RM0090).
  * Arguments:		pointer to source,
  *                 	length of data to transfer
 * Retval	:		none
 ******************************************************************/
void TxViaDMA (uint32_t pSrc, uint32_t len)
{
	// Disable DMA2, Stream7 while we configure it.
	DMA2_Stream7->CR &= ~DMA_SxCR_EN;
	// Wait until DMAStream is disabled
	while(DMA2_Stream7->CR & DMA_SxCR_EN);

	// Clear all interrupt flags to ensure no mis-firing when enabled.
	DMA2->HIFCR |= (DMA_HIFCR_CTCIF7  |	// stream transfer interrupt flag
			    DMA_HIFCR_CHTIF7  |	// stream half transfer interrupt flag
			    DMA_HIFCR_CTEIF7  |  // stream t’fer error interrupt flag
			    DMA_HIFCR_CDMEIF7 |  // direct mode error interrupt flag
			    DMA_HIFCR_CFEIF7  ); // FIFO error interrupt flag

	// Set destination (Peripheral Address Register) to be the USART
	//   data register
	DMA2_Stream7->PAR = (uint32_t)&USART1->DR;

	// Set the source
	DMA2_Stream7->M0AR = pSrc;

	// Set length
	DMA2_Stream7->NDTR = len;

	// Select the stream channel; Stream7, Channel 4 for USART1_Tx
	DMA2_Stream7->CR = DMA_SxCR_CHSEL_2;	// CHSEL_2 is Channel 4

	// Configure for memory increment
	DMA2_Stream7->CR |= DMA_SxCR_MINC;

	// Configuration transfer direction (set bit 0) - memory to peripheral
	DMA2_Stream7->CR |= DMA_SxCR_DIR_0;

	// Enable 'transfer complete' interrupt
	DMA2_Stream7->CR |= DMA_SxCR_TCIE;

	// Enable direct mode and disable FIFO
	DMA2_Stream7->FCR = 0;

	// Enable the DMA2 stream
	DMA2_Stream7->CR |= DMA_SxCR_EN;

	// Configure USART to use DMA for transmission
	USART1->CR3 |= USART_CR3_DMAT;

	// Enable the DMA interrupt in NVIC
	NVIC_EnableIRQ(DMA2_Stream7_IRQn);
}

/*******************************************************************
 * Function	:		USARTFetchRx
 * Synopsis	:		Returns Rx data, if any
 * Arguments:		none
 * Retval	:		RxData_t		// Structure containing Rx details\..nbcxz
 * 									//    and data
 * ****************************************************************/
RxData_t USARTFetchRx (void)
{
	// Is there a message to provide?
	if (USARTState == RxMsgCompleted)
	{
		// Message has been received.
		ReceivedData.u16DataLen = RX_BUFF_SIZE - DMA2_Stream2->NDTR;

		ReceivedData.pData = cRxData;
	}
	else
	{
		ReceivedData.u16DataLen = 0;
	}

	return ReceivedData;
}

/*******************************************************************
 * Function	:		USARTRequestTx
 * Synopsis	:		Handles processing of USART communications data (Tx/Rx)
 * Arguments:		uint8_y * pointer to data,
 * 					uint32_t  number of bytes to transmit
 * Retval	:		TRUE=transmitting, FALSE=Can't transmit as
 * 												already transmitting
 * ****************************************************************/
uint8_t USARTRequestTx (char *pTxDataRequested, uint32_t TxDataCountRequested)
{
//	WFGStoreMessageWaitingFlag(FALSE);
	uint8_t bTransmissionAccepted = FALSE;

	switch (USARTState)
	{
		case RxIdle:
		case Receiving:
		case RxMsgCompleted:
			// Store the transmission details.
			pTxData = pTxDataRequested;
			TxDataCount = TxDataCountRequested;

			// Indicate to the state machine that a transmission is needed
			bTransmissionRequired = TRUE;
			bTransmissionAccepted = TRUE;
			break;
		default:
			// Nothing to do here, can't transmit
			break;
	}
	return bTransmissionAccepted;
}

/*******************************************************************
 * Function	:		USARTProcess
 * Synopsis	:		Forth version: receive whole messages before
 *  				   sending them using DMA, then echo back, also
 *  				   using DMA.
 *  				   Fifth version, adapted for'command' processing.
 * Arguments:		none
 * Retval	:		none
 * ****************************************************************/
void USARTProcess (void)
{
// **** Phase 5 ******   As Phase 4 but adapted for command
/*****************************************************************
*  Local variables, declared static but scope limited            */
static
uint64_t ullUSARTTimeStamp;	// Use for detecting end of message,
							// i.e. no more Rx for a period.
static
uint32_t ulRxCountPrev;		// Used for tracking how many bytes
					//   were received via IRQ
					//   last time we checked. Initially zero.

/******************************************************************
*   Local variables                                               */
/****************************************************************/
uint32_t ulNDTR;			// Local save for bug fix no. 2

/*****************************************************************/

	// If there is a requirement to transmit a message, we can assume
	//   any received message  is dealt with and override with
	//   the transmission
	if (bTransmissionRequired)
	{
		USARTState = TransmissionStart;
	}

	// Action here depends on state of port
	switch (USARTState)
	{
		case RxIdle:
			// Has any previously received message been dealt with?
			//   i.e. is it time to re-initialise and wait for
			//   another Rx message?
			if (bRxProcessingCompleted == TRUE)
			{
				// Clear down the Rx counter , ready for new message
				RxDataCount = 0;
				ulRxCountPrev = RX_BUFF_SIZE;
			}

			// Configure for receiving via DMA
			RxViaDMA((uint32_t)cRxData, RX_BUFF_SIZE);
			USARTState = Receiving;
			break;

		case Receiving:
			// Have we received more bytes via DMA?
			ulNDTR =  DMA2_Stream2->NDTR;		// bug fix
			if (ulNDTR < ulRxCountPrev)
			{
				// Update local copy of count
				ulRxCountPrev = ulNDTR;

				// As more data coming in, note time to
				// detect when ended
				ullUSARTTimeStamp = SysTickGetTimeStamp();
			}

			// Check for overflow
			else if (ulNDTR == 0)			// bug fix no. 2

			 {
				USARTState = RxOverflow;
			 }
			// Include a check for some bytes
			else if (ulNDTR < RX_BUFF_SIZE)	// bug fix no. 2
			{
				// Has enough time elapsed to denote the end of message?

				if (SysTickElapsedMicroseconds (ullUSARTTimeStamp) > RX_TIMEOUT)
				{
					// Message reception completed
					USARTState = RxMsgCompleted;

					// Ensure that buffer is zero terminated
					cRxData[RX_BUFF_SIZE - ulNDTR] = 0;	// bug fix

				}
			}
			else		// bug fix no. 1
			{
				// No characters received yet, keep the timestamp
				//   up to date for when we do
				ullUSARTTimeStamp = SysTickGetTimeStamp();
			}
			break;

	    case RxOverflow:
	    	// If DMA USART_Rx receives enough bytes to fill up the buffer,
	    	//   this is an overflow condition, simply reset to continue receive
	    	//   bytes f the start of the buffer again.
	    	// Incomplete/corrupt messages will be discarded later.
	    	USARTState = RxIdle;
	    	break;

	    case RxMsgCompleted:
	    	// This is now a 'wait state'.  Hold on to the data until
	    	//   another module has processed it and called 'USATClearRx().

//	    	// Added feature: upper-case each character
	    	//  Not required for WFG-Command version as data is not echoed
//	    	for (int i=0; i<RX_BUFF_SIZE; i++)
//	    	{
//	    		cRxData[i] = toupper(cRxData[i]);
//	    	}
	    	break;

		case TransmissionStart:
			// Trigger USART Tx via DMA ...
			TxViaDMA((uint32_t)pTxData, TxDataCount);

			// Now, wait for the transmission to end
			USARTState = WaitingTransmissionEnd;

			// Turn off 'required' flag to stop repetition
			bTransmissionRequired = FALSE;
			break;

		case WaitingTransmissionEnd:
			// Has the transmission completed via DMA?
			if (TxDataCount == 0)
			{
				// Set the state back to RxIdle to go again.
				USARTState = RxIdle;
			}
			break;
	}
}    // end of USARTProcess procedure

/*******************************************************************
 * Function	:		USARTTxRequestComplete()
 * Synopsis	:		This function simply indicates that the current
 * 					TxRequest has finished.
 *  				A program requiring successive USARTTxRequest
 *  				calls should use this function to wait (and block)
 *  				between calls//		// debug:  "Start:%ld  Curr:%ld End:%ld  n:%d Signal:%f\n", (long int)Start, (long int)Curr, (long int)End, n, fWaveSignal
//		float Start = *ullWFGStartTimeStamp;
//		float Curr  = *ullWFGCurrentTimeStamp;
//		float End  // = ullWFGEndTimeStamp;
//		__NOP();
//
 *
 * Arguments:		none
 * Retval	:		TxRequest has completed (=TRUE), or still transmitting (=FALSE)
 * ****************************************************************/
bool_t USARTTxRequestComplete(void)
{
	return (TxDataCount == 0);
}

//		end of source file USART.c
