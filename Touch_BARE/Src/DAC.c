 /***************************************************************************
 * Project	: WaveformGenerator_DAC
 * File		: DAC.c
 * Author	: Phil White
 * Date		: 07 Nov 2023
 * Synopsis : This module provides DAC functionality.
 * **************************************************************************/

/****************************************************************************
 * Required header files		*/
#include "GlobalDefs.h"
#include "stm32f429xx.h"
#include "main.h"
#include "WaveformGenerator.h"
#include "DAC.h"

/******************************************************************************
 * local-only definitions		*/
#define END_BAND_SIZE		256		// Exclude extremes of DAC Range
#define TIMER4_MIN			0x0080			// 128 decimal
#define TIMER4_MAX			0xFFFF			// 65,536 decimal

/*****************************************************************************
 * Enumerations			*/

/**************************************************************************
 * Structure Types		*/

/***************************************************************************
 * Global variable references		*/
uint32_t ulSetDACOutputScale;
uint16_t u16NumDMADataPoints = NUM_DMA_DATA_POINTS;
uint32_t ulClockCount;

/****************************************************************************
 * function declarations of functions defined elsewhere			*/

/****************************************************************************
 * local variable declarations		*/


/**************************************************************************
* Function	: DACInit()
* Synopsis	: Initialise the registers of the DAC and associate with pin PA4.
* **************************************************************************/
void DACInit (void)
{
	// Disable clocks etc. as we may be restarting
	RCC->APB1ENR &= ~RCC_APB1ENR_DACEN;
	DAC->SWTRIGR &= ~DAC_SWTRIGR_SWTRIG1;
	DAC->CR = 0;

	// Enable DAC clock
	RCC->APB1ENR |= RCC_APB1ENR_DACEN;

	// Enable DAC channel 1
	DAC->CR |= DAC_CR_EN1;

	// Enable trigger
	DAC->CR |= DAC_CR_TEN1;

	// Select software trigger as source
	DAC->CR |= DAC_CR_TSEL1;		// = '111'

	//Set output value to 'off'
	DAC->DHR12R1 = 0;

	// Trigger software update  of output
	DAC->SWTRIGR |= DAC_SWTRIGR_SWTRIG1;

	// As we're using 12-bit with prohibited end bands, the scale for
	//	DACSetOutputX100 needs to be configured accordingly
	ulSetDACOutputScale = 0xFFF - (END_BAND_SIZE * 2);
}
		// *****  end of DACInit procedure  *****

/**************************************************************************
* Function	: DACSetOutputX100()
* Synopsis	: Sets the 12-bit DAC output according to the NewDemand
* 				NewDemand x 100 supplied.
* arguments : NewDemandX100
* retval	: none
* **************************************************************************/
void DACSetOutputX100 (uint32_t ulNewDemandX100)
{
	// Restrict demand value between limits of 0 to 10,000
	if (ulNewDemandX100 > TEN_THOUSAND)		// limit to max 100%
	{
		ulNewDemandX100 = TEN_THOUSAND;
	}
	// No need to check < 0 as value is unsigned


	// Set new output demanded - NewDemand is in 0.01% steps, i.e. 000 to 10,000
	DAC->DHR12R1 = END_BAND_SIZE + ((ulSetDACOutputScale * ulNewDemandX100) / TEN_THOUSAND);

	// Trigger update of output
	DAC->SWTRIGR |= DAC_SWTRIGR_SWTRIG1;

}  // end of DACSetOutputX100 function

/*********************************************************************************
 * Function:	DACGetOutputForDemand()
 * Synopsis:	Returns the required DAC low-level value for a given demand
 * 				  level (0-10000 -> 0 - 100%).
 * 	Args:		uint16_t required demand
 * 	Retval:		uint16_t DAC register value required
 * 	**************************************************************************/
uint16_t DACGetOutputForDemand (uint16_t u16RequiredDemand)
{
	return (uint16_t)(END_BAND_SIZE + ((ulSetDACOutputScale) * u16RequiredDemand) / TEN_THOUSAND);

}    // End of DACGetOutputForDemand function

/**************************************************************************************
 * Function:	DACInitDMATransfer()
 * Synopsis:	Initiates DMA transfer (in circular mode, so continual), of data to
 * 				  the DAC at the required frequency update rate to achieve a
 * 				  total period required.
 * 				Note: the DAC triggers the DMA transfer when the timer expires.
 * 	Args:		uint16_t * pDataPoints - pointer to the 16-bit data points
 * 				ullPeriod  - total period for waveform (all data points)
 * 	Retval:		BOOL OK/not OK
 * 	*************************************************************************************/
bool_t DACInitDMATransfer (uint16_t *pDataPoints, uint16_t u16NumPoints, uint64_t ullPeriod)
{
	bool_t bSuccess = FALSE;

	// First, work out what frequency we need to run the timer at,
	//   (time per individual sample update)
	float fTimer4Freq = 1.0 / (((float) ullPeriod / 1000000.0) / u16NumPoints);

	// With our system clock, we need to divide down to the required update rate
	//   to load into the timer counter
//	uint32_t ulSysClockFreq = mainFetchSysClock();
	uint32_t ulAPB2PeripheralClockFreq = mainFetchAPB2PeriphClock();
	ulClockCount = ulAPB2PeripheralClockFreq / fTimer4Freq;

	// Check if within bounds of the 16-bit timer
	if ((ulClockCount  > TIMER4_MIN) && (ulClockCount < TIMER4_MAX))
	{
		// OK to continue
		bSuccess = TRUE;

		// Configure DMA channel/stream as required
		// Enable clock for DMA1*
		RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
		// Disable DMA Stream5 while we configure it
		DMA1_Stream5->CR &= ~DMA_SxCR_EN;
		// Wait until DMA stream is disabled
		while(DMA1_Stream5->CR & DMA_SxCR_EN);
		// // Clear all interrupt flags to ensure no misfiring when enabling
		DMA1->HIFCR |=   DMA_HIFCR_CTCIF5		// Stream transfer complete interrupt flag
					    | DMA_HIFCR_CHTIF5		// Stream half transfer complete interrupt flag
					    | DMA_HIFCR_CTEIF5		// Transfer error interrupt flag
					    | DMA_HIFCR_CDMEIF5		// Direct mode interrupt flag
					    | DMA_HIFCR_CFEIF5;		// FIFO error interrupt flag
		// Set data width (Msize/Psize) to be halfword (16-bit as 12 bits for DAC values): '01'
		DMA1_Stream5->CR |=  (DMA_SxCR_MSIZE_0 | DMA_SxCR_PSIZE_0);
		DMA1_Stream5->CR &= ~(DMA_SxCR_MSIZE_1 | DMA_SxCR_PSIZE_1);
		// Configure for memory increment
		DMA1_Stream5->CR |= DMA_SxCR_MINC;
		// Make DMA work in a circular fashion.
		DMA1_Stream5->CR |= DMA_SxCR_CIRC;
		// Select Channel 7
		DMA1_Stream5->CR |= DMA_SxCR_CHSEL_0 | DMA_SxCR_CHSEL_1 | DMA_SxCR_CHSEL_2;
		// Set source address (for data to be sent to the DAC - the waveform data
		DMA1_Stream5->M0AR = (uint32_t)pDataPoints;
		// Set destination address (where to send the data)
		DMA1_Stream5->PAR = (uint32_t) &DAC->DHR12R1;		// DAC holding registet
		// Set the transfer direction
		DMA1_Stream5->CR |=  DMA_SxCR_DIR_0;
		DMA1_Stream5->CR &= ~DMA_SxCR_DIR_1;
		// Set number of data  transfers per cycle (circular transfers)
		DMA1_Stream5->NDTR = u16NumPoints;
		//Enable the channel - Note: it won't transfer until triggered by the DAC
		DMA1_Stream5->CR |= DMA_SxCR_EN;

		// Configure the timer (TIM4) and set the required update rate.
		// Note: this will prompt the DAC transfer from holding register
		//         to output register AND initiate another DMA transfer
		//         into the holding register.
		// Enable the timer clock
		RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;
		// Set the auto-reload, as calculated above.
		TIM4->ARR = (uint16_t) ulClockCount;		// At least 128 cycles
		// Enable the TRGO event generation via master mode selection
		TIM4->CR2 |= TIM_CR2_MMS_1;
		// Enable the timer
		TIM4->CR1 |= TIM_CR1_CEN;	// Start the timer; this does not trigger the transfer.

		// DAC configuration for timer/DMA usage
		// Enable clock
		RCC->APB1ENR |= RCC_APB1ENR_DACEN;
		// Set DMA enable
		DAC->CR |= DAC_CR_DMAEN1;
		// Set DAC channel 1 trigger  selection (Timer4 TRGO)
		DAC->CR |= DAC_CR_TSEL1_0 | DAC_CR_TSEL1_2;
		DAC->CR &= ~DAC_CR_TSEL1_1;					// =101
		// Enable the DAC
		DAC->CR |= DAC_CR_EN1;
		// Enable the channel trigger - this kicks things off
		DAC->CR |= DAC_CR_TEN1;
	}
	else
	{
		// Disable the timer and the DMA transfer
		TIM4->CR1 &= ~TIM_CR1_CEN;
		DAC->CR &= ~DAC_CR_TEN1;
		bSuccess = FALSE;
//		WFGStoreUnderDMAControlFlag(FALSE);
	}
	return bSuccess;
}		// End of DACInitDMATransfer function

/**************************************************************************************
 * Function:	DACTerminateDMATransfer()
 * Synopsis:	Stop the current DMA transfer by disabling the DAC, disabling Timer4
 * 					and unsetting the Timer4-DMA trigger.
 * 	Args:		none
 * 	Retval:		none
 * 	*************************************************************************************/
void DACTerminateDMATransfer (void)
{
	// Disable DMA Stream5 while we configure it
	DMA1_Stream5->CR &= ~DMA_SxCR_EN;
	// Wait until DMA stream is disabled
	while(DMA1_Stream5->CR & DMA_SxCR_EN);

	// // Clear all interrupt flags to ensure no misfiring when enabling
	DMA1->HIFCR &= ~(DMA_HIFCR_CTCIF5 |		// Stream transfer complete interrupt flag
				     DMA_HIFCR_CHTIF5 |		// Stream half transfer complete interrupt flag
				     DMA_HIFCR_CTEIF5 |		// Transfer error interrupt flag
				     DMA_HIFCR_CDMEIF5 |	// Direct mode interrupt flag
				     DMA_HIFCR_CFEIF5   );	// FIFO error interrupt flag

	// Disable Time4 and the DMA  transfer trigger
	TIM4->CR1 &= ~TIM_CR1_CEN;
	DAC->CR &= ~DAC_CR_EN1;
	DAC->CR &= ~DAC_CR_TEN1;
}
		// *****   DACTerminateDMATransfer   *****

/************************************************************************************
 * 		Helper Functions
 ************************************************************************************/

/**************************************************************************************
 * Function:	DACGetTIM4Ticks()
 * Synopsis:	A helper routine for a CommandHandler call that displays the
 * 				   Timer4 period and frequency.
 * 				Added for debugging
 * 	Args:		None
 * 	Retval:		Timer4 period in tick (about 13.8 nano-secs for 72MHz clock)
 * 	*************************************************************************************/
uint32_t DACFetchTIM4Ticks (void)
{
	return ulClockCount;
}

///*****************************************************************
// * Function:	WFGStoreDMAPoints()
// * Synopsis:	A helper function to store the
// * 			  u16NumDMADataPoints value.
// * Args:		new value, count
// * return:		none
// * ***************************************************************/
void DACStoreDMAPoints(uint16_t NewDMAPoints)
{
	u16NumDMADataPoints = NewDMAPoints;
}
		// *****  end of DACStoreDMAPoints procedure  *****

/*****************************************************************
// * Function:	WFGFetchDMAPoints()
// * Synopsis:	A helper function to alter the
// * 				   u16NumDMADataPoints.
// * 				   Default is 5000usec./
// * Args:		new value, in usec
// * return:	none
// * ***************************************************************/
uint16_t DACFetchDMAPoints(void)
{
	return u16NumDMADataPoints;
}


// end of DAC.c source file

