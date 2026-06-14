/*************************************************************
 * File:		ADC.c
 * Synopsis:	This module adds Analogue to Digital (ADC) conversion functionality.
 * 				This version addresses the ADC DMA Challenge set by SB.
 * 				This code has two sub-modules:
 * 					1. Reads temperature sensor IN18, on interrupt.
 * 					2. Reads ADC IN4 (pin PF6, electrically
 * 					     connected to DAC Output (PA4), continuously.
 * 					   The DAC Output on pin PA4 is a signal from the
 * 					      Waveform Generator. In this instance we generate
 * 					      a 1 kHz sine wave.
 * 					   The program reads 1000 ADC samples from IN4 and stores
 * 					      them in a memory array using DMA from the ADC to
 * 					      the memory array..  The conversion/transfers are
 * 					      triggered by a timer set to a 30uSec sampling interval.
  * Author:		Phil White
 * Date:		08-Feb-1925
 * 				10-Apr-2025 - Added DMA transfer (challenge).
 * Git Branch:	ADC_DMA
 * *********************************************************/

// Required header files
#include "stm32f429xx.h"
#include "GlobalDefs.h"
#include "ADC.h"
#include "USART.h"
#include "WaveformGenerator.h"
#include "SysTick.h"
#include "string.h"
#include <sys/param.h>

// Local-only definitions

#define ADCIRQHandler(x)	ADC_IRQHandler(x)		// for code style consistency

// Enumerations
// Define enumerations for a processing State Machine
typedef enum
{
	eAcqNotAcquiring = 1,		//
	eAcqAcquiring,
	eAcqTransferring,
	eAcqFinished
} eAcq_t;

// Global variable references

// Local-only variable declarations
uint32_t ulADCSystemClock;
uint32_t ulADCAPB1Clock;
uint32_t ulADCAPB2PeriphClock;
uint32_t ulADCAPB2TimerClock;
uint32_t ulADCClock;

float fFilteredTemperature = 25.0;
float fRawTemperature;
uint32_t ulADCTemperatureOutput;
bool_t bNewTemperatureDataReady = FALSE;
float fADC;
uint32_t ulADCAnalogueValue;
uint32_t ulADCAveraging = 10;
uint32_t ulAlpha, ulBeta;
// for testing
uint32_t ulMinADC = 10000;
uint32_t ulMaxADC = 0;
uint64_t ullADCTimeStampAtStart;
uint64_t ullADCNextReadingTimeStamp;
uint32_t ulADCSampleTimeMicroSec = 30;		// Min. time between readings in uSec;
											//		settable via CommandHandler
bool_t bADCDMATransferIsComplete = FALSE;	// Set TRUE in 'DMA2_Stream1_IRQHandler'
uint64_t ullConversionTimeStamp;
uint64_t ullSysTickConversion;
uint64_t ullADCCurrTimeStamp;
uint64_t ullADCSampleTimeTicks;				// as above, in Ticks, calculated in ADCStart()
uint32_t ulTIM3Clock;
bool_t bADCInitDone = FALSE;
bool_t bFTT = TRUE;
uint16_t usADCElapsedTime;
// Processing State Machine status
eAcq_t ADCAcqStatus = eAcqNotAcquiring;

// structures
// Declare the storage arrays; this array is the DMA destination
typedef
	struct
	{
		// Arrays are dimensioned to 1001 to facilitate data smoothing.
		uint32_t ulADCAmplitude[ADC_ARRAY_SIZE];
		uint32_t ulADCCumulativeElapsedTimeMicrosec[ADC_ARRAY_SIZE];
		uint32_t ulADCArrayIndex;
	} tADCStruct;
tADCStruct sADCAllData;

// debugging counts
uint32_t ulADCTransferCount = 0;


/************************************************************
 * Function:		ADCInit()
 * Synopsis:		This procedure initialises ADC1 and ADC3 for
 * 					  the two sub-modules described above.
 * 					It is called just once during the first call
 * 					   of ADCRun() (from main loop).
 * 					Some settings have to be set dynamically,
 * 					   according to the sub-module.
 * 					   Also sets up Timer and DMA
 * Arguments:		None
 * Retval:			None
 * *********************************************************/
void ADCInit(void)
{
	// Calculate exponential smoothing parameters
	ulAlpha = ulADCAveraging; 	// 10
	ulBeta = (100 - ulAlpha);	// 90

	// Enable ADC Clocks
	RCC->APB2ENR |= (RCC_APB2ENR_ADC1EN | RCC_APB2ENR_ADC3EN);

	// The system clock is either 72MHz or 180MHz, set by Set SysClock nnn (72 or 180).
	// Note: max ADC clock frequency @ 3.3V Vdd is 36MHz
	ulADCSystemClock = mainFetchSysClock();
	ulADCAPB1Clock = mainFetchAPB1Clock();
	ulADCAPB2PeriphClock = mainFetchAPB2PeriphClock();
	ulADCAPB2TimerClock =  mainFetchAPB2TimerClock();

/*
    Table of Bus Clock Frequencies
    _______________________________________________
	| SysClock                  |  72    |  180   |
	|___________________________|________|________|
	| AHB Clock (HCLK)          |  72    |  180   |
	| APB1 Clock (PCLK1)        |  36    |   45   |
	| APB2 Periph Clock (PCLK2) |  72    |   90   |
	| APB2 Timer Clock          |  72    |  180   |
	|___________________________|________|________|   MHz
*/
	// Set up the ADC Clock
	if (ulADCSystemClock == 72000000)
	{
		// ADC is from APB2PeriphClock @ 72MHz
		ADC->CCR &= ~ADC_CCR_ADCPRE_1;		// '00'=/2  = 36Mhz
		ADC->CCR &= ~ADC_CCR_ADCPRE_0;
	}
	else
	{	// System Clock is 180MHz
		// ADC is from APB2PeriphClock @ 90MHz
		ADC->CCR &= ~ADC_CCR_ADCPRE_1;		// '01'=/4  = 22.5Mhz
		ADC->CCR |=  ADC_CCR_ADCPRE_0;
	}
	//*** Note: the ADC Clock is slower for 180MHz system clock!
	// The ADC Clock value is common to all ADCs.

	// Enable the temperature sensor on Channel 1
	ADC->CCR |= ADC_CCR_TSVREFE;

	//******************************************************
	// ****** Set up ADC1_IN18, chip temperature sensor ****
	//*******************************************************

	// Channel selection (IN18 for temperature for  sequence 0)
	// Temperature sensor is connected to ADC1_IN18 for STM32F429xx micros.
	ADC1->SQR3 |= (ADC_SQR3_SQ1_1 | ADC_SQR3_SQ1_4);

	// Set sample times -- as slow as possible (480 cycles) - '111'
	ADC1->SMPR1 |= (ADC_SMPR1_SMP18_0 | ADC_SMPR1_SMP18_1 | ADC_SMPR1_SMP18_2);

	// Enable ADC1 interrupts upon 'conversion completed'
	ADC1->CR1 |= ADC_CR1_EOCIE;

	// Enable interrupt
	NVIC_EnableIRQ(ADC_IRQn);

	// Turn on ADC 1
	ADC1->CR2 |= ADC_CR2_ADON;

	// Trigger first conversion start
	ADC1->CR2 |= ADC_CR2_SWSTART;



	//****************************************************************
	// ************** Set up ADC3:IN4 (on PF6)  ***********************
	//     *****  This is for the ADC/DMA Challenge  *******
	// ****************************************************************

	// ******  GPIO configuration  *******
	// Enable the GPIO clock for port F
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOFEN;

	// Configure PF6 as an analogue input
	GPIOF->MODER |= (GPIO_MODER_MODER6_0 | GPIO_MODER_MODER6_1);		// mode='11'

	// ******  ADC3 configuration *****
	// Configure the ADC3 number of channels to convert.
	ADC3->SQR1 &= ~(ADC_SQR1_L_0 | ADC_SQR1_L_1 | ADC_SQR1_L_2 | ADC_SQR1_L_3);  // 0000 = first channel only

	// Configure which channel is to be read:  IN4.
	ADC3->SQR3 |= ADC_SQR3_SQ1_2;			// first channel is set to IN4

	// Set Sample Cycles to 15 for low impedance input from DAC on PA4,
	//   electrically coupled to ADC:IN4 on PF6.  Set to '001' = 15 cycles
	ADC3->SMPR2 &= ~(ADC_SMPR2_SMP4_2 | ADC_SMPR2_SMP4_1);
	ADC3->SMPR2 |=   ADC_SMPR2_SMP4_0;

	// Set ADC3 to trigger on Timer3 (at 30usec period)
	// select trigger: TIM3_TRGO = '1000'
	ADC3->CR2 |=   ADC_CR2_EXTSEL_3;
	ADC3->CR2 &= ~(ADC_CR2_EXTSEL_0 | ADC_CR2_EXTSEL_1 | ADC_CR2_EXTSEL_2);

	// Configure ADC3 resolution ('00'=12-bit
	ADC3->CR1 &= ~(ADC_CR1_RES_0 | ADC_CR1_RES_1);

	// Suppress EOC interrupt ('0'=no interrupt)
	ADC3->CR1 &= ~ADC_CR1_EOCIE;

	// Enable DMA  '1'
	ADC3->CR2 |= ADC_CR2_DMA;

	// Enable DM requests when DMA=1
	ADC3->CR2 |= ADC_CR2_DDS;

	// Turn on ADC3
	ADC3->CR2 |= ADC_CR2_ADON;

	// Reset the status enumeration variable
	ADCAcqStatus = eAcqNotAcquiring;

	//**********************************************************************
	//  ******  Set up Timer3 to 30usec period ******
	//**********************************************************************
	// Enable timer clock
	RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;

	// The TIM3 clock is set from required ADC sample time parameter,
	//   as set by command 'Set ADC Sample Time nnn' (uSec).
	ulTIM3Clock = (uint32_t) (1.0f / (ulADCSampleTimeMicroSec / (float)ONE_MILLION));	// 33.333kHz for 30uSec

	// Set the auto-reload
	ulADCAPB2PeriphClock = mainFetchAPB2PeriphClock();
	TIM3->ARR = (ulADCAPB2PeriphClock / ulTIM3Clock);		// @ SysClock 72MHz,  ARR=72MHz/33333Hz = 2160
															// @ SysClock 180MHz, ARR=90MHz/33333Hz = 2700
	// Enable TRGO event via master mode selection;
	//   trigger on TR3GO update event
	TIM3->CR2 |= TIM_CR2_MMS_1;

	// Enable Timer3
	TIM3->CR1 |= TIM_CR1_CEN;


	//**********************************************************************
	// ****  Set up the DMA; this is ADC3 peripheral-to-memory array ****
	//*********************************************************************
	// Enable clock for DMA2
	RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN;

	// Disable DMA2, Stream1 as we may be reloading
	DMA2_Stream1->CR &= ~DMA_SxCR_EN;
	while (DMA2_Stream1->CR & DMA_SxCR_EN);		// wait until completed

	// Clear all interrupt flags to ensure no misfire when enabling
	// (writing 1 clears the corresponding interrupt flag)
	DMA2->LIFCR |=   DMA_LIFCR_CTCIF1		// Stream transfer complete interrupt flag
			       | DMA_LIFCR_CHTIF1		// Stream transfer half compete interrupt flag
				   | DMA_LIFCR_CTEIF1		// Transfer error
				   | DMA_LIFCR_CDMEIF1		// Direct mode interrupt flag
				   | DMA_LIFCR_CFEIF1;		// FIFO error interrupt flag

	// Set data width MSIZE/PSIZE to be full-word (32-bits) value = '10'
	DMA2_Stream1->CR &= ~(DMA_SxCR_MSIZE_1 | DMA_SxCR_PSIZE_0);
	DMA2_Stream1->CR |=  (DMA_SxCR_MSIZE_0 | DMA_SxCR_PSIZE_1);

	//Configure memory increment
	DMA2_Stream1->CR |=  DMA_SxCR_MINC;		// Increment the destination (to array)
	DMA2_Stream1->CR &= ~DMA_SxCR_PINC;		// Do not increment source

	// Suppress Circular mode
	DMA2_Stream1->CR &= ~DMA_SxCR_CIRC;

	// Use Channel 2 = '010'
	DMA2_Stream1->CR &= ~(DMA_SxCR_CHSEL_0 | DMA_SxCR_CHSEL_2);
	DMA2_Stream1->CR |=   DMA_SxCR_CHSEL_1;

	// Set  the transfer direction '00'= peripheral-to-memory
	DMA2_Stream1->CR &= ~(DMA_SxCR_DIR_1 | DMA_SxCR_DIR_0);

	// Set source (ADC Peripheral) address
	DMA2_Stream1->PAR = (uint32_t) &ADC3->DR;

	// Set destination address to Amplitude array
	DMA2_Stream1->M0AR = (uint32_t) &sADCAllData.ulADCAmplitude;

	// Enable transfer complete interrupt - to trap overrun
	// added because Wenze used it
	DMA2_Stream1->CR |= DMA_SxCR_TCIE;
	NVIC_EnableIRQ(DMA2_Stream1_IRQn);

	// Enable DMA2, Stream1; this doesn't trigger anything
	DMA2_Stream1->CR |= DMA_SxCR_EN;
	while (!(DMA2_Stream1->CR & DMA_SxCR_EN));		// wait until completed

}		// ***********  End of ADCInit procedure ****************

/**************************************************************
 * Function:		DMA2_Stream1_IRQHandler()
 * Synopsis:		This is the IRQ handler routine for the interrupt
 * 					  configured to fire at the end of the stream
 * 					  of conversions i.e. after 1000 transfers
 * Arguments:		None
 * Retval:			None
 ********************************************************************/
void DMA2_Stream1_IRQHandler(void)
{
	// Simply 'ack' the interrupt and clear interrupt flag
	DMA2->LIFCR |= DMA_LIFCR_CTCIF1;
}

/**************************************************************
 * Function:		ADCIRQHandler()
 * Synopsis:		This is the IRQ handler routine for the interrupt
 * 					  configured to fire on each 'end of conversion'
 * 					  (EOC) interrupt.
 * 					It is used when reading the chip temperature via ADC1.
 * Note:	`	`	This procedure has been renamed for code style
 * 					   consistency from ADC_IRQHandler to ADCIRQHandler.
 * Arguments:		None
 * Retval:			None
 ********************************************************************/
void ADCIRQHandler(void)
{
	// Record the data
	// This also clears the EOC interrupt flag
	ulADCTemperatureOutput = ADC1->DR;

	// Set the flag to show that a new data reading is available
	bNewTemperatureDataReady = TRUE;

}		// *********   End of ADC EOC IRQ Handler procedure   ********

/*********************************************************************
 * Function:		ADCRun()
 * Synopsis:		This is the routine run each time from the main loop
 * 					Processing is skipped if there is nothing to do.
 * 					To help implement the Challenge of this Training
 * 					  Module, this program module has been split into
 * 					  two sub-modules.
 *
 * Arguments:		None.
 * Retval:			None
 **********************************************************************/

// Two sub-modules are:
//	 ADC1_IN18			Reads temperature sensor on ADC1:IN18 using interrupt.
//   ADC3_IN4_TO_ARRAY	Input from PA4/PF6 to ADC3:IN4.  Reads 1000 values
//						   at timed interval and stores in an array.

void ADCRun(void)
{

	// Initialisation is executed here rather than in the usual
	//   micro initialisation in main.c
	if (!bADCInitDone)
	{
		// Set up ADC1_IN18 for chip temperature and ADC3_IN4 for PF6
		// (electrically connected to DAC output on PA4)
		//ADCInit();   // this call is now in main.c micro initialisations

		// Set an initial value for fADC in middle of range
		fADC = 2048;

		bADCInitDone = TRUE;		// run once only
	}

//**** Routine ADC1_IN18 ****
	//***********************************************************************
	//  ****************** M4 Chip Temperature from ADC1:IN18 **************
	//***********************************************************************

	// This routine is executed on every call of ADCRun() from the main loop.
#define AVE_SLOPE		0.0025	// 2.5mV/decC;  from RM0090:6.3.22
#define VREF 			3.0		// ADC reference voltage
#define ADC_STEPS		4096	// 12-bit conversion
#define ADC_OFFSET		0.76	//
#define TREF			25.0	// temperature reference, degC
#define SMOOTH_PARAM	0.01

	// Update temperature from ADC1, channel IN18
	if (bNewTemperatureDataReady)
	{
		// Reset flag as no new data
		bNewTemperatureDataReady = FALSE;

		// Start new conversion in parallel wit this processing
		ADC1->CR2 |= ADC_CR2_SWSTART;

		// Calculate the new temperature from the last converted ADC1 value.
		fRawTemperature = ((((float)((VREF*(float)ulADCTemperatureOutput)
				/ (float)ADC_STEPS)-ADC_OFFSET) / AVE_SLOPE))+TREF;

		// smooth the result
		fFilteredTemperature +=
				(fRawTemperature - fFilteredTemperature) * SMOOTH_PARAM;
	}
	// The filtered temperature value can be displayed by the command
	//		'Get ADC Temperature'

//     **** Routine ADC3_IN4 ****
	//***********************************************************************
	//  ****************** DAC output on PF6 to ADC3_IN4 ********************
	//***********************************************************************

	// Code for this routine has been removed.  It is available in earlier commits.

// **** Routine ADC3_IN4_TO_ARRAY ****
//******************************************************************
// ***** ADC output to array under control of Command Handler  *****
// *********  This is the DMA transfer version   ******
//******************************************************************
	// This routine only runs if invoked via the command 'Set ADC Start'.
	// eAcqAcquiring is set in ADCStart via command 'set ADC Start'
	// Branch on value of ADCAcqStatus
	switch (ADCAcqStatus)
	{
		case eAcqAcquiring:

			// This section of code is only executed once.

			// Start the timing monitor (SysTick and test pin PA12)
			// Time the conversion (by SysTick and test pin)
			ullConversionTimeStamp = SysTickGetTimeStamp();
//			GPIOA->ODR |= GPIO_ODR_OD12;

			// Enable trigger on rising edge: '01'; this triggers the DMA transfer
			ADC3->CR2 &= ~ADC_CR2_EXTEN_1;
			ADC3->CR2 |=  ADC_CR2_EXTEN_0;

			ADCAcqStatus = eAcqTransferring;

			break;

		case eAcqTransferring:

			// This section of code is executed at least once, following 'eAcqAcquiring';
			//   it is only a  wait state until the DMA transfer is complete.
			// The DMA transfer is expected to take 30uSec/sample x 1000 samples = 30mSec.

			// Wait on completion of DMA transfer (1000) values
			if (! (ADC3->SR & ADC_SR_EOC))
			{
				ulADCTransferCount++;
				// ADCAcqStatus remains eADCAcqTransferring
				break;	// return to main loop to avoid blocking.
						// DMA transfer continues in parallel.
			}

			//Transfer is finished
			// All 1000 conversions complete at this point.

			// Disable ADC3 trigger, '00' - halts all further conversions/transfers
			ADC3->CR2 &= ~ADC_CR2_EXTEN_1;
			ADC3->CR2 &= ~ADC_CR2_EXTEN_0;


			// End conversion timing
			ullSysTickConversion = SysTickElapsedMicroseconds(ullConversionTimeStamp); // view with debug
			// Turn off test pin PA12 - all conversion complete
//			GPIOA->ODR &= ~GPIO_ODR_OD12;

			ADCAcqStatus = eAcqFinished;

			break;

		case eAcqFinished:
			// This code executes only when the DMA transfer is complete.
			// It performs post-DMA processing of the transferred data

			// Set up the cumulative elapsed times (assumed increment always 30uSec)
			// Also, perform data smoothing on Amplitude data
			// Note: index runs 1 .. 1000, but the final results are 0 .. 999
			// This ensures that command 'Get ADC Data' still works correctly.


			uint32_t ulADCPrevCumulativeElapsedTimeMicrosec = 0;
			for (int i=0; i<(ADC_ARRAY_SIZE); i++)			// 0..999
			{
				// Set Cumulative Elapsed Time
				sADCAllData.ulADCCumulativeElapsedTimeMicrosec[i] =
						ulADCPrevCumulativeElapsedTimeMicrosec + ulADCSampleTimeMicroSec;	// plus 30
				ulADCPrevCumulativeElapsedTimeMicrosec = sADCAllData.ulADCCumulativeElapsedTimeMicrosec[i];
			}

			// End the transfer process: reset and send a message
			ADCEnd();

			// Stop repeating this section
			ADCAcqStatus = eAcqNotAcquiring;

			break;

		case eAcqNotAcquiring:
			break;
	} // end of ADCAcqStatus switch
}
		// ********* End of ADCRun procedure  ********************

/********************************************************************
 * **************** the following are helper functions  *********
 *******************************************************************/

/*******************************************************************
 * Function:	ADCStart()
 * Synopsis:	A helper function.
 * 				This function, used in CommandHandler::cmdSetADCStart(),
 * 				  sets eAcqAcquiring to activate the ADCRun routine.
 * 				It also initialised several conditions for that routine.
 * Arguments:	None
 * Retval:		None
 *************************************************************************/
void ADCStart(void)
{
	// Clear the transfer count
	ulADCTransferCount = 0;
	// Clear output array (for testing)
	for (int i=0; i<ADC_ARRAY_SIZE; i++)
	{
		sADCAllData.ulADCAmplitude[i] = 0;
		sADCAllData.ulADCCumulativeElapsedTimeMicrosec[i] = 0;
	}
	// Set the number of data transfers. We do this here because the
	//    value is decremented to zero when transferring.
	DMA2_Stream1->CR &= ~DMA_SxCR_EN;					// Disable stream
	while (DMA2_Stream1->CR & DMA_SxCR_EN);				// wait  to complete

	DMA2_Stream1->NDTR = (uint32_t)(ADC_ARRAY_SIZE);	// Set number of transfers required

	DMA2_Stream1->CR |=  DMA_SxCR_EN;					// Re-enable stream
	while (!(DMA2_Stream1->CR & DMA_SxCR_EN));				// wait  to complete

	// Signal start acquisition of data
	ADCAcqStatus = eAcqAcquiring;


}

/*******************************************************************
 * Function:	ADCEnd()
 * Synopsis:	This function resets in case we run again
 * 				It is a local function, not an external helper.

 * Arguments:	None
 * Retval:		None
 *************************************************************************/
void ADCEnd(void)
{
	// Reset the index and counters in case we run again
	sADCAllData.ulADCArrayIndex = 0;

	// Check that previous UARTMessage has been fully processed.
	// Wait (and block) until it is
	while ( ! USARTTxRequestComplete());

	// Send a 'Done' message to the terminal.
#define DONE "ADC array generation complete\r\n"
	USARTRequestTx((char *)DONE, strlen(DONE));
	WFGStoreMessageWaitingFlag(TRUE);

}

/*******************************************************************
 * Function:	ADCStoreFilter()
 * Synopsis:	A helper function.
 * 				This function, used in CommandHandler::cmdSetADCFilter(),
 * 				  stores the ulADCAveraging value used in exponential
 * 				   smoothing of the ADC results.
 * Arguments:	ulFilterValue, the Filter averaging value
 * Retval:		None
 *************************************************************************/
void ADCStoreFilter(uint32_t ulADCFilterValue)
{
	// store the filter value in local static data
	ulADCAveraging = ulADCFilterValue;
}


/***************************************************************************
 * Function:	ADCStoreSampleTime()
 * Synopsis:	Store the passed-in Sample Time (in uS) and store
 * 				   it in ADC module static memory.
 * Arguments:	The Sample Time (in uS).
 * Retval:		None.
 ****************************************************************************/
void ADCStoreSampleTime(uint32_t ulSampleTime)
{
	ulADCSampleTimeMicroSec = ulSampleTime;
}

/*************************************************************************
 * Function:	ADCFetchStatus()
 * Synopsis:	Fetch the current status of ADC3 and return it to the caller.
 * 				Called from CommandHandler::cmdGetADCStatus(), which
 * 				   displays it.
 * Arguments:	None
 * Retval:	ADC Status; False = Sampling, TRUE = Finished.
 ****************************************************************************/
char ADCFetchStatus(void)
{
	// Current Status: N=not running, A=still sampling, F=finished, X=error.
	char cStatus;

	// Is the ASDC running?
	switch (ADCAcqStatus)
	{
		case eAcqNotAcquiring:
			cStatus = 'N';
			break;
		case eAcqAcquiring:
			cStatus = 'A';
		case eAcqFinished:
			cStatus = 'F';
			break;
		default:
			cStatus = 'X';
	}
	return cStatus;
}
/*************************************************************************
 * Function:	ADCFetchFilter()
 * Synopsis:	Return the ADC Averaging parameter to the caller.
 * Arguments:	None
 * Retval:		ulADCFilter
 ****************************************************************************/
uint32_t ADCFetchFilter(void)
{
	return ulADCAveraging;
}

/*************************************************************************
 * Function:	ADCFetchFetchChipTemp()s
 * Synopsis:	Fetch the current chip temperature and return it to the caller.
 * 				Called from CommandHandler::cmdGetADCTemperature(), which
 * 				   displays it.
 * Arguments:	None
 * Retval:		ADC M4 chip temperature
 ****************************************************************************/
float ADCFetchChipTemp(void)
{
	return fFilteredTemperature;
}

/*************************************************************************
 * Function:	ADCFetcheSAmpleCycles()
 * Synopsis:	Fetch the current sample time setting of ADC3 and return
 * 				   it to the caller.
 * 				Called from CommandHandler::cmdGetADCSampleCycles(), which
 * 				   displays it.
 * Arguments:	None
 * Retval:		ADC3 Sampling Time (in cycles)
 ****************************************************************************/
uint16_t ADCFetchSampleCycles(void)
{
	uint16_t u16SampleTimeBin;			// binary field in SMPR2
	// binary value to sample time translation table
	uint16_t u16LookupTable[8][2] = {{0,  3}, {1, 15}, {2, 28}, {3,  56},
									 {4, 84}, {5,112}, {6,144}, {7, 480}
									};

	// Retrieve the current Sampling Time (binary field) for ADC3
	u16SampleTimeBin = (ADC3->SMPR2 & ADC_SMPR2_SMP4_Msk);
	u16SampleTimeBin >>= 12;
	for (int i=0; i<8; i++)
	{
		if (u16LookupTable[i][0] == u16SampleTimeBin)
			return u16LookupTable[i][1];		// Corresponding number of cycles
	}
	return 0;		// Error: not in lookup table
}

/*************************************************************************
 * Function:	ADCFetchSAmpleTime()
 * Synopsis:	Fetch the current time between samples (in uS) and
 * 				   it to the caller.
 * 				Called from CommandHandler::cmdGetADCSampleTime(), which
 * 				   displays it.
 * Arguments:	None
 * Retval:		Sampling Time (in uS)
 ****************************************************************************/
uint32_t ADCFetchSampleTime(void)
{
	return ulADCSampleTimeMicroSec;
}


/*************************************************************************
 * Function:	ADCFetcheSArraySize()
 * Synopsis:	Fetch the size of the ADCResult array..
 * 				Called from CommandHandler::cmdGetADCSampleTime(), which
 * 				   displays it.
 * Arguments:	None
 * Retval:		size, (as uint16_t)
 ****************************************************************************/
uint32_t ADCFetchArraySize(void)
{
	return ADC_ARRAY_SIZE;
}

/*************************************************************************
 * Function:	ADCFetcheArrayItem()
 * Synopsis:	Fetch the two array elements for index i.

 * Arguments:	uint16_t i: the array index
 * 				uint16_t u16ElapsedTime: elapsed time (in uS) within sample
 * 				uint16_t u16SADCCount: ADCF output
 * Retval:		size, (as uint16_t)
 ****************************************************************************/
void ADCFetchArrayItem(int i, uint32_t *ulCumulativeElapsedTime, uint32_t *ulAmplitude)
{
	*ulCumulativeElapsedTime = sADCAllData.ulADCCumulativeElapsedTimeMicrosec[i];
	*ulAmplitude             = sADCAllData.ulADCAmplitude[i];

	return;
}


//  *****   End of ADC.c source module  ***************
