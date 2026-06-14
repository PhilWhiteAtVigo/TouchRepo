/**************************************************************************
 * Project :		WaveformGeneratorMulti
 * File    :       	WaveformGenerator.c
 * Author  :       	Phil White
 * Created :		20-Nov-2023
 * Synopsis:       	This source module adds functionality needed for
 * 					   computing and interpolation in the
 * 					   Waveform Generator
 * 					   Jun 2024.  Various small features added to facilitate
 * 					   the Automation feature.
 **************************************************************************
 *	Further notes can go here
 *
 *
 *************************************************************************/

/********************************************
 * Required header files
	// Set up variables required for calculation of signal	*/
#include "GlobalDefs.h"
#include "stm32f429xx.h"
#include "main.h"
#include "SysTick.h"
#include "PWM.h"
#include "DAC.h"
#include "LED.h"
#include "WaveformGenerator.h"
#include "CommandHandler.h"
#include "USART.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

/*******************************************************************/
/* local-only definitions   */
#define MAX_OUT						100		// %-age
#define MIN_OUT						0
#define PI							M_PI

// define message strings
#define TIMER4_OUT_OF_BOUNDS	"Timer4 setting out-of-bounds, rejected\r\n"
#define AUTO_ON					"ACK\r\nAuto: on,  Freq=%3.1f SysClock=%ldMHz DMA Points=%d Max Period= %6.1f\r\n"
#define AUTO_OFF				"Auto: off,   waveform reset to initial defaults\r\n"
#define FREQ_TOO_BIG			"Frequency (%3.1f Hz) too big to generate\r\n"
/*****************************************************************************
*  Enumerations  */

///***************************************************************************
// * Local Function definitions

/**** Structure types  *****/
// structure type to hold Custom Data
typedef struct
{
	uint16_t u16NumPoints;
	uint16_t u16DataPoints[MAX_CUSTOM_DATA_LENGTH];		// 0-10,000 = 0-100%
} CustomWaveformData_t;




/********************************************************	// structure to hold decision table for max Period setting algorithm****************
 ***** Global Variable Declarations: declared here, used elsewhere via helper functions   ****/
	WaveformDescriptor_t CurrentWaveform;
	uint64_t ullSysClock = SYS_CLOCK_FREQ_72MHz;						// Current setting of System Clock (in MHz).
	uint64_t ullPeriod  = (uint64_t)((float)ONE_MILLION / 200.0);		// 200Hz, 5000usec
	uint64_t ullMaxPeriod = MAX_PERIOD_MANUALLY_OUTPUTTED_uSEC;			// 5000usec
	uint64_t ullPrevMaxPeriod = MAX_PERIOD_MANUALLY_OUTPUTTED_uSEC;
	uint16_t u16DMADataPointsProcessed;
	uint32_t ulSysClock;
	uint32_t ulPrevSysClock;
	uint16_t u16DMADataPoints;
	uint16_t u16PrevNumDMADataPoints;
	uint64_t ullTimeStamp;
	uint64_t  ullWaveStamp;
	float    fActualFreq;								// Actual requested frequency, not 'pseudo-DMA' frequency
	bool_t   bMessageWaiting = FALSE;					// Flag to skip WFG if a message is waiting
	char     zMsg[100];									// zts-string to hold sent messages.
	// control flags
	bool_t  bUnderDMAControl = FALSE;				// Indicates if DMA PPatterns created and DMA transfers occurring.
	bool_t  bCriticalParameterChanged = FALSE;		// Indicated that CommandHandler has changed a 'critical parameter'
	bool_t  bAuto = FALSE;							// Flag to indicate Auto mode
	bool_t  bAutoActioned = FALSE;					// FTT control for Auto processing
	bool_t  bWaveStampZeroNeeded = FALSE;			// Zero the SysTick Timer whenever a parameter changes
	bool_t  bFreqTooBig = FALSE;
	uint8_t bCreatePatternsDone = FALSE;			//Flag set when WFGCreatePatterns has finally completed
	uint8_t bDMAOK = FALSE;
	float fFreq;

/************************************************************************
 * Local Static Variable Declarations    ****/
	uint16_t u16DACOutputValues[MAX_CUSTOM_DATA_LENGTH];
	uint64_t ullPrevPeriod;

/********************************************************************
 * Module-only static variable declarations */
	CustomWaveformData_t CustomWaveform;
	float fWaveSignal;
	bool_t DMAOK;
	uint16_t u16NumDMADataPointsProcessed;		// Count of DMA data Points created so far
	uint64_t ullPreviousTimeStamp;				// last TimeStamp used in WFGCreatePatterns

/*********************************************************************************8
 * Local function prototypes      ******/


/*******************************************************************
 *  Function:	WFGInitialise(*WaveformGenerator)
 * Synopsis:	Called once from main to set up default 200Hz Sine wave
 * 				   of Amplitude 100% and no Offset.
 * Arguments:	None
 * retval:		None
 * ****************************************************************/
void WFGInitialise (WaveformDescriptor_t *Waveform)
{
	 Waveform->eWaveType  		= eWTSine;
	 Waveform->usDutyX10  		= 800;		// 0 to 1000 = 0 to 100.0%
	 // Rectangle: value is Duty Ratio
	 // Triangle: 0% = Sawtooth Down
	 //			100% = Sawtooth Up
	 //			 50% = Symmetrical Triangle
	 //			 any other vale = Asymmetrical Triangle
	 //	Sine :		not relevant
	 // Rectangle:  value is Duty Ratio
	 // Square :	always 500 (50%)
	 Waveform->fAmplitudeX10 	= 1000;		// 0 - 1000 = 0 to 100.0%
	 Waveform->fOffsetX1    	= 0;	// 0 - 100  = 0 to 100%"Auto off,  waveform reset",
	 Waveform->ullPeriod 		= 5000;		// 5 msec (=200Hz)			j++;

	 // Square is a special case of Rectangle
	 if (Waveform->eWaveType == eWTSquare)
	 {
		 Waveform->usDutyX10 	= 500;		// 50.0%
	 }

	 // note actual frequency
	 fActualFreq = 200.0;

	 // Initialise CommandHandler variables
//	 mainStoreSysClock((uint64_t)SYS_CLOCK_FREQ_72MHz);
	 DACStoreDMAPoints((uint16_t) NUM_DMA_DATA_POINTS);			// default 300
	 bAuto = FALSE;												// Auto flags 'off'
	 bAutoActioned = FALSE;
	 bCriticalParameterChanged = FALSE;
}

/*******************************************************************
 *  Function:	WFGUpdateOutputs()
 * Synopsis:	Called from within main loop to update DAC outputs.
 * 				This function determines the generation method
 * 				  (SW or DMA) nd processes accordingly.
 * 				  SW-method is processed here but DMA-method call
 * 				    further processing functions
 * Arguments:	None
 * retval:		None
 * ****************************************************************/
void WFGUpdateOutputs(void)
{
	// Timing for 'Essentials 2a'
//	GPIOA->ODR |= GPIO_ODR_OD8_Msk;		// set test pin PA8 high, start WFG timing

	// Skip this execution of WFGUpdateOutputs and allow on next loop cycle.
	// A helper function, WFGSetMessageWaiting, called from CommandHandler,
	//   sets this flag when parameters are changed.
	if (bMessageWaiting)
	{
		bMessageWaiting = FALSE;
//		GPIOA->ODR &= ~GPIO_ODR_OD8_Msk;		// set test pin PA8 low
		return;						// USARTProcess will display waiting message
	}


	// Set up our TimeStamps
	ullTimeStamp = SysTickGetTimeStamp();
	// ullWaveStamp starts at zero and is reset to zero (via WFGStoreZeroWaveStamp
	//	in CommandHandler) whenever the program is reset.

	// Save current value of MaxPeriod
	ullPrevPeriod = CurrentWaveform.ullPeriod;
	ullPrevMaxPeriod = ullMaxPeriod;

	// If in Auto mode, determine the parameters to be used; only once.
	// bAutoActioned is set to FALSE if a Critical parameter is changed
	//	to force a re-evaluation of the Auto settings.  This is performed
	//	in WFGStoreCriticalParameterChangedFlag
	if (bAuto && !bAutoActioned)
	{
		WFGDetermineOptimumParameters (CurrentWaveform.ullPeriod);
		bAutoActioned = TRUE;
	}


	// ================================================
	// Check if frequency permits manual outputting
	// This decides the generation method: S/W or DMA
	// ================================================

	if (CurrentWaveform.ullPeriod >= ullMaxPeriod)
	{
		// ==================================================
		// *****  Use the SW method of wave generation  *****
		// ========================bAutoActioned = TRUE;==========================
		// process it here

		// If we are switching from DMA method to SW method, the DAC
		//	settings must be changed.
		if (bCriticalParameterChanged)
		{
			// If output was being controlled by DMA, disable DMA transfers
			// Also, disable related timer and DMA settings
			DACTerminateDMATransfer();

			// Initialise DAC for non-DMA use
			DACInit();

			// Only do the above once, each time switching over from DMA
			bCriticalParameterChanged = FALSE;
		}

		// Update our timestamp
		ullTimeStamp = SysTickGetTimeStamp();
		while (ullTimeStamp > (ullWaveStamp + SysTickMicrosecondsToCounts(CurrentWaveform.ullPeriod)))
		{
			ullWaveStamp += SysTickMicrosecondsToCounts(CurrentWaveform.ullPeriod);
		}

		// Get signal level required for 'now'
		// fWaveSignal is in range 0 to 1000
		fWaveSignal = WFGComputeSignal(&CurrentWaveform, (ullTimeStamp - ullWaveStamp));

		// Set DAC output
		// Input multiplied by 10 to give range 0 to 10000
		DACSetOutputX100((uint32_t)(fWaveSignal * 10));		// 10000 = 100%

		// Set PWM output

		PWMSetDutyCycleX10((uint16_t)fWaveSignal);		   // 1000 = 100%

		// Unset control flags
		bUnderDMAControl = FALSE;
		bDMAOK = FALSE;

		// Set the Red LED Off
//		GPIOG->ODR &= ~(GPIO_ODR_OD14_Msk);		// Red off   // removed for DigitalInput testing

	}	// *** end of SW method of generation ***
	else
	{
		// ======================================================
		// ****  Use the DMA method of waveform generation  *****
		// ======================================================
		// Initially, and whenever 'critical parameters' changes, we
		//   must create DMA Patterns and initiate a DMA transfer.
		// The bUnderDMAControl flag is reset whenever a 'critical parameter'
		//   is altered by the CommandHandler.

		// Is there a Critical Parameter change outstanding?
		if (bCriticalParameterChanged)
		{
			// Yes, recalculation of the DMA Pattern is is required.
			DACTerminateDMATransfer();

			bCreatePatternsDone = FALSE;

			// Create the DMA patterns in small tranches (of 10);
			// Set up DMA data in a buffer.
			// The above two steps are repeated to generate all tranches.
			//	  By returning to the main parameters loop after each tranche
			//	  so that the wave generation does not hog the CPU.
			// Set up Timer4 (this can fail)
			// Set Timer4 to trigger DMA transfers from buffer to DAC.

			// Create the patterns in tranches
			WFGCreateDMAPatterns(&bDMAOK, &bCreatePatternsDone);

			// if the creation is incomplete, exit and return later
			if (!bCreatePatternsDone)
			{
				// Timing for 'Essentials 2a'
//				GPIOA->ODR &= ~GPIO_ODR_OD8_Msk;		// set test pin PA8 low, end WFG timing
				return;
			}

			// The pattern Creation was successfully and
			//	  Timer4 was within prescribed limits
			if (bDMAOK)
			{
				// Place a marker pulse in WFG timing after execution of WFGCreateDMAPaterns - debug
				// Mark as OK
				bUnderDMAControl = TRUE;

				// Critical Parameter processing complete
				bCriticalParameterChanged = FALSE;

				// Set Red LED 'on'
				GPIOG->ODR |= GPIO_ODR_OD14_Msk;

				// PWM must be switched off as we are in DMA mode
				PWMSetDutyCycleX10(0);
			}
			else
			{
				// The DMA creation failed.  Timer4 is out-of-bounds
				bUnderDMAControl = FALSE;

				// Restore previous parameter states
				ullMaxPeriod = ullPrevMaxPeriod;
				CurrentWaveform.ullPeriod = 5000;		//ullPrevPeriod;
				WFGSetInitialWaveform(CurrentWaveform);

				// Set Red LED 'off'
				GPIOG->ODR &= ~GPIO_ODR_OD14_Msk;

				// Reset - stop T4OOB message repeating
				bCreatePatternsDone = FALSE;

				// Inform the user of any failure
				if (bFreqTooBig)
				{
					// Send 'Frequency too big' message
					sprintf(zMsg, (char *)FREQ_TOO_BIG, fFreq);
					USARTRequestTx(zMsg, strlen(zMsg));
					bFreqTooBig = FALSE;
				}
				else
				{
					// Send 'Timer4 out-of-bounds' message
					USARTRequestTx((char *)TIMER4_OUT_OF_BOUNDS, strlen(TIMER4_OUT_OF_BOUNDS));
				}
				CommandFinished();
			}
		}		// ***** end of DMA generation: DMA -> DAC running *****

		// No, we are already under DMA control; patterns generated previously
		// Continue
	}		// **** end of DMA creation  ****


	// Timing for 'Essentials 2a'
//	GPIOA->ODR &= ~GPIO_ODR_OD8_Msk;		// test pin low, end WFG timing

}		// ******  end of WFGUpdateOutputs function   ******



/****************************************************************
 *  Function:	WFGSetInitialWaveform()
 * Synopsis:	This is a reduced version of WFGSetWavefoirm used
 * 				   only in startup
 * 				   Configure the current waveform to that requested.
 * 				Set up other data for waveform generation.
  * arguments:	WaveformDescriptor_t
 * retval:		none
 ******************************************************************/
void WFGSetInitialWaveform(WaveformDescriptor_t NewWave)
{
	// Copy the new waveform to our structure
	//				NewWave (Waveform) --> CurrentWaveform
	memcpy((void *) &CurrentWaveform, (void *) &NewWave, sizeof(WaveformDescriptor_t));
}

/****************************************************************
 *  Function:	WFGSetWaveform()
 *
 * Synopsis:	Only called for the DMA method.
 * 				Configure the current waveform to that requested.
 * 				Set up the DMA data for waveform generation.
  * arguments:	WaveformDescriptor_t
 * retval:		OK/not OK
 ******************************************************************/
void WFGSetWaveform(WaveformDescriptor_t NewWave)
{
	// Copy the new waveform to our structure
	memcpy((void *) &CurrentWaveform, (void *) &NewWave, sizeof(WaveformDescriptor_t));

	return;

}		// ******  end of WFGSetWaveform procedure

/*******************************************************************
 *  Function:	WFGCreateDMAPatterns()
 * Synopsis:	Create the required data patterns in memory.
 * 				Extrapolate between data points in
 * 				    with 'pseudo systicks' to achieve correct waveforms.
 * 				Attempt to set Timer4 (return FALSE on failure).
 * 				Start DMA in circular manner to output the required waveform.
 * 				Modified so that creation is in tranches (of size
 * 				DMA_POINTS_TO_PROCESS_)PER_PASS each) with a return to
 * 				the main loop between.  This mechanism avoids hogging
 * 				the main loop.
 * Arguments:	pointer to bDMAOK, pointer to bCreatePatternsDone
 * retval:		none
 * ****************************************************************/
void WFGCreateDMAPatterns(bool_t *bDMA_OK, bool_t *bPatternsDone)
{
	// **************************************************
	// ****   local 'auto' variables  *****
	uint64_t ullTimeStamp;
	uint32_t ulTickIncrement;


	// Extrapolate waveform to required number of points forbCreatePatternsDone = FALSE;

	//   DMA to DAC output.  To do this we emulate taking the waveformWFGFetchMaxPeriodOutputted
	//   computation through a pretend cycle at 1/1000 intervals:
	//   simulating Ticks rather than microsecond increments.

	WaveformDescriptor_t DMAWaveform = WFGGetWaveform();
	if (! *bPatternsDone)
	{
		fActualFreq = (float)ONE_MILLION / DMAWaveform.ullPeriod;
		ulPrevSysClock = ulSysClock;
		u16DMADataPoints = DACFetchDMAPoints();
		ullPrevPeriod = DMAWaveform.ullPeriod;
		ullPrevMaxPeriod = ullMaxPeriod;

		// Use the DMAWaveform to create a waveform in the DMA buffer
		//   using 'pseudo-ticks' and timestamp.
		// This allows us to use the WFGComputeSignal without modification
		DMAWaveform.ullPeriod = u16DMADataPoints * 1000;

		 ulTickIncrement = SysTickMicrosecondsToCounts(DMAWaveform.ullPeriod / u16DMADataPoints);

		int i = u16DMADataPointsProcessed;			// re-commence from last values
		ullTimeStamp = ullPreviousTimeStamp;

		while(TRUE)
		{
			// calculate the DMA Data Point value and store
			uint32_t ulCalc = (uint32_t)(WFGComputeSignal(&DMAWaveform, ullTimeStamp) * 10);
			u16DACOutputValues[i++] = DACGetOutputForDemand(ulCalc);
			ullTimeStamp += ulTickIncrement;


			// Is creation complete?
			if (i >= u16DMADataPoints)
			{
				// Yes, reset counters, set Done flag and return OK
				u16DMADataPointsProcessed = 0;
				ullPreviousTimeStamp =0;
				*bPatternsDone = TRUE;
				*bDMA_OK = TRUE;
				break;								// end of creation
			}
			else
			{
				// No, continue creation
				// Have we reached the end of this  tranche?.
				if (i % DMA_POINTS_TO_PROCESS_PER_PASS == 0)
				{
					// Yes, save context and set up for next tranche
					u16DMADataPointsProcessed = i;
					ullPreviousTimeStamp = ullTimeStamp;
					*bPatternsDone = FALSE;
					*bDMA_OK = FALSE;
					break;								// end of this tranche
				}
			//	else ...  // No, continue creation loop
			}
		}	// end of while loop
	}
	// is creation complete?
	if (*bPatternsDone)
	{
		// Yes, initiate the DMA transfer of Data to DAC output
		//	 in a circular mode (output our waveform).
		// Return success/failure
		*bDMA_OK = DACInitDMATransfer(u16DACOutputValues,		// Failure is caused by Timer4
								      u16DMADataPoints,			//   being out-of-bounds.
									  ullPrevPeriod);
		// Reset for when called again
		u16NumDMADataPointsProcessed = 0;
		ullPreviousTimeStamp = 0;
	}
	else
	{
		// Creation not complete: exit and come back again

	}

	// complete
	return;

}			// ******  end of WFGCreateDMAPatterns function  *****



/****************************************************************
 *  Function:	WFGGetWaveform()
 * Synopsis:	A helper function.
 * 				Returns copy of the current waveform
 * arguments:	None
 * retval:		WaveformDescriptor_t
 ******************************************************************/
WaveformDescriptor_t WFGGetWaveform(void)
{
	return CurrentWaveform;
}

/**************************************P************************
 *  Function	: InterpolationOverTime()
 * Synopsis		: Provides a linear interpolation function.
 * arguments	: Two points to interpolate between (X1,Y1) and (X2,Y2)
 * 					and the independent variable (X).
 * 					Xs, Ys and return value are float
 * retval		: The interpolated dependent value (Y)
 * ****************************************************************/
float InterpolateOverTime (uint64_t X1, float Y1,   // first point
							uint64_t X2, float Y2,   // second point
							uint64_t X  )   		// independent variableeWTSawtoothUp
{
	return Y1 + (X - X1) * ((Y2 - Y1) / (X2 - X1));
}


/*********************************************x*******************
 *  Function	: WaveformGeneratorComputeSignal()
 * Synopsis		: Calculates the a value on the chosen wave type
 * 					at the point in time given by the passed-in timestamp.
 * 					Used in both generation methods: in the SW-Method
 * 					using SysTick directly; in the DMA method using a 'pseudo SysTick'.
 * arguments	: A pointer to the WaveformDescriptor_t data structure,
 * 				  the current SysTick timestamp
 * retval		: The calculated value of the signal at the current point in time.
 * 				  The returned value is in the range 0 to 1000.
 * ****************************************************************/
float WFGComputeSignal (WaveformDescriptor_t *pWave, uint64_t ullTimeStamp  )
{
	float fResult = 0.0;
	float fCalc;			// temporary work variable
	uint64_t ullCalc;

	// Debug
//	debug_WaveStampCounts = ullTimeStamp;

	// Generate the relevant point on the relevant wave type
	switch (pWave->eWaveType)
	{
		case eWTSine:
			// Calculate the current angle as a proportion of the
			//   current SysTick in the wave interval
			// The angle is in radians.
			fCalc = pWave->fAmplitudeX10 / 2;		// 0 - 500
			fResult = fCalc + (fCalc * sin(InterpolateOverTime(0, 0, SysTickMicrosecondsToCounts(pWave->ullPeriod), 2 * PI, ullTimeStamp)));
			// fResult range 0 to fAmplitudeX10 (0 - 1000)
			break;

		case eWTSawtoothUp:
				// DutyX10 set to 1000 (100%), fall through to Triangle
		case eWTSawtoothDown:
				// DutyX10 set to 0, fall through to Triangle

		case eWTTriangle:
			// Treat as asymmetrical.
			// Calculate 'duty' proportion of 'period in uSec
			ullCalc = SysTickMicrosecondsToCounts((pWave->ullPeriod * pWave->usDutyX10) / 1000);

			// Interpolate between start and duty prop'n on 'up' part ...
			//    ... and between Duty and end on the 'down' part.
			if (ullTimeStamp < ullCalc)
			{

				fResult =
					InterpolateOverTime (0, 0, ullCalc, pWave->fAmplitudeX10, ullTimeStamp);
			}
			else
			{
				fResult = InterpolateOverTime (ullCalc, pWave->fAmplitudeX10, SysTickMicrosecondsToCounts(pWave->ullPeriod), 0, ullTimeStamp);
			 }
			// fResult range 0 to fAmplitudeX10 (0 - 1000)
			 break;

		case eWTSquare:
			// Is eWTRectangle with Duty set to 50%
			// fall through
		case eWTRectangle:
			// Set output to fAmplitudeX10 for all SysTick counts between Start
			//  and Duty counts, set to 0 otherwise.
			if (ullTimeStamp < SysTickMicrosecondsToCounts((pWave->ullPeriod * pWave->usDutyX10) / 1000))
				fResult = pWave->fAmplitudeX10;
			else
				fResult = 0;		// range 0 - 1000

			break;

		case eWTCustom:

			// Work out how far through the waveform as a fraction.
			fCalc = (float)ullTimeStamp / (float)SysTickMicrosecondsToCounts(pWave->ullPeriod);

			// Get closest value before timestamp
			uint16_t u16NearestElementBefore = fCalc * (CustomWaveform.u16NumPoints - 1);

			// Compute time per element (in usecexpecteds)
			float fTimePerElement = (float)pWave->ullPeriod / (CustomWaveform.u16NumPoints - 1);

			// Calculate new timestamp ticks between element-before and timestamp
			ullCalc = ullTimeStamp - SysTickMicrosecondsToCounts(u16NearestElementBefore * fTimePerElement);

			// Now compute that as a fraction of element time
			fCalc = (float)ullCalc / (float)SysTickMicrosecondsToCounts((uint64_t)fTimePerElement);

			// Trap 'at end' of data
			if (u16NearestElementBefore < (CustomWaveform.u16NumPoints - 1))
			{
				// Not end of data
				// Interpolate to derive value between relevant elements - fResult in range 0 to 10000
				fResult = InterpolateOverTime(0,    (float)CustomWaveform.u16DataPoints[u16NearestElementBefore],
											  1000, (float)CustomWaveform.u16DataPoints[u16NearestElementBefore + 1],
											  fCalc * (float)ONE_THOUSAND  );
			}

			else
			{
				// Last element value
				fResult = CustomWaveform.u16DataPoints[u16NearestElementBefore];
			}

			// Divide down by 10000 to give 0-1 and scale up to wave amplitude (0 - 1000)
			fResult = (fResult / 10000.0) * pWave->fAmplitudeX10;

			break;

		default:
			fResult = 0;
			break;
	}
	// return the calculation result (in range 0 - 1000)
	return fResult + (pWave->fOffsetX1 * 10.0);
}		// ******  end of WFGComputeSignal function *****

/*********************************************x*******************
 *  Function	: WaveformGeneratorClearCustomData()
 * Synopsis		: Clear custom waveform data ready for reloading
 * arguments	: None
 * retval		: None
 * ****************************************************************/
void WFGClearCustomData (void)
{
	// Set custom Waveform data count to zero
	CustomWaveform.u16NumPoints = 0;

	// Clear out DMA data if currently in use
	if ((CurrentWaveform.eWaveType == eWTCustom)
			&&
		(CurrentWaveform.ullPeriod > ullMaxPeriod))
	{
		// Data has to be processed for use with DMA
		// CreateDMAPattern(
;		//All zeros in this instanceeWTSawtoothUp
	}
}

/****************************************************************
 *  Function	: WaveformGeneratorAddCustomData()
 * Synopsis		: Clear custom waveform data ready for reloading
 * arguments	: uint16_t *   pointer to data,
 * 				  uint16_t number of data points
 * retval		: uint8_t TRUE=success, otherwise failed
 * *****************************************************************/
uint8_t WFGAddCustomData (uint16_t *pCustomData, uint16_t u16NumData)
{
	uint8_t bDataUpdated = FALSE;
	// Safety check - is it within data bounds
	if (u16NumData <= (MAX_CUSTOM_DATA_LENGTH - CustomWaveform.u16NumPoints))
	{
		// Within bounds; copy the data across ...
		memcpy((void *)&CustomWaveform.u16DataPoints[CustomWaveform.u16NumPoints],
			   (void *)pCustomData,
			   u16NumData * 2);			// Note: *2 because copy uint8_t to uint16_t
		CustomWaveform.u16NumPoints += u16NumData;
		bDataUpdated = TRUE;

		// Do any further processing depending on frequency
		if ((CurrentWaveform.eWaveType == eWTCustom)
				&&
			(CurrentWaveform.ullPeriod > ullMaxPeriod))
		{
			// Data has to be processed for use with DMA
			// CreateDMAPattern();
		}
	}
	// else - will naturally return FALSE indicating unable to add data
	return bDataUpdated;

}		// End of WFGAddCustomData function


/****************************************************************************
 *
 * 		*****  helper function, declared here, used elsewh   *****
 */
/*****************************************************************************
 * Function	:	WFGFetchFreq()
 * Synopsis	:	Helper function: fetches the currently set Freq value, in Hz
 * Args	|:	none
 * retval	:	current Freq, in Hz
 ****************************************************************************/
float WFGFetchFreq(void)
{

	return (float)ONE_MILLION / CurrentWaveform.ullPeriod;
}
/*****************************************************************
 * Function:	WFGFetchMaxPeriod
 * Synopsis:	A helper function to retrieve the Waveform Period
 * 				   maximum manually outputted period, in microsecs.
 * Args:		none
 * return:		the maximum period value, in microsecs.
 * ***************************************************************/
uint64_t WFGFetchMaxPeriod(void)
{
	return ullMaxPeriod;
}

/*****************************************************************
 * Function:	WFGStoreMaxPeriod()
 * Synopsis:	A helper function to alter the
 * 					ullMaxPeriodOutputted variable;  That variable
 * 				    was initialised to the defined constant
 * 				    MAX_PERIOD_MANUALLY_OUTPUTTED_uSEC (in microsecs).
 * 				   Default value is 5000usec but is also user specified.
 * Args:		new value, in usec
 * return:		none
 * ***************************************************************/
void WFGStoreMaxPeriod(uint32_t NewMaxPeriod)
{
	ullMaxPeriod = (uint64_t) NewMaxPeriod;

}

/****************************************************************
 * Function:	WFGDetermineOptimumParameters()
 * Synopsis:	Main algorithm of the Auto feature.
 * 				Determine the optimum MaxPeriodOutputted
 * 				   by looking up the Decision Table for the
 * 				   first match corresponding to given
 * 				   TypeGroup, DMAPoints and compatible Freq.
 * 				   This yields a result  with the least SysClock
 * 				   frequency and the most DMA points satisfying
 * 				   those parameters.
 * Args:		Frequency for which the optimum parameters are required
 * retval:		Success/Failuere of parameter determination
 ******************************************************************/

bool_t WFGDetermineOptimumParameters (uint64_t ullPeriod)
{
	//*****  Decision Table structure  *****
	struct DecisionTable_t
	{
		uint32_t	SysClockFreqMHz;
		uint16_t	u16DMAPoints;
		float		fDMAMinFreq;
		float		fDMAMaxFreq;
		uint32_t	ulMaxPeriod;
	} DecisionTable [] =
			{
				{72,  300,   0.0,     3.6,    5000},	// force SW method
				{72,  300,   3.7,  1855.0,  270000},
				{180, 300,   9.2,  4650.0,  108000},
				{180, 200,  13.8,   6900.0,  72000},
				{180, 100,  27.5,  13880.0,  36000},
				{180,  50,  55.0,  27750.0,  18000},
				{180,  25, 109.7,  55555.6,  10000},
			 };

	uint16_t u16NumTableEntries = sizeof(DecisionTable) / sizeof(DecisionTable[0]);
	//  local 'auto' variables *****************8
	int	dt;			// Local index variable
	char zMsg[COMMAND_RESPONSE_MAX_LENGTH];

	// Convert Period to Frequency
	fFreq = (float)ONE_MILLION / (float)ullPeriod;

	// Fetch current parameter values
	ulPrevSysClock = mainFetchSysClock();

	// Search the DecisionTable for an entry corresponding to the
	//	   Freq between minDMAFreq and maxDMAFreq.
	//	We stop on the first match as this yields the result
	//	    with the minimum SysClock frequency and the maximum DMA points
	//      consistent with the requested frequency.
	// The frequency limits have been set empirically.
	// The first line of the Decision Table selects parameters that will
	//		force use of the SW method when Freq is low (below 3.9Hz).
	// An error is thrown if there is no match in the table: "the specified
	//      frequency is too high for the capability of the Generator".

	for (dt=0; dt <= u16NumTableEntries; dt++)
	{
		if ((fFreq >= DecisionTable[dt].fDMAMinFreq)			// fFreq between low ...
								&&
			(fFreq <= DecisionTable[dt].fDMAMaxFreq)			// ...  and high DMA limits
		   )
		{
			// found first match:
			// We only change SysClock, DMA Points and MaxPeriod.
			ulSysClock = DecisionTable[dt].SysClockFreqMHz * ONE_MILLION;
			mainStoreSysClock(ulSysClock);
			// Adjust for any change of SysClock
			if (ulSysClock != ulPrevSysClock)
			{
				InitialiseExternalClock();
				SysTickInit();
				ullWaveStamp = 0;
				LEDStoreTimeStamp(0);
				USARTInit(BAUD_RATE_DEFAULT_2M);
				PWMInit(PWM_PRF);
			}
			DACStoreDMAPoints(DecisionTable[dt].u16DMAPoints);
			ullMaxPeriod = DecisionTable[dt].ulMaxPeriod;
			sprintf(zMsg, (char *)AUTO_ON, fFreq,
											ulSysClock,
											DecisionTable[dt].u16DMAPoints,
											(float)ullMaxPeriod   );
			USARTRequestTx(zMsg, strlen(zMsg));
			CommandFinished();
			return TRUE;						// end search
		}
	}
	// No Match against Decision Table
	// Set flag to send error message
	bFreqTooBig = TRUE;

	// All parameters are unchanged
	return FALSE;

}	// *****************  end of WFGDetermineOptimumParameters function  *******

/*********************************************************************************************
 * Function:	WFGGetYType
 * Synopsis:	A Helper function, called from CommandHandler, that returns
 * 				   the Type of the current Waveform.
 * Args:		none
 * retval:		pointer to CurrentWaveform Type name
 ********************************************************************************************/
char *   WFGGetType(void)
{
	// Extract with current Waveform Type
		WaveformDescriptor_t Waveform = WFGGetWaveform();

		switch (Waveform.eWaveType)
		{
		case eWTSine:
			return (char *) "Sine";
			break;
		case eWTSquare:
			return (char *) "Square";
			break;
		case eWTSawtoothUp:
			return (char *) "SawtoothUp";
			break;
		case eWTSawtoothDown:
			return (char *) "SawtoothDown";
			break;
		case eWTTriangle:
			return (char *) "Triangle";
			break;
		case eWTRectangle:
			return (char *) "Rectangle";
			break;
		case eWTCustom:
			return (char *) "Custom";
			break;
		default:
			return (char *) "Sine";   // error, return default value
		}

}		// ****** end of WFGGetType function. ******


/*********************************************************************************************
 * Function:	WFGFetchWaveform
 * Synopsis:	A Helper function, called from CommandHandler, that returns
 * 				   current Waveform structure.
 * Args:		none
 * retval:		pointer to CurrentWaveform structure
 ********************************************************************************************/
WaveformDescriptor_t
         WFGFetchWaveform(void)
{
	return CurrentWaveform;
}

/*********************************************************************************************
 * Function:	WFGStoreWaveform
 * Synopsis:	A Helper function, called from CommandHandler, that saves the current
 * 				  Waveform structure.
 * Args:		current Waveform structure
 * retval:		none
 ********************************************************************************************/
void     WFGStoreWaveform(WaveformDescriptor_t NewWaveform)
{
//	eWaveformType Type = NewWaveform.eWaveType;
//	float Freq = ONE_MILLION / (float)NewWaveform.ullPeriod;
//	float Amp = NewWaveform.fAmplitudeX10 / 10.0;
	__NOP();
	memcpy((void *) &CurrentWaveform, (void *) &NewWaveform, sizeof(WaveformDescriptor_t));
}

/*********************************************************************************************
 * Function:	WFGFetchAuto
 * Synopsis:	A Helper function, called from CommandHadler, that fetches the current value
 * 				   of the bAuto flag, stored here.
 * Args:		none
 * retval:		current value of bAuto
 ********************************************************************************************/
bool_t   WFGFetchAuto(void)
{
	return bAuto;
}

/*********************************************************************************************
 * Function:	WFGStoreAuto
 * Synopsis:	A Helper function, called from CommandHandler, that sets the
 * 				 bAuto flag to the given value.  Stored in this module.
 * Args:		Auto flag
 * retval:		none
 ********************************************************************************************/
void     WFGStoreAuto(bool_t bNewAuto)
{
	bAuto = bNewAuto;
}

/*********************************************************************************************
 * Function:	WFGFetchCriticalParameterFlag
 * Synopsis:	A Helper function, called from CommandHadler, that fetches the current value
 * 				   of the bAuto flag, stored here.
 * Args:		none
 * retval:		current value of bAuto
 ********************************************************************************************/
bool_t   WFGFetchCriticalParameterFlag(void)
{
	return bCriticalParameterChanged;
}

/*********************************************************************************************
 * Function:	WFGStoreCriticalParameterFlag
 * Synopsis:	A Helper function, called from CommandHandler, that sets the
 * 				 bAuto flag the given value.  Stored in this module.
 * Args:		Auto flag
 * retval:		none
 ********************************************************************************************/
void     WFGStoreCriticalParameterFlag(bool_t bNewCriticalParameterChanged)
{
	bCriticalParameterChanged = bNewCriticalParameterChanged;

	// Force a re-evaluation of the DMA/Auto states, if a critical
	//	parameter has changed
	if (bNewCriticalParameterChanged == TRUE)
		bAutoActioned = FALSE;
}


/*********************************************************************************************
 * Function:	WFGStoreUnderDMAControlFlag
 * Synopsis:	A Helper function, called from CommandHandler, that sets/unsets the
 * 				 bUnderDMAConbtrol flag.
 * 				This flag, when set, forces the wFG module to re-evaluate the DMA values.
 * Args:		set/unset
 * retval:		none
 ********************************************************************************************/
void     WFGStoreUnderDMAControlFlag(bool_t bState)
{
	bUnderDMAControl = bState;
}

/*********************************************************************************************
 * Function:	WFGStoreMessageWaitingFlag
 * Synopsis:	A Helper function, called from CommandHandler, that sets/unsets the
 * 				 bMessageWaiting flag.
 * 				This flag, when set, causes WFGUpdateOutputs to skip this loop cycle.
 * 				This ensures that any pending CommandHandler message is output
 * 				(by USARTProcess()), thus avoiding any clash if WFGUpdateOutpits
 * 				need to issue a message.
 * Args:		TRUE=set/FALSE=unset
 * retval:		none
 ********************************************************************************************/
void     WFGStoreMessageWaitingFlag(bool_t bState)
{
	bMessageWaiting = bState;
}

/**************************************************************************************
 * Function	:WFGStorAutoActionedFlag
 * Synopsis : This is a helper function.
 * 			  Set the bAutoActioned flag on or off.
 * 			  The flag is declared and used here in WFG but is
 * 			     set from CommandHandler.
 * Args		: TRUE = on, FALSE = off.
 * retval	: None
 *****************************************************************************************/
void WFGStoreAutoActionedFlag (bool_t bNewFlag)
{
	bAutoActioned = bNewFlag;
}

/**************************************************************************************
 * Function	:WFGSDetWaveStampToZero
 * Synopsis : This is a helper function.
 * 			  Set the ullWaveStamp value to zero after changing SysClock frequency.
 * 			  Set from CommandHandler.
 * Args		: none
 * retval	: None
 *****************************************************************************************/
void WFGSetWaveStampToZero (void)
{
	ullWaveStamp = 0;
}

			// ******  end of WaveformGenerator.c module   ******
