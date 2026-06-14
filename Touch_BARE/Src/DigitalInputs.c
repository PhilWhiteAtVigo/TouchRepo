/*************************************************************
 * File:		DigitalInputs.c
 * Synopsis:	Contains code for processing digital inputs (switch and button)
 * Author:		Phil White
 * Date:		11-Jan-2025
 *****************************************************************/

// Required header files
#include "stm32f429xx.h"
#include "GlobalDefs.h"
#include "SysTick.h"
#include "WaveformGenerator.h"
#include "DigitalInputs.h"
#include <string.h>

// Local-only definitions
// Counters for debugging
uint32_t NumTimesIRQCalled = 0;
uint32_t NumTimesInputSteadyState[3] = {0, 0, 0};
uint64_t ullNowTimeStamp;
uint64_t ullClickInterval;
uint64_t ullShortToShortInterval;
uint64_t ullDebounceInterval;
bool_t   bClickDone = FALSE;		// Flag to mark a detected click
									//    and prevent repetitive processing.

// Enumerations
// Enumeration of click types
typedef enum
	{
		eNoClick,			// cleared condition
		eShortClick,
		eLongClick,
	} eClickType_t;

// Enumeration of State Machine
typedef	enum
	{
		eNoClickState,
		eLongClickState,
		ePendingShortClickState,
		eShortClickState,
		eShortLongClickState,
		eDoubleClickState,
		eTwoShortClicksState
	}   eState_t;

	// Structure Types
// Structure to contain all the info we need for a particular digital input
typedef struct
{
	eDigitalInput		eDigitalInputIdentifier;		// The DI input enumeration, for clarity
	bool_t				bLiveState;						// The live input state (not debounced)
	bool_t				bSteadyState;					// The debounced stedy state of the input
	uint16_t			u16DebouncePeriodMillisec;		// A value of 0 = no debounce
	uint64_t			ullBounceTimeStamp;				// Records time stamp for the latest
														//    change of state
	bool_t				bActive;						// TRUE/FALSE indicating that this currently
														//    debouncing/changing state
	uint64_t			ullPrevRiseTimeStamp;			// Time stamp of the previous button activation
	uint64_t			ullRiseTimeStamp;					// Time stamp taken on rising edge
	uint64_t			ullFallTimeStamp;				// Time stamp taken on falling edge edge
	GPIO_TypeDef		*Port;							// GPIO port for input
	uint8_t				u8Pin;							// GPIO pn for input
} DigitalInputStruct_t;

// Global Variable References

// Local-only variable declarations
// Declare our local digital input array and populate with defaults.
// Note: all are defaulted to 'Active' to ensure that initial states are determined.
// Added Rise and Fall time stamps for code extension
DigitalInputStruct_t DigitalInputs[] =
{   // Enumeration          Live    Steady  Debounce   Bounce    Active  Prev   Rise   Fall  Port  Pin
    //     ID               State    State   Period     Time     flag    Rise   Time   Time
    //                                       (msec)     Stamp             TS    Stamp  Stamp
    {DIUserButton1,         FALSE,    FALSE,   10,        0,      TRUE,    0,     0,     0,  GPIOA,  0},
    {DIExampleOtherInput,   FALSE,    FALSE, 1000,        0,      TRUE,    0,     0,     0,  GPIOA,  0},
    {DIExampleAnotherInput, FALSE,    FALSE,    0,        0,      TRUE,    0,     0,     0,  GPIOA,  0}
};

// Variables to vary the waveform parameters on DIUserButton1
// Waveform Frequency list - converted to Period in microsecs in code
uint16_t u16FreqList[] = {200, 10, 20, 100};
uint8_t u8FreqMaxIndex = sizeof(u16FreqList) / sizeof(uint16_t);
uint8_t u8FreqIndex = 0;

// Waveform Types list
// Variables to vary the waveform Type, also the DutyX10 to match
eWaveformType eWTTypeList[] = {eWTSine, eWTSquare, eWTTriangle, eWTSawtoothUp, eWTSawtoothDown};
uint8_t u8TypeMaxIndex = sizeof(eWTTypeList) / sizeof(eWaveformType);
uint16_t u16DutyX10List[] = {500, 500, 500, 1000, 0};
uint8_t u8TypeIndex = 0;			// Use same index for Type andDutyX10

// Waveform Amplitude list
uint32_t ulAmpList[] = {1000, 750, 500, 250};		// % x 10
uint8_t u8AmpMaxIndex = sizeof(ulAmpList) / sizeof(uint32_t);
uint8_t u8AmpIndex = 0;

eClickType_t eClick;
eState_t eStatus = eNoClickState;

// Local-only macros
#define NUM_DIGITAL_INPUTS	sizeof(DigitalInputs) / sizeof(DigitalInputStruct_t)
#define HIGH	TRUE
#define LOW		FALSE
#define SHORT_CLICK_INTERVAL		(ONE_MILLION / 2)		// 500,000 microsecs = 0.5 sec
#define DOUBLE_CLICK_INTERVAL		(ONE_MILLION / 2)		// 500,000 microsecs = 0.5 sec
#define SINGLE_TIMEOUT_INTERVAL		(ONE_MILLION)			// 1,000,000 microseconds = 1.0sec

#define ButtonIRQHandler(x)		EXTI0_IRQHandler(x)			// to keep code style consistent
/***********************************************************************************
 * Function:	DIProcess()
 * Synopsis:	Scans all inputs and debounces each until a 'steady state' is established.
 * Arguments:	none
 * Retval:		none
 ***********************************************************************************/
void DIProcess(void)
{
	// Use pointer to save repeatedly indexing the structure array.
	DigitalInputStruct_t * pDigitalInput;
	int i;
//	bool_t bInputPortState;		// removed for EXTI0 version

		// Note: all changes on Pin PA0 (blue button) have already
		//   been processed by the EXTI0IRQHandler ISR at this point.

	// Loop through all digital inputs checking for debounce period expiry
	//   and saving the steady state once stabilised.
	for (i=0; i< NUM_DIGITAL_INPUTS; i++)
	{
		// for use later
		ullNowTimeStamp = SysTickGetTimeStamp();	// time now

		// Use a pointer to array item
		pDigitalInput = &DigitalInputs[i];

		// Is the current Input still changing?
		if (pDigitalInput->bActive)
		{
			// Yes, so continue checking until LiveState is stable

			// check if Debounce time has expired
			ullDebounceInterval = SysTickElapsedMicroseconds
							(pDigitalInput->ullBounceTimeStamp) / ONE_THOUSAND;
			if (ullDebounceInterval	>= pDigitalInput->u16DebouncePeriodMillisec)
			{
				// Debounce period has elapsed, we can /now copy the live
				//   value to our steady value.
				pDigitalInput->bSteadyState = pDigitalInput->bLiveState;

				// Count number of SteadyStates for demo
				NumTimesInputSteadyState[i]++;

				// Turn off Active flag since we are in a stable state for this input.
				pDigitalInput->bActive = FALSE;

				// Display Steady States via LEDs.
				// Note: Existing code modified not to use LEDs.

				//   Set Red LED to indicate state of 'DIUserButton1'
				//		(blue button with 10msec debounce).
				if (pDigitalInput->eDigitalInputIdentifier == DIUserButton1)
				{
					if (pDigitalInput->bSteadyState)
						GPIOG->ODR |= GPIO_ODR_OD14;	// Red LED 'on'
					else
						GPIOG->ODR &= ~GPIO_ODR_OD14;	// Red LED 'off'
				}
				// Set Green LED to indicate state of 'DIExampleOtherInput'
				//		(blue button with 1000msec debounce).
				if (pDigitalInput->eDigitalInputIdentifier == DIExampleOtherInput)
				{
					if (pDigitalInput->bSteadyState)
						GPIOG->ODR |= GPIO_ODR_OD13;	// Green LED 'on'
					else
						GPIOG->ODR &= ~GPIO_ODR_OD13;	// Green LED 'off'
				}
				// There is no display of the DIExampleAnotherInput input state
				// End of display processing

				// Was the change a rise or fall?  Record appropriate time stamp

				// Check for a rising edge
				if (pDigitalInput->bSteadyState == HIGH)
				{
					// Save old value and record new time stamp for rising edge
					pDigitalInput->ullPrevRiseTimeStamp = pDigitalInput->ullRiseTimeStamp;
					pDigitalInput->ullRiseTimeStamp = SysTickGetTimeStamp();
				}
				else
				{
					// Steady State is LOW
					// Input event is a falling edge, record a time stamp
					//  As this fall represents the end of a 'click' we
					//	also save the current rise time stamp as 'previous'.
					pDigitalInput->ullFallTimeStamp = SysTickGetTimeStamp();
				}
				// end of rise/fall checking

				// From here forward we are processing clicks, click states and click
				//   action processing.  Therefore, only the DIUserButton1 input is
				//   relevant as it is this input that we use to modify the Waveform
				//   parameters
				if (pDigitalInput->eDigitalInputIdentifier != DIUserButton1)
					continue;			// Not Button1, skip to next input

				// A 'click' is defined as a valid rising edge followed by a valid falling edge.
				// Do we have a pair of valid events in Rise:Fall sequence, for input 0 only?

				eClick = eNoClick;			// Initial click state

				if (			pDigitalInput->ullRiseTimeStamp > 0
											&&
								pDigitalInput->ullFallTimeStamp > 0
											&&
					pDigitalInput->ullFallTimeStamp > pDigitalInput->ullRiseTimeStamp)
				{
					// Yes, we have a 'click'.
					// Determine the type of click
					ullClickInterval =
							SysTickPeriodMicroseconds(pDigitalInput->ullRiseTimeStamp,
													  pDigitalInput->ullFallTimeStamp);
					if (ullClickInterval <= SHORT_CLICK_INTERVAL)
					{
						// It's a short click
						eClick = eShortClick;
					}
					else
					{
						// It's a long click
						eClick = eLongClick;
					}
				} 		// end of  click processing for DIUserButton1
				else
				{
					// No, We don't have a click
					eClick = eNoClick;
//					return;		// to main loop
					continue;
				}


			}
			else
			{
				// Debounce has not expired
				// skip to next input
				continue;
			}	// end of debounce testing.

		}	// end of Active/non-Active processing+

	}  // end of Input enumerations loop


	// At this point we have three possible Click condition:
	//				No Click		- This execution of DIProcess found no changed
	//				ShortClick		- There is a prior Rising Edge and we now
	//									 have a Falling Edge within SHORT_CLICK_INTERVAL
	//									 of the previous Rising Edge.
	//				Long Click		- There is a prior Rising Edge and we now
	//								     have a Falling Edge later than
	//									 SHORT_CLICK_INTERVAL of the previous Rising Edge.
	// We now use a  State Machine to determine click sequences and set the  Status of the SM
	//   according to the current click condition and current SM Status.
	// We then action the determines click sequence state.
	// We do this only for DIUserButton1.
	// Refer to the State Machine diagram for it's operation.
	pDigitalInput = &DigitalInputs[DIUserButton1];

		// We use the current click condition and current SM State.
	switch (eClick)			// switch on Click condition, as above.
	{
		case eNoClick:
			// Is there a pending short click that has timed out?
			if (eStatus == ePendingShortClickState)
			{
				uint64_t ullTimeOut = SysTickElapsedMicroseconds(pDigitalInput->ullFallTimeStamp);
				if (ullTimeOut > SINGLE_TIMEOUT_INTERVAL)
				{
					// Pending short click has times out.
					// Process it as a single short click.
					eStatus = eShortClickState;
				}
			}
			// Other states, do nothing.
			break;

		case eShortClick:
			// Process the current Short click
			if (eStatus == eNoClickState)
			{
				// We must hold this Short click and wait for what follows.
				eStatus = ePendingShortClickState;
				break;
			}
			if (eStatus == ePendingShortClickState)
			{
				// This is the second Short click in sequence.
				// Did it arrive in time to be a DoubleClick?
				ullShortToShortInterval =
						SysTickPeriodMicroseconds(pDigitalInput->ullPrevRiseTimeStamp,
												  pDigitalInput->ullRiseTimeStamp);
				if (ullShortToShortInterval <= DOUBLE_CLICK_INTERVAL)
				{
					// In time, it's a DoubleClick
					eStatus = eDoubleClickState;
				}
				else
				{
					// Out of time, it's two separate short clicks.
					eStatus = eTwoShortClicksState;
				}
			}
			// else - Still no click following the pending short click - wait.
			break;

		case eLongClick:
			// Is there a pending Short click?
			if (eStatus == ePendingShortClickState)
			{
				// The Long click terminates the pending Short click's wait
				eStatus = eShortLongClickState;
			}
			else
			{
				// It's a long click
				eStatus = eLongClickState;
			}
			break;

		default:
			// error, reset and continue
			eStatus = eNoClickState;
	}	// end 'click' switch.

	// We've processed the current click so reset ready for the next one.
	eClick = eNoClick;

	// We now have a valid state, so process the actions accordingly.
	switch (eStatus)
	{
		case eNoClickState:
			// do nothing
			break;

		case eShortClickState:
			DIProcessShortClick();
			eStatus = eNoClickState;
			break;

		case eLongClickState:
			DIProcessLongClick();
			eStatus = eNoClickState;
			eStatus = eNoClickState;
			break;

		case eShortLongClickState:
			DIProcessShortClick();
			DIProcessLongClick();
			eStatus = eNoClickState;
			break;

		case eDoubleClickState:
			DIProcessDoubleClick();
			eStatus = eNoClickState;
			eStatus = eNoClickState;
			eStatus = eNoClickState;
			break;

		case eTwoShortClicksState:
			DIProcessShortClick();
			DIProcessShortClick();
			eStatus = eNoClickState;
			break;

		case ePendingShortClickState:
			// pending short click - wait for next click
			// Status not altered
		default:
			// error, ignore

	}	// end of action switch; click is fully processed

	// reset Click recogniser
	eClick = eNoClick;

	// End of State Machine and Action processing

	return;			// to main loop

} //  *************** end of DIProcess() procedure ************


/**********************************************************************
 * Function:		ButtonIRQHandler() - renamed from EXTI0_IRQHandler
 * Synopsis:		Interrupt handler for the on-board blue button,
 * 					 - which is connected to GPIO pin PA0.
 * 					 The associated interrupt is EXTI0 for  both edges.
 * 					 Called asynchronously whenever a button is
 * 					   pressed or released.
 * 					This is a 'strong' function that takes loader precedence over
 * 					   the 'weak' function defined in the startup routine
 * Argument:		none
 * Retval:			none
 * ******************************************************************************/
uint32_t ulNumTimesIRQCalled = 0;

void ButtonIRQHandler(void)
{
	// Clear the interrupt Pending bit.
	// Here, we're only doing this for one specific input we've enabled
	//   but if there were several interrupts active on this port, use the EXTI0->PR
	//   register (Pending Register) to work out which particular interrupt to process.
	// So, in this instance, clear the Pending bit for the only interrupt we've
	//   enabled on EXTI0.
	EXTI->PR |= (1UL << DigitalInputs[0].u8Pin);

	// Store the state, Set as Active and save a time stamp for the change in state.
	// For this demo, we're going to write the new state to all our digital inputs.
	// Collect values
	DigitalInputStruct_t * pDigitalInput = &DigitalInputs[0];
	bool_t bNewLiveState = pDigitalInput->Port->IDR & (1UL << pDigitalInput->u8Pin);
	uint64_t ullTimeStamp = SysTickGetTimeStamp();

	// Populate digital inputs array
	for (int i=0; i<NUM_DIGITAL_INPUTS; i++)
	{
		pDigitalInput = &DigitalInputs[i];
		pDigitalInput->bLiveState = bNewLiveState;
		pDigitalInput->bActive = TRUE;
		pDigitalInput->ullBounceTimeStamp = ullTimeStamp;
	}
}
/******************************************************************
 * Function:	DIProcessLongPress()
 * Synopsis:	Sets waveform Type to next value is TypeList
 * Arguments:	none
 * Retval:		none
 * *****************************************************************/
void DIProcessLongClick(void)
{
	// Advance the TypeList index to next position.
	if (++u8TypeIndex >= u8TypeMaxIndex)
		u8TypeIndex = 0;

	// Collect update info.
	eWaveformType eWTType = eWTTypeList[u8TypeIndex];
	uint16_t u16DutyX10 = u16DutyX10List[u8TypeIndex];

	// Update the Waveform parameters.
	WaveformDescriptor_t DIWaveform;
	DIWaveform = WFGFetchWaveform();
	DIWaveform.eWaveType = eWTType;
	DIWaveform.usDutyX10 = u16DutyX10;
	WFGStoreWaveform(DIWaveform);
}

/******************************************************************
 * Function:	DIProcessShortClick()
 * Synopsis:	Sets waveform Freq to next value is FreqList by
 * 				   calculating and setting the equivalent Period.
 * Arguments:	none
 * Retval:		none
 * *****************************************************************/
void DIProcessShortClick(void)
{

	// Advance the TypeList index to next position.
	if (++u8FreqIndex >= u8FreqMaxIndex)
		u8FreqIndex = 0;

	// Collect data.
	uint16_t u16Freq = u16FreqList[u8FreqIndex];

	// Update Waveform parameters
	WaveformDescriptor_t DIWaveform;
	DIWaveform = WFGFetchWaveform();
	DIWaveform.ullPeriod = ONE_MILLION / u16Freq;  // microsecs
	WFGStoreWaveform(DIWaveform);
}

/******************************************************************
 * Function:	DIProcessDoubleClick()
 * Synopsis:	Sets waveform Amplitude to next value is AmpList
 * Arguments:	none
 * Retval:		none
 * *****************************************************************/
void DIProcessDoubleClick(void)
{
	// Advance AmpList index to next value;
	if (++u8AmpIndex >= u8AmpMaxIndex)
		u8AmpIndex = 0;

	// Collect data
	uint32_t u16AmpX10 = ulAmpList[u8AmpIndex];

	// Update Waveform parameters.
	WaveformDescriptor_t DIWaveform;
	DIWaveform = WFGFetchWaveform();
	DIWaveform.fAmplitudeX10 = u16AmpX10;
	WFGStoreWaveform(DIWaveform);
}

/******************************************************************
 * Function:	DIGetInput()
 * Synopsis:	Returns 'steady state' for enumerated input
 * Arguments:	none
 * Retval:		SteadyState; boolean (TRUE/FALSE)
 * *****************************************************************/

bool_t DIGetInput(eDigitalInput eInputRequired)
{
	bool_t bInputSteadyState = FALSE;

	// Safety - check that input value parameter is within bounds; return FALSE, if not.
	if (eInputRequired < NUM_DIGITAL_INPUTS)
	{
		bInputSteadyState = DigitalInputs[eInputRequired].bSteadyState;
	}
	return bInputSteadyState;
}	// ****** end of DIGetInput() procedure  *****




// ******************    end of DigitalInputs.c source code    ************

