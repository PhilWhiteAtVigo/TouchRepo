/**************************************************************************
 * Project :		WaveformGeneratorMulti
 * File    :       	CommandHandler.c
 * Author  :       	Phil White
 * Created :		22-Feb-2024
 * Synopsis:       	This source module adds functionality needed for
 * 					   the external command handler.
 * 					 Modified to switch over to a 'DMA mode' that pre-calculates
 * 					   the data values and stores them in an array, uses DMA to
 * 					   transfer the pre-calculated values using Timer4 to trigger
 * 					   the data transfer at the correct rate or the required Frequency.
 * 					Extra commands added: 'Set Type SawtoothUp' and 'Set Type SawtoothDown';
 * 					   actually is Set Type Triangle' with Duty set either 0% or 100%.
 * 					Modified to introduce range and decimal checks on entered values.
 * 					Modified to add Set/Get for NUM_DMA_DATA_POINTS (default 300)
 * 					Modified to add Set/Get for Max Period Manually Outputted (default 5000 uSec)
 * 					Modified to Get/Set SysClock frequency
 * 					Modified to Get/Set Auto algorithm on/off
 * 					Modified to Add Get for Timer4 settings (not a requirement; a debug tool).
 * 					Modified to Get Settings - a display of the main internal parameters
 * 										(not a requirement; a debug tool).
 * 			In ADC module, added functionality:
 * 					Set ADC Filter
 * 					Set ADC Sample Time
 * 					Set ADC Start
 * 					Get ADC Temperature
 * 					Get ADC Status
 * 					Get ADC Single Reading
 * 					Get ADC Sample Time
 * 					Get ADC Data
 *
 **************************************************************************
 *	Further notes can go here
 *
 *
 *************************************************************************/

/********************************************
 * Required header files  ****/
#include <stdio.h>
#include <ctype.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#include "GlobalDefs.h"
#include "stm32f429xx.h"
#include "main.h"
#include "SysTick.h"
#include "PWM.h"
#include "ADC.h"
#include "DAC.h"
#include "LED.h"
#include "USART.h"
#include "WaveformGenerator.h"
#include "CommandHandler.h"
#include "ADC.h"

//*****   external functions used here   *****
void InitialiseExternalClock(void);

/****************************************************************************
 * local-only definitions            **/
#define UNKNOWN_COMMAND_RESPONSE			"Unknown command?\r\n"
#define COMMAND_ACTIONED_RESPONSE			"ACK\r\n"
#define COMMAND_ACTIONED_WITH_RMDR_RESPONSE	"ACK\r\nRemember to also Set Duty for this waveform\r\n"
#define MALFORMED_COMMAND_RESPONSE			"CMD Error\r\n"
#define COMMAND_NOT_IMPLEMENTED_YET			"NACK\r\n"
#define WRONG_DECIMAL_RESPONSE 				"Too many decimal places.\r\n"
#define OUT_OF_RANGE_RESPONSE  				"Value out-of-range\r\n"
#define AUTO_ERROR_RESPONSE  				"Auto error: should be 'on' or 'off'\r\n"
#define AUTO_OFF_RESPONSE					"ACK\r\nAuto: off\r\n"
#define FREQ_TOO_BIG						"Frequency (%3.1f Hz) too big to generate\r\n"
#define AUTO_PROHIBIT_RESPONSE				"This command is not valid when in 'Auto' mode.\r\n"
#define ADC_RESULTS_LENGTH					60
/****************************************************************************
 * ****		enumerations			****/

/******************************************************************************8
 * *    Module-wide variable declarations     */
//WaveformDescriptor_t Waveform;
char zMessage[128];

/******************************************************************************
 * ****		structure types		*/
typedef struct
{
	const char *zUniqueIdentifier;		// How to identify Command uniquely
	const char *zHelpText;				// What to output as 'Help' for Command
	bool_t      bShowInHelp;			// Flag for whether this Command should be
										//   included in the 'Help' output
	void (*FuncPtr)(char *);			// Function pointer to command handling function.
} CommandFormat_t;


/************************************************************************************
 * ******			global variable references		****/

/**********************************************************************************
 *****			local-only function prototypes		*****/
// **** procedures for managing parameter  ****
 void RunCommand(RxData_t RxData);
 /// **** Set parameter values from user entry  *****
 void cmdSetType(char *pData);
 void cmdSetFreq(char *pData);
 void cmdSetPeriod(char *pData);
 void cmdSetDuty(char *pData);
 void cmdSetAmp(char *pData);
 void cmdSetOffset(char *pData);
 void cmdSetPWM(char *pData);
 void cmdSetCustomClear(char *pData);
 void cmdSetCustomAdd(char *pData);
 void cmdSaveCustom(char *pData);
 void cmdSetNumDMAPoints(char *pData);
 void cmdSetMaxPeriodOutputtedMicrosecs(char *pData);
 void cmdSetSysClock(char *pData);
 void cmdSetAuto(char *pData);
 // added for ADC Module
 void cmdSetADCFilter(char *pData);
 void cmdSetADCSampleCycles(char *pData);
 void cmdSetADCSampleTime(char *pData);
 void cmdSetADCStart(char *pData);
// ***** Get and display Parameter values  *****
 void cmdGetType(char *pData);
 void cmdGetFreq(char *pData);
 void cmdGetPeriod(char *pData);
 void cmdGetDuty(char *pData);
 void cmdGetAmp(char *pData);
 void cmdGetOffset(char *pData);
 void cmdGetPWM(char *pData);
 void cmdGetTIM4Ticks(char *pData);
 void cmdGetMaxPeriodOutputtedMicrosecs(char *pData);
 void cmdGetSettings(char *pData);
 void cmdGetNumDMAPoints(char *pData);
 void cmdGetSysClock(char *pData);
 void cmdGetAuto(char *pData);
 void cmdHelp(char *pData);
 void cmdHandleUnknownCommand(char *pData);
 void cmdCommandInvalidForAuto (void);
 // added for ADC Module
 void cmdGetADCTemperature(char *pData);
 void cmdGetADCFilter(char *oData);
 void cmdGetADCStatus(char *pData);
 void cmdGetADCSingleReading(char *pData);
 void cmdGetADCSampleCycles(char *pData);
 void cmdGetADCSampleTime(char *pData);
 void cmdGetADCData(char *pData);

/***************************************************************************************
*		local-only variables				  */

// Table of commands with associated help messages and executable functions
 // Help string cannot exceed COMMAND_RESPONSE_MAX_LENGTH in length or buffer overflow will occur.
 // 'Set' values depending on the nature of the object but are mainly entered as decimal percentage
 //    values in the range 0 to 100%

 // Declare a structure containing command data.
CommandFormat_t CommandTable[] =
 	 {
		 // Specific 'Set' command handlers.
		 {"Set Type",		"Set Type xxx: Set Waveform Type (xxx = 'Sine', 'Rectangle', 'Square', 'Triangle' or 'Custom')\r\n",	TRUE, cmdSetType},
		 {"Set Freq",   	"Set Freq nnn.nn: Set output frequency in Hz (decimal number)\r\n",										TRUE, cmdSetFreq},
		 {"Set Period",		"Set Period nn.nnn: Set output period (in micro-seconds) (decimal number)\r\n",							TRUE, cmdSetPeriod},
		 {"Set Duty",		"Set Duty (x10) nnn.n: Set duty cycle used in some waveforms, (0-100% = 0-1000)\r\n",					TRUE, cmdSetDuty},
		 {"Set Amp",		"Set Amp (x10) nnnn: Set output amplitude (decimal (0-100% = 0-1000)\r\n",								TRUE, cmdSetAmp},
		 {"Set Offset",		"Set Offset (x1) nnn: Set output offset (0-100% = 0-100)\r\n",											TRUE, cmdSetOffset},
		 {"Set PWM",		"Set PWM nnnnnn: Set PWM base repetition frequency (Hz) \r\n",											TRUE, cmdSetPWM},
		 {"Set DMA Points",  "Set DMA Points: set the number of DMA Data Points\r\n",												TRUE, cmdSetNumDMAPoints},
		 {"Set Max Period",	"Set Max Period nnnnn: Set the Max Period Manually Outputted in Microseconds\r\n",						TRUE, cmdSetMaxPeriodOutputtedMicrosecs},
		 {"Set Auto",		"Set Auto: Set automatic setting of MaxPeriodOutputted 'on' or 'off'\r\n",								TRUE,  cmdSetAuto},
		 {"Set SysClock",	"Set SysClock: Set the System Clock to either 72MHz or 180MHz\r\n",										TRUE, cmdSetSysClock},
		 {"Set ADC Filter",	"Set ADC Filter: Set the number of samples to average\r\n",												TRUE, cmdSetADCFilter},
		 {"Set ADC Sample Time", "Set ADC Sample Time: Set the number of micro-secondss between samples\r\n",						TRUE, cmdSetADCSampleTime},
		 {"Set ADC Sample Cycles", "Set ADC Sample Cyclews: Set the number of micro-secondss between samples\r\n",					TRUE, cmdSetADCSampleCycles},
		 {"Set ADC Start",	"Set ADC Start: Start the ADC sampler\r\n",																TRUE, cmdSetADCStart},

		 // Specific 'Get' commandscmdSetType
		 {"Get Type",		"Get Type: get current waveform type\r\n",																TRUE, cmdGetType},
		 {"Get Freq",		"Get Freq: get the current waveform frequency in Hz\r\n",												TRUE, cmdGetFreq},
		 {"Get Period",		"Get Period: get the current waveform period in microseconds\r\n",										TRUE, cmdGetPeriod},
		 {"Get Duty",		"Get Duty (x10): get the Duty Cycle value used in 'Triangle' and 'Rectangle' (0-100% = 0-1000)\r\n",	TRUE, cmdGetDuty},
		 {"Get Amp",		"Get Amp (x10): get the current waveform amplitude (0-100% = 0-1000)\r\n",								TRUE, cmdGetAmp},
		 {"Get Offset",		"Get Offset (x1): get the current waveform offset (0-100% = 0-100)\r\n",								TRUE, cmdGetOffset},
		 {"Get PWM",		"Get PWM: get the current PWM base frequency in Hz\r\n",												TRUE, cmdGetPWM},
		 {"Get DMA Points",	"Get DMA Points: get the number of DMA Data Points\r\n",												TRUE, cmdGetNumDMAPoints},
		 {"Get Max Period",	"Get Max Period:1105 Get the Max Period Manually Outputted in Microseconds\r\n",						TRUE, cmdGetMaxPeriodOutputtedMicrosecs},
		 {"Get TIM4",		"Get TIM4: get Timer4 Period and display period and frequency\r\n",										TRUE, cmdGetTIM4Ticks},
		 {"Get Settings",	"Get Settings: Display all parameter settings\r\n",														TRUE, cmdGetSettings},
		 {"Get SysClock",	"Get SysClock: get the System Clock in MHz\r\n",														TRUE, cmdGetSysClock},
		 {"Get Auto",		"Get Auto: display current setting of Auto; 'on' or 'off'\r\n",											TRUE, cmdGetAuto},
		 {"Get ADC Temperature", "Get ADC Temperature: Get the chip temperature via ADC\r\n",										TRUE, cmdGetADCTemperature},
		 {"Get ADC Filter",	"Get ADC Filter: Get the number of samples by which the ADC results are averaged\r\n",					TRUE, cmdGetADCFilter},
		 {"Get ADC Status",	"Get ADC Status: Get the status of the DC sampling (Sampling/Finished)\r\n",							TRUE, cmdGetADCStatus},
		 {"Get ADC Single Reading", "Get ADC Single Reading: Get the current ADC input value\r\n",									TRUE, cmdGetADCSingleReading},
		 {"Get ADC Sample Time", "Get ADC Sample Time: Get the current period (in micro-seconds between ADC samples)\r\n",			TRUE, cmdGetADCSampleTime},
		 {"Get ADC Sample Cycles", "Get ADC Sample Cycles: Get the current ADC sampling rate (in uS between readings)\r\n", 	 	TRUE, cmdGetADCSampleCycles},
		 {"Get ADC Data",		"Get ADC Data: Get the data acquired by the ADC sampler\r\n",										TRUE, cmdGetADCData},

		 // Specific 'Custom' commands
		 {"Set Custom Clear",	"Set Custom Clear: Clear current custom data ready0-100%% for adding new\r\n",						TRUE, cmdSetCustomClear},
		 {"Set Custom Add",		"Set Custom Add: d1 ... dn, add custom waveform data,"
	 	 	 	 	 	 	 	 "\tmax 1000 points (Data1 ... Datan), where Datax 0-10,000 = 0-100%\r\n",							TRUE, cmdSetCustomAdd},
		 {"Save Custom",		 "Save Custom: Save the current custom waveform to FLASH - to be auto-restored at startup\r\n",		TRUE, cmdSaveCustom},

		 // General commands
		 {"Help",				"Help: provide help for all commands\r\n",															TRUE, cmdHelp},

		 // Catch unknown commands - this has to be the last in the list
		 {"NotKnownCommand",	"",																									FALSE, cmdHandleUnknownCommand}
	};

// Pointer to current command, Null if no currently running command.
void (* fpCurrentCommand)(char *) = NULL;
char *pCommandData = NULL;

// Buffer for creating and transmitting on-the-fly responses
char zCommandResponseBuffer[COMMAND_RESPONSE_MAX_LENGTH];
char zADCResults[ADC_RESULTS_LENGTH];

// Static variables used in Auto processing
uint32_t ulPrevSysClockAuto;
uint16_t u16PrevNumDMADataPointsAuto;
uint64_t ullPrevMaxPeriodAuto;
// Re-entry counter for cmdADCReadData
uint32_t ulMaxPeriodManuallyOutputtedMicrosecs = MAX_PERIOD_MANUALLY_OUTPUTTED_uSEC;

/**************************************************************************************
 * Function	: CommandHandlerRun()
 * Synopsis : 	Main entry point for handling all external commands
 * 				Called from main.c processing loop.
 * Args		: none
 * retval	: none
 *****************************************************************************************/
void CommandHandlerRun(void)
{
	// Is there a command already running?

 	if (fpCurrentCommand != NULL)
	{
		// Yes, keep calling it until finished
		fpCurrentCommand(pCommandData);
	}
	else
	{
		// No, check for a new command
		RxData_t RxData = USARTFetchRx();
		if (RxData.u16DataLen > 0)
		{
			// Command received, so process it
			RunCommand(RxData);
		}
	}
}

/**************************************************************************************
 * Function	: RunCommand()
 * Synopsis : Looks up the entered command and runs the required command
 * Args		: RxData - structure containing received command details
 * retval	: none
 *****************************************************************************************/
void RunCommand(RxData_t RxData)
{
	// variables local to function (auto)
	CommandFormat_t *pCommand;
	uint16_t u16StrLen;
	bool_t bCommandCalled = FALSE;

	// Loop through all commands looking for a match
	for (int i=0; i< (sizeof(CommandTable)/sizeof(CommandFormat_t)); i++)
	{
		// Get pointer to the specific command; quicker than indexing into
		//  the table for each command
		pCommand = &CommandTable[i];

		// Get the length of the unique identifier
		u16StrLen =  strlen(pCommand->zUniqueIdentifier);

		//Check for match
		if (strncmp(pCommand->zUniqueIdentifier, RxData.pData, u16StrLen) == 0)
		{
			// Command found
			// Save it to our file scope pointer in case needs to run repeatedly
			fpCurrentCommand = pCommand->FuncPtr;

			// Save the data pointer
			pCommandData = RxData.pData;

			// Finally, we can call the command fpCurrentCommand
			fpCurrentCommand(pCommandData);
			bCommandCalled = TRUE;
			break;		// End the search loop
		}
	}
	// If no command called above we need to run the catch-all -
	//   'unknown command' function
	if (bCommandCalled == FALSE)
	{
		fpCurrentCommand = cmdHandleUnknownCommand;
		fpCurrentCommand(pCommandData);
	}
}

/**************************************************************************************
 * Function	: CommandFinished()
 * Synopsis : Helper to wrap up once a command line has been dealt with.
 * 			  Note: this defines as 'static inline'
 * Args		: None
 * retval	: None
 *****************************************************************************************/
//static inline
void CommandFinished(void)
{
	// Declare the received command as dealt with to the USART handler
	USARTClearRx();

	// And set the function pointer to null so that the command handler
	//   function does not get called again.
	fpCurrentCommand = NULL;
}

/**************************************************************************************
 * Function	: FindNumberInString
 * Synopsis : Helper that returns a pointer to the first number within a string
 * 				or NULL if none found.
 * 				Modified (PLW) so that '.' and '-' are also recognised as valid numeric characters.
 * Args		: String to search (must be zero-terminated string)
 * retval	: Pointer to first character of number
 *****************************************************************************************/
char * FindNumberInString(char *zStr)
{
	char *pNum = NULL;
	uint16_t u16StrLen = strlen(zStr);
	for (int i=0; i<u16StrLen; i++)
	{
		if (isdigit((int)zStr[i]) 		     // first digit
				|| (int)zStr[i] == '-'   // allow negative sign,  e.g  -1.0
				|| (int)zStr[i] == '.')  // allow leading decimal point, e.g .123
		{
			pNum = &zStr[i];			// points to first digit in zStr
			break;
		}
	}
	return pNum;
}

/**************************************************************************************
 * Function	: CountDecimalPlaces()
 * Synopsis : Returns the number of decimal places in a decimal number
 * 		 	  Expected number forms are nnnn, nnn.n and nnn.nn
 * Args	: 	  Pointer to the first character of a decimal number in the input data
 * retval :	  Count of decimal places
 *****************************************************************************************/
uint8_t CountDecimalPlaces(char *zStr)
{
	uint8_t u8NumDec = 0;
	uint16_t u16StrLen = strlen(zStr);
	for (int i=0; i<u16StrLen; i++)
	{
		if (zStr[i] == '.')					// found a decimal point
		{
			if (isdigit((int)zStr[i+1])
					&&
				isdigit((int)zStr[i+2])
				    &&
				isdigit((int)zStr[i+3]))			// form is nnn.nnn
				u8NumDec = 3;
			else if (isdigit((int)zStr[i+1])
						&&
					 isdigit((int)zStr[i+2]))	// form is nnn.nn
					u8NumDec = 2;
				else if (isdigit((int)zStr[i+1]))
					 	 u8NumDec = 1;			// form is nnn.n
				else
					u8NumDec = 0;				// form is nnn. or nnn
			break;
		}
	}
	return u8NumDec;
}

/**************************************************************************************
 * Function	: FindCommaInString
 * Synopsis : Helper that returns pointer to the next comma within a string
 * 				or NULL if not found
 * Args		: String to search (must be zero-terminated string)
 * retval	: Pointer to next comma
 *****************************************************************************************/
char * FindCommaInString(char *zStr)
{
	char *pComma = NULL;
	uint16_t u16StrLen = strlen(zStr);

	for (int i=0; i<u16StrLen; i++)
	{
		if (zStr[i] == ',')
		{
			pComma = &zStr[i];
			break;
		}
	}
	return pComma;
}

// ***********  The following functions are all specific command handlers   *********

// ========================================================================
// Special Notes:
// All commands that use USARTRequestTx() to send a message must include
//		WFGStoreMessageWaiting(TRUE);

// Any command that modifies a 'critical parameter' must also call helper
//		function WFGStoreCriticalParameterFlag(TRUE).
// The generator 'critical parameters are:
//			Type
//			Period
//			Frequency  (always derived from Period
//			SysClock
//			NumDMADataPoints
//			MaxPeriodManualyOutputted  	**
//			Amp(litude)
//			Offset
//			Auto 'on'
//
//======================================================================================

/**************************************************************************************
 * Function	: cmdSetType()
 * Synopsis : Set the waveform Type
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: None
 *****************************************************************************************/
void cmdSetType(char *pData)
{
	// In-function auto variables
	bool_t bCommandActioned = FALSE;
	bool_t bReminderNeeded = FALSE;
	WaveformDescriptor_t Waveform = WFGGetWaveform();
	// char array to hold composite messages


	// Extract type required from string (Note: command is 'Set Type XXX ...'
	//	so XXX starts at index 9).
	if (strncmp(&pData[9], "Sine", 4) == 0)
	{
		// Sine wave requested
		Waveform.eWaveType = eWTSine;
		bCommandActioned = TRUE;
	}
	else if (strncmp(&pData[9], "Triangle", 8) == 0)
	{
		// Triangle waveform requested
		Waveform.eWaveType = eWTTriangle;
		Waveform.usDutyX10 = 500;			// 50%
		bCommandActioned = TRUE;

		// Remind user to set 'Duty' for this waveform
		bReminderNeeded = TRUE;
	}
	else if (strncmp(&pData[9], "Rectangle", 9) == 0)
	{
		// Rectangle waveform has been requested
		Waveform.eWaveType = eWTRectangle;
		Waveform.usDutyX10 = 800;			// 80%
		bCommandActioned = TRUE;

		// Remind user to set 'Proportion for this waveform
		bReminderNeeded = TRUE;
	}
	else if (strncmp(&pData[9], "Square", 6) == 0)
	{
		// Square waveform requested; special case of rectangle
		Waveform.eWaveType = eWTRectangle;
		Waveform.usDutyX10 = 500;		// = 50%
		bCommandActioned = TRUE;
	}
	else if (strncmp(&pData[9], "SawtoothUp", 10) == 0)
	{
		// Sawtooth Up wave requested; special case of triangle
		Waveform.eWaveType = eWTTriangle;
		Waveform.usDutyX10 = 1000;			// = 100%
		bCommandActioned = TRUE;
	}
	else if (strncmp(&pData[9], "SawtoothDown", 12) == 0)
	{
		// Sawtooth Down wave requested; special case of triangle
		Waveform.eWaveType = eWTTriangle;
		Waveform.usDutyX10 = 0;			// = 0%
		bCommandActioned = TRUE;
	}
	else if (strncmp(&pData[9], "Custom", 6) == 0)
	{
		// Custom wave requested
		Waveform.eWaveType = eWTCustom;
		bCommandActioned = TRUE;
	}
	if (bCommandActioned)
	{
		// Command processed
		// Store
		WFGStoreWaveform(Waveform);

		// Type is  'critical' ...
		//   ... and we must force a recalculation of DMA values, if active
		// Force recalculation of DMA values, if active
		WFGStoreCriticalParameterFlag(TRUE);

		// Send 'ACK' plus reminder, if required
		if (!bReminderNeeded)
		{
			USARTRequestTx((char *)COMMAND_ACTIONED_RESPONSE, strlen(COMMAND_ACTIONED_RESPONSE));

		}
		else
		{
			// we need a second 'reminder' message, appended to the 'ACK' message
			USARTRequestTx((char *)COMMAND_ACTIONED_WITH_RMDR_RESPONSE, strlen(COMMAND_ACTIONED_WITH_RMDR_RESPONSE));
		}
	}
	else
	{
		// Unknown Command
		USARTRequestTx((char *)MALFORMED_COMMAND_RESPONSE, strlen(MALFORMED_COMMAND_RESPONSE));
	}
	WFGStoreMessageWaitingFlag(TRUE);
	CommandFinished();

}		// ********   end of 'cmdSetType' procedure    *******



/**************************************************************************************
 * Function	: cmdSetPeriod
 * Synopsis : Set the waveform period in micro-seconds
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: None
 *****************************************************************************************/
void cmdSetPeriod(char *pData)
{
	// local auto variables
	WaveformDescriptor_t Waveform;
	uint8_t u8NumDec;

	// Get the start of the number requested
	char *pNum = FindNumberInString(pData);			// in micro-seconds, zero or one decimal places

	if (pNum != NULL)
	{
		float fNum = atof(pNum);

		// Count the number of decimal places (if any) in the number
		u8NumDec = CountDecimalPlaces(pNum);

		// Check Range and decimal places
		// min 10usec (=100,000Hz); max 100,000,000 usec (=10mHz)
		if (fNum > 6.7 && fNum < (1e7 + 0.1))
		{
			// Check 0 or 1 decimal places
			if (u8NumDec ==  0 || u8NumDec == 1)
			{
				// Entry within range.

				Waveform = WFGFetchWaveform();				// Fetch copy of current waveform from WFG
				Waveform.ullPeriod = (uint64_t)fNum;		// new value
				WFGStoreWaveform(Waveform);					// store back in WFG

				// Force recalculation of DMA values, if active
				WFGStoreCriticalParameterFlag(TRUE);

				//Send 'ACK' response
				USARTRequestTx((char *)COMMAND_ACTIONED_RESPONSE, strlen(COMMAND_ACTIONED_RESPONSE));
			}
			else
			{
				// Wrong number of decimal places
				USARTRequestTx((char *)WRONG_DECIMAL_RESPONSE, strlen(WRONG_DECIMAL_RESPONSE));
			}
        }
		else
		{
			// Entry out-of-range
			USARTRequestTx((char *)OUT_OF_RANGE_RESPONSE, strlen(OUT_OF_RANGE_RESPONSE));
		}
	}
	else
	{
		// Malformed command
		USARTRequestTx((char *)OUT_OF_RANGE_RESPONSE, strlen(OUT_OF_RANGE_RESPONSE));
	}
	WFGStoreMessageWaitingFlag(TRUE);
	CommandFinished();
}
//			***********   end of 'cmdSetPeriod' procedure     **********

/**************************************************************************************
 * Function	:
 (
 * Synopsis : Set waveform frequency, manual input in Hz, converted and stored as Period
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: None
 *****************************************************************************************/
void cmdSetFreq(char *pData)
{
	// * local auto variables ****
	WaveformDescriptor_t Waveform;

	// Extract the frequency (number) from the command string
	char *pNum = FindNumberInString(pData);			// Hz
	uint8_t u8NumDec = CountDecimalPlaces(pNum);

	if (pNum != NULL)
	{
		//Process number
		float fNum = atof(pNum);
		// Check range
		if ((fNum < 1500000.01 && fNum > 0.009))
									// between 150kHz to 10mHz
									// 0 to 2 decimal places
		{
			if ((u8NumDec == 0 || u8NumDec == 1))
			{
				// Entry within range.

				Waveform = WFGFetchWaveform();
				// Frequency is derived from Period
				Waveform.ullPeriod = (uint64_t) ((float)ONE_MILLION / fNum);	// in usec
				WFGStoreWaveform(Waveform);

				// Force recalculation of DMA values, if active
				WFGStoreCriticalParameterFlag(TRUE);

				// Send 'ACK' response
				USARTRequestTx((char *)COMMAND_ACTIONED_RESPONSE, strlen(COMMAND_ACTIONED_RESPONSE));
			}
			else
			{
				// Wrong number of decimal places
				USARTRequestTx((char *)WRONG_DECIMAL_RESPONSE, strlen(WRONG_DECIMAL_RESPONSE));
			}
		}
		else
		{
			// Requested Frequency is outside limits
			USARTRequestTx((char *)OUT_OF_RANGE_RESPONSE, strlen(OUT_OF_RANGE_RESPONSE));
		}
	}
	else
	{
		// Badly formatted command
		USARTRequestTx((char *)MALFORMED_COMMAND_RESPONSE, strlen(MALFORMED_COMMAND_RESPONSE));
	}

	WFGStoreMessageWaitingFlag(TRUE);
	CommandFinished();
}
// *****   end of 'cmdSetFreq' procedure   *****


/**************************************************************************************
 * Function	: cmdSetAmp
 * Synopsis : Set the waveform amplitude
 * 			  Value must be between 0.0 and 100.0 with no more than 1 decimal place.
 * 			  Stores as x10 integer.
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: None
 *****************************************************************************************/
void cmdSetAmp(char *pData)
{
	// **** local auto variables
	WaveformDescriptor_t Waveform;
	// Get the start of the proportion value number
	char * pNum = FindNumberInString(pData);

	// Extract number
	float fNum = atof(pNum);

	if (pNum != NULL)
	{
		// Count the number of decimal places (if any) in the number
		uint8_t u8NumDec = CountDecimalPlaces(pNum);

		// Only zero and 1 decimal places allowed for AmplitudeX10
		if (u8NumDec == 0 || u8NumDec == 1)
		{
			// Check range - is entry in range 0.0 to 100.0?
			if (fNum > -.01 && fNum < 100.01)
			{
				Waveform = WFGGetWaveform();
				Waveform.fAmplitudeX10 = fNum * 10.0;
				WFGStoreWaveform(Waveform);

				// Force recalculation of DMA values, if active
				WFGStoreCriticalParameterFlag(TRUE);

				// Send 'ACK'
				USARTRequestTx((char *)COMMAND_ACTIONED_RESPONSE, strlen(COMMAND_ACTIONED_RESPONSE));
			}
			else
			{
				// Out-of-range
				USARTRequestTx((char *)OUT_OF_RANGE_RESPONSE, strlen(OUT_OF_RANGE_RESPONSE));
			}
		}
		else
		{
			// Too many decimal places
			USARTRequestTx((char *)WRONG_DECIMAL_RESPONSE, strlen(WRONG_DECIMAL_RESPONSE));
		}
	}
	else
	{
		// Badly formatted command
		USARTRequestTx((char *)MALFORMED_COMMAND_RESPONSE, strlen(MALFORMED_COMMAND_RESPONSE));
	}
	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}
/**************************************************************************************
 * Function	: cmdSetDuty
 * Synopsis : Set the waveform Duty (%) from manual entry
 * 			  Value must be between 0.0 and 100.0 with no more than 1 decimal place.
 * 			  Stores as x10 integer.
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: None
 *****************************************************************************************/
void cmdSetDuty(char *pData)
{
	// ***** local 'auto' variables
	WaveformDescriptor_t Waveform;

	// Get the start of the proportion value number
	char * pNum = FindNumberInString(pData);
	uint8_t u8NumDec = CountDecimalPlaces(pNum);

	// Extract number
	float fNum = atof(pNum);

	if (pNum != NULL)
	{
		// Only zero and 1 decimal places allowed for DutyX10
		if (u8NumDec == 0 || u8NumDec == 1)
		{
			// Check range - is entry in range 0.0 to 100.0%?
			if (fNum > -0.9 && fNum < 100.01)
			{
				// Manual entry is acceptable
				Waveform = WFGGetWaveform();
				Waveform.usDutyX10 = (uint16_t)(fNum * 10.0);		// Stored as x10
				WFGStoreWaveform(Waveform);

				// Force recalculation of DMA values, if active
				WFGStoreCriticalParameterFlag(TRUE);

				// Send 'ACK'
				USARTRequestTx((char *)COMMAND_ACTIONED_RESPONSE, strlen(COMMAND_ACTIONED_RESPONSE));
			}
			else
			{
				// Out-of-range
				USARTRequestTx((char *)OUT_OF_RANGE_RESPONSE, strlen(OUT_OF_RANGE_RESPONSE));
			}
		}
		else
		{
			// Too many decimal places
			USARTRequestTx((char *)WRONG_DECIMAL_RESPONSE, strlen(WRONG_DECIMAL_RESPONSE));
		}
	}
	else
	{
		// Badly formatted command
		USARTRequestTx((char *)MALFORMED_COMMAND_RESPONSE, strlen(MALFORMED_COMMAND_RESPONSE));
	}
	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);

}		// ************     end of 'cmdSetDuty' procedure     **********


/**************************************************************************************
 * Function	: cmdSetOffset
 * Synopsis : Set waveform offset
 * 			  Value must be between 0 and 100 and have no decimal places.
 *
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: None
 *****************************************************************************************/
void cmdSetOffset(char *pData)
{
	// **** local 'auto' variables
	WaveformDescriptor_t Waveform;

	char * pNum = FindNumberInString(pData);
	float fNum = atof(pNum);

	if (pNum != NULL)
	{
		// Count the number of decimal places (if any) in the number
		uint8_t u8NumDec = CountDecimalPlaces(pNum);

		// Only zero places allowed for OffsetX1
		if (u8NumDec == 0)
		{
			// Check range - is entry in range 0.0 to 100.0?
			if (fNum > -.1 && fNum < 100.1)
			{
				Waveform = WFGGetWaveform();
				Waveform.fOffsetX1 = (float) fNum;
					// input 0-100%, output 0-100
				WFGStoreWaveform(Waveform);

				// Force recalculation of DMA values, if active
				WFGStoreCriticalParameterFlag(TRUE);

				// Send 'ACK'
				USARTRequestTx((char *)COMMAND_ACTIONED_RESPONSE, strlen(COMMAND_ACTIONED_RESPONSE));
			}
			else
			{
				// Out of range error
				USARTRequestTx((char *)OUT_OF_RANGE_RESPONSE, strlen(OUT_OF_RANGE_RESPONSE));
			}
		}
		else
		{
			// Too many decimal places
			USARTRequestTx((char *)WRONG_DECIMAL_RESPONSE, strlen(WRONG_DECIMAL_RESPONSE));
		}
	}
	else
	{
		// Badly formatted command
		USARTRequestTx((char *)MALFORMED_COMMAND_RESPONSE, strlen(MALFORMED_COMMAND_RESPONSE));
	}
	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}

/*************************************************************
 * Function	: cmdSetPWM
 * Synopsis : Set the PWM repetition frequency
 * 			  Number must be between 1 and 25000 and have no
 * 			  more than 1 decimal place.
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: None
 *****************************************************************************************/
void cmdSetPWM(char *pData)
{
	char * pNum = FindNumberInString(pData);
	float fNum = atof(pNum);

	if (pNum != NULL)
	{
		// Count the number of decimal places (if any) in the number
		uint8_t u8NumDec = CountDecimalPlaces(pNum);

		// Only zero and 1 decimal places allowed for OffsetX1
		if (u8NumDec == 0 || u8NumDec == 1)
		{
			// Check range
			if (fNum > 0.99 && fNum < 10000.01)
			{
				// Process number and assign PWM repetition frequency
				// input PWM repetition frequency in Hz
				PWMInit((uint32_t) fNum);

				// PWM is used only in the SW mode and is not a critical parameter,
				//    neither does it require re-evaluation of the DMA values

				// Send 'ACK'
				USARTRequestTx((char *)COMMAND_ACTIONED_RESPONSE, strlen(COMMAND_ACTIONED_RESPONSE));
			}
			else
			{
				// Out-of-range
				USARTRequestTx((char *)OUT_OF_RANGE_RESPONSE, strlen(OUT_OF_RANGE_RESPONSE));
			}
		}
		else
		{
			// Too Many Decimal places
			USARTRequestTx((char *)WRONG_DECIMAL_RESPONSE, strlen(WRONG_DECIMAL_RESPONSE));
		}
	}
	else
	{
		// Badly formatted command
		USARTRequestTx((char *)MALFORMED_COMMAND_RESPONSE, strlen(MALFORMED_COMMAND_RESPONSE));
	}
	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}


/*************************************************************
 * Function	: cmdSetNumDMAPoints()
 * Synopsis : Set the Set the number of DMA Data Points from input
 * 			  Number must be between 1 and 1000 and have no decimal places.
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: None
 *****************************************************************************************/
void cmdSetNumDMAPoints(char *pData)
{
	// *** local 'auto' Variables ***
	char * pNum = FindNumberInString(pData);
	uint16_t u16Num = atoi(pNum);

	// This command is not valid when in Auto mode since the Decision Table over-rides it.
	bool_t bAuto = WFGFetchAuto();
	if (bAuto)
	{
		USARTRequestTx((char *)AUTO_PROHIBIT_RESPONSE, strlen(AUTO_PROHIBIT_RESPONSE));
		CommandFinished();
		return;
	}

	if (pNum != NULL)
	{
		// Count the number of decimal places (if any) in the number
		uint8_t u8NumDec = CountDecimalPlaces(pNum);

		// Decimal places are disallowed for DMAPoints
		if (u8NumDec == 0)
		{
			// Check range - is entry in range 5 to 10,000?
			if (u16Num >= 5 && u16Num <= 10000)
			{
				// Entry verified, save DMAPoints
				DACStoreDMAPoints(u16Num);

			// Force recalculation of DMA values, if active
				WFGStoreCriticalParameterFlag(TRUE);

				// Send 'ACK'
				USARTRequestTx((char *)COMMAND_ACTIONED_RESPONSE, strlen(COMMAND_ACTIONED_RESPONSE));
			}
			else
			{
				// Out-of-range
				USARTRequestTx((char *)OUT_OF_RANGE_RESPONSE, strlen(OUT_OF_RANGE_RESPONSE));
			}
		}
		else
		{
			// Too Many Decimal places
			USARTRequestTx((char *)WRONG_DECIMAL_RESPONSE, strlen(WRONG_DECIMAL_RESPONSE));
		}

	}
	else
	{
		// Badly formatted command384
		USARTRequestTx((char *)MALFORMED_COMMAND_RESPONSE, strlen(MALFORMED_COMMAND_RESPONSE));
	}
	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}

/**************************************************************************************
 * Function	:CmdSetMaxPeriodOutputtedMicrosecs
 * Synopsis : Set the ullMaxPeriodMicrosecs value from user input
 *			  As a debugging aid: you do not have to edit and recompile the #define'd constant.
 *			  This procedure simply calls SetPeriodMaxMicrosecs() in main.c
 * Args		: Data string received via USART
 * retval	: none
 *****************************************************************************************/
void cmdSetMaxPeriodOutputtedMicrosecs(char *pData)
{
	// This command is not valid when in Auto mode since the Decision Table over-rides it.
	bool_t bAuto = WFGFetchAuto();
	if (bAuto)
	{
		USARTRequestTx((char *)AUTO_PROHIBIT_RESPONSE, strlen(AUTO_PROHIBIT_RESPONSE));
		CommandFinished();
		return;
	}

	// local 'auto' variables
	char * pNum = FindNumberInString(pData);
	uint32_t ulNum = atol(pNum);

	if (pNum != NULL)
	{
		// Count the number of decimal places (if any) in the number
		uint8_t u8NumDec = CountDecimalPlaces(pNum);

		//  No decimal places allowed for this value
		if (u8NumDec == 0)
		{
			// Check range - is entry in range 1 to 100000000 uSec
			//				equivalent to frequency range 1MHz to 100mHz
			if (ulNum >= 1 && ulNum <= TEN_MILLION)
			{
				// call helper routine to store
				WFGStoreMaxPeriod(ulNum);

				// Force recalculation of DMA values, if active
				WFGStoreCriticalParameterFlag(TRUE);

				// Send 'ACK'
				USARTRequestTx((char *)COMMAND_ACTIONED_RESPONSE, strlen(COMMAND_ACTIONED_RESPONSE));
			}
			else
			{
				// Out of range error
				USARTRequestTx((char *)OUT_OF_RANGE_RESPONSE, strlen(OUT_OF_RANGE_RESPONSE));
			}
		}
		else
		{
			// Too many decimal places
			USARTRequestTx((char *)WRONG_DECIMAL_RESPONSE, strlen(WRONG_DECIMAL_RESPONSE));
		}
	}
	else
	{
		// Badly formatted command
		USARTRequestTx((char *)MALFORMED_COMMAND_RESPONSE, strlen(MALFORMED_COMMAND_RESPONSE));
	}
	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);

}

/**************************************************************************************
 * Function	: cmdSetSysClock
 * Synopsis : Set the System Clock to either 72MHZor 180MHz.
 * 			  Procedure InitialiseExternalClock() must be called to effect the change.
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: None
 *****************************************************************************************/
void cmdSetSysClock (char *pData)
{
	// This command is not valid when in Auto mode since the Decision Table over-rides it.
	bool_t bAuto = WFGFetchAuto();
	if (bAuto)
	{
		USARTRequestTx((char *)AUTO_PROHIBIT_RESPONSE, strlen(AUTO_PROHIBIT_RESPONSE));
		CommandFinished();
		return;
	}


	char * pNum = FindNumberInString(pData);
	uint32_t ulNum = atol(pNum);

	if (pNum != NULL)
	{
		// Count the number of decimal places (if any) in the number
		uint8_t u8NumDec = CountDecimalPlaces(pNum);

		//  No decimal places allowed for this value
		if (u8NumDec == 0)
		{
			// Check : must be either 72 or 180
			if (ulNum == 72 || ulNum == 180)
			{
				// store in main module's data ...
				mainStoreSysClock(ulNum * ONE_MILLION);

				// Reset the System Clock
				InitialiseExternalClock();

				// Re-execute all the initialisation procedures that use SysClock
				SysTickInit();
				WFGSetWaveStampToZero();
				LEDStoreTimeStamp(0);
				USARTInit(BAUD_RATE_DEFAULT_2M);
				PWMInit(PWM_PRF);

				// Force recalculation of DMA values, if active
				WFGStoreCriticalParameterFlag(TRUE);

				// Send 'ACK'
				USARTRequestTx((char *)COMMAND_ACTIONED_RESPONSE, strlen(COMMAND_ACTIONED_RESPONSE));
			}
			else
			{
				// Out of range error
				USARTRequestTx((char *)OUT_OF_RANGE_RESPONSE, strlen(OUT_OF_RANGE_RESPONSE));
			}
		}
		else
		{
			// Too many decimal places
			USARTRequestTx((char *)WRONG_DECIMAL_RESPONSE, strlen(WRONG_DECIMAL_RESPONSE));
		}
	}
	else
	{
		// Badly formatted command
		USARTRequestTx((char *)MALFORMED_COMMAND_RESPONSE, strlen(MALFORMED_COMMAND_RESPONSE));
	}
	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}		// end of function cmdGetSysClock

/**************************************************************************************
 * Function	: cmdSetAuto
 * Synopsis : Set the Auto control to either 'on' or 'off'.
 * 			  Although the Auto flag (Auto) is set on/off here (via a helper function),
 * 			     the processing of the Auto 'on' state is processed in the
 * 			     WaveformGenerator.c module.
 * 			  Processing of the Auto 'off' state is processed here by resetting the
 * 			  generation parameters and the navigation flags.
 * arguments : char *pData, pointer to command message following unique identifier.
 * 				 permitted values are either"on" or "off"; comparison is in lower case.
 * retval	: None
 **********************************bAuto*******************************************************/
void cmdSetAuto (char *pData)
{
	// All generator parameters are stored in WFG-static and are accessed
	//   here by helper functions.

	// local 'auto' variables *******
	char * pText = pData + 9;
	bool_t bAuto, bPrevAuto;
	if (pText != NULL)
	{
		// Check text entry and convert Text entry to bool_t
		// lower-case the pText string
		char *p = pText;
		for (; *p; ++p)
			*p = tolower(*p);

		// Check lower-cased entry is either "on" or "off"
		if (strncmp(pText, "on", 2)  ==  0
							||
			 strncmp(pText, "off", 3) == 0 )
		{
			// Entry OK, store in local static data ...
			bAuto = strncmp(pText, "on", 2)  ==  0;
			// Set flags in WFG
			WFGStoreAuto(bAuto);
			// Set AutoActioned flag to 'off' to force processing of next 'Auto on'.
			WFGStoreAutoActionedFlag(FALSE);

			// Treat 'Auto' as a critical parameter
			WFGStoreCriticalParameterFlag(TRUE);
		}
		else
		{
			// Error: not 'on' or 'off'
			USARTRequestTx((char *)AUTO_ERROR_RESPONSE, strlen(AUTO_ERROR_RESPONSE));
			CommandFinished();
			WFGStoreMessageWaitingFlag(TRUE);
			return;
		}
	}
	else
	{
		// Badly formatted command
		USARTRequestTx((char *)MALFORMED_COMMAND_RESPONSE, strlen(MALFORMED_COMMAND_RESPONSE));
		CommandFinished();
		WFGStoreMessageWaitingFlag(TRUE);
		return;
	}

	// ***** bAuto is valid at this point *****
	// Fetch the current Auto state
	bPrevAuto = WFGFetchAuto();

	if (bAuto)		// We are setting Auto to 'on'
	{
		if (bPrevAuto)
		{
			// Auto already on, ignore
		}
	}
		else		// We are setting Auto to 'off'
	{
			if (bPrevAuto)
			{
				// If we have just turned Auto from 'on' to 'off' we must reset
				//	all parameters to the initial condition (Sine, 200Hz etc.)
				mainStoreSysClock(SYS_CLOCK_FREQ_72MHz);
				WaveformDescriptor_t CMDWaveform = WFGFetchWaveform();
				CMDWaveform.eWaveType = eWTSine;
				CMDWaveform.ullPeriod = 5000;
				CMDWaveform.usDutyX10 = 1000;
				CMDWaveform.fAmplitudeX10 = 1000;
				CMDWaveform.fOffsetX1 = 0;
				WFGStoreWaveform(CMDWaveform);
				InitialiseExternalClock();
				SysTickInit();
				DACInit();
				PWMInit(PWM_PRF);
				USARTInit(BAUD_RATE_DEFAULT_2M);
				LEDInit(0);
				WFGStoreMaxPeriod(5000);
				WFGStoreCriticalParameterFlag(TRUE);
				WFGStoreUnderDMAControlFlag(FALSE);
				WFGStoreAuto(FALSE);
				WFGStoreAutoActionedFlag(FALSE);
			}
			else
			{
				// Auto was off anyway, ignore
			}
	}

	// Send 'ACK' for 'on' or 'off', whatever the previous state
	USARTRequestTx((char *)COMMAND_ACTIONED_RESPONSE, strlen(COMMAND_ACTIONED_RESPONSE));
	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);


}
// **** end of cmdSetAuto command processing


/****************************************************************************************
 * Function	: cmdCommandInvalidForAuto
 * Synopsis : All 'critical' commands, except cmdSetFreq and cmdSetPeriod, are
 * 				prohibited when the system is in the 'Auto on' state.
 * 			  Send an error message and exit.
 * Args		: none
 * retval	: None
 */
void cmdCommandInvalidForAuto (void)
{
	USARTRequestTx((char *)AUTO_PROHIBIT_RESPONSE, strlen(AUTO_PROHIBIT_RESPONSE));
	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);

}		// end of cmdCommandInvalidForAuto procedure

/****************************************************************************************
 * Function	: cmdSetCustClear
 * Synopsis : Clear current Custom waveform data
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: None
 */
void cmdSetCustomClear(char *pData)
{
	// Indicate to WaveformGenerator module to clear output data
	WFGClearCustomData();

	// Send 'ACK'
	USARTRequestTx((char *)COMMAND_ACTIONED_RESPONSE, strlen(COMMAND_ACTIONED_RESPONSE));
	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}

/**************************************************************************************
 * Function	: cmdSetCustom Add
 * Synopsis : Add data points to the current custom waveform.
 * 				Note: this function can be used repetitively, which causes the data
 * 				  to be accumulated until CommandFinished() is executed.
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: None
 *****************************************************************************************/
// Definitions used in this function for clarity.
// 'Set Custom Add', leave space to find index of first number below
#define CUSTOM_ADD_INDEX_OF_DATA				14		// Custom, not Cust

// States ...
#define CUSTOM_ADD_START		0
#define CUSTOM_ADD_PROCESSING	1

void cmdSetCustomAdd(char *pData)
{
	// local 'auto' variables
	static uint8_t u8ComplexCommandState;	// State of state machine
	static char *pRxDataPtr;				// static pointer to current index in data
	static uint16_t u16NumPointsAdded;		// Counter of number of points added
	uint16_t u16DataPoints[CUSTOM_ADD_POINTS_TO_PROCESS_PER_PASS];	// Data points array (per pass)

	//This command takes repeated processing to avoid hogging the main loop.
	switch (u8ComplexCommandState)
	{
		case CUSTOM_ADD_START:
			// Initialise to process the command
			pRxDataPtr = FindNumberInString(&pData[CUSTOM_ADD_INDEX_OF_DATA]);

			// At least one data point found
			if (pRxDataPtr != NULL)
			{
				// Initialise to process data points
				u16NumPointsAdded = 0;

				// Set processing state
				u8ComplexCommandState = CUSTOM_ADD_PROCESSING;

				// Recurse to start straight away
				cmdSetCustomAdd(pData);
				// Note: no communication
			}
			else
			{
				// No data provided
				// Indicate ERROR
				USARTRequestTx((char *)MALFORMED_COMMAND_RESPONSE, strlen(MALFORMED_COMMAND_RESPONSE));

				// Reset this state machine for another go at this command.
					CommandFinished();
			}
			break;

		case CUSTOM_ADD_PROCESSING:
		{
			// Note: Curly brackets here allow for local variables within this state
			//Process up to 10 data points
			uint8_t u8PointIndex = 0;

			// Loop processing data points - until limit per pass is
			//	exceeded (10) or end of command data found
			while ((u8PointIndex < CUSTOM_ADD_POINTS_TO_PROCESS_PER_PASS)
								&&
				   (pRxDataPtr != NULL) )
			{
				// Make sure we have a number of characters
				pRxDataPtr = FindNumberInString(pRxDataPtr);

				// Check for end of string
				if (pRxDataPtr != NULL)
				{
					// Not end of string
					// Process next datapoint
					u16DataPoints[u8PointIndex++] = atoi(pRxDataPtr);
					u16NumPointsAdded++;

					// Find next data point or end of command string
					// Start the search for next comma
					pRxDataPtr = FindCommaInString(pRxDataPtr);

					// If not NULL, there should be more data
					// So, we can continue with the while loop by simply
					//   incrementing on to the next character,
					//	 to the start of the next number.
					if (pRxDataPtr != NULL)
					{
						// increment to the next data point.   Pass over the comma
						pRxDataPtr++;
					}
				}
			}	// end of while loop; between 0 and 10 data points to pass to Waveform Generator
			// Any data processed above to pass to WaveformGenertor?
			if (u8PointIndex > 0)
			{
				// Add data received to dataset - and check data saved OK
				if (WFGAddCustomData(u16DataPoints, u8PointIndex) == FALSE)
				{
					// WFGAddCustomData failed, unable to Add data
					// Set variables to cause the 'malformed' response
					pRxDataPtr = 0;
					u16NumPointsAdded = 0;
				}
			}
			// Check for end of command string
			if (pRxDataPtr == NULL)
			{
				// end of command string ...
				if (u16NumPointsAdded > 0)
				{
					//  ... and some data added
					// Indicate 'ACK'; respond with 'ACK'
					USARTRequestTx((char *)COMMAND_ACTIONED_RESPONSE, strlen(COMMAND_ACTIONED_RESPONSE));
				}
				else
				{
					// ... but no data added
					// Indicate ERROR; send 'MALFORMED' response
					USARTRequestTx((char *)MALFORMED_COMMAND_RESPONSE, strlen(MALFORMED_COMMAND_RESPONSE));
				}
				// Reset this state machine for another go at this command.
				CommandFinished();
				WFGStoreMessageWaitingFlag(TRUE);
				u8ComplexCommandState = CUSTOM_ADD_START;
			}
			// else - not end of command string; come back here to process the next chunk of data (10 points)
		}
		break;
	}
}

/**************************************************************************************
 * Function	: cmdSaveCustom
 * Synopsis : Save the current Custom data for reuse at a later time.
 * 				Not yet implemented
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: None
 *****************************************************************************************/
void cmdSaveCustom(char *pData)
{
	// To be implemented later; simply 'NACK' for now
	USARTRequestTx((char*)COMMAND_NOT_IMPLEMENTED_YET, strlen(COMMAND_NOT_IMPLEMENTED_YET));
	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}

/**************************************************************************************
 * Function:	cmdSetADCFilter()
 * Synopsis:	Read, validate and save the number of samples used in averaging.
 * 				Setting is for channel ADC3:IN4 only.
 * Arguments:	char *pData, pointer to command message following unique command identifier.
 * 				Message is integer in range 10 to 1000.
 * Retval:		None
 * **************************************************************************************/
void cmdSetADCFilter(char *pData)
{
	// local 'auto' variables
	char * pNum = FindNumberInString(pData);
	uint32_t ulNum = atol(pNum);

	if (pNum != NULL)
	{
		// Count the number of decimal places (if any) in the number
		uint8_t u8NumDec = CountDecimalPlaces(pNum);

		//  No decimal places allowed for this value
		if (u8NumDec == 0)
		{
			// Check range - is entry in range 5 to 1000
			//				equivalent to smoothing parameter range 0.2 to 0.001
			if (ulNum >= 5 && ulNum <= ONE_THOUSAND)
			{
				// call helper routine to store
				ADCStoreFilter(ulNum);

				// Send 'ACK'
				USARTRequestTx((char *)COMMAND_ACTIONED_RESPONSE, strlen(COMMAND_ACTIONED_RESPONSE));
			}
			else
			{
				// Out of range error
				USARTRequestTx((char *)OUT_OF_RANGE_RESPONSE, strlen(OUT_OF_RANGE_RESPONSE));
			}
		}
		else
		{
			// Too many decimal places
			USARTRequestTx((char *)WRONG_DECIMAL_RESPONSE, strlen(WRONG_DECIMAL_RESPONSE));
		}
	}
	else
	{
		// Badly formatted command
		USARTRequestTx((char *)MALFORMED_COMMAND_RESPONSE, strlen(MALFORMED_COMMAND_RESPONSE));
	}

	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);

}

/**************************************************************************************
 * Function:	cmdSetADCSampleCycles()
 * Synopsis:	Change the  ADC sampling time to one of a list of eight values.  This
 * 				   value is stored in appropriate SMPzz[2:0] field of an ADCx_SMPRyregister.
 * 				In this implementation, zz is always 04, representing ADC input IN4.
 * Arguments:	char *pData, pointer to command message following unique command identifier.
 * 				The message is an integer that is on of the list of eight settable
 * 				  values as shown in RM0090:13.13.4 and .5.
 * Retval:		None
 * **************************************************************************************/
void cmdSetADCSampleCycles(char *pData)
{
	// local 'auto' variables
	char * pNum = FindNumberInString(pData);
	uint32_t ulNum = atol(pNum);
	bool_t bBadNum = FALSE;

	if (pNum != NULL)
	{
		// Count the number of decimal places (if any) in the number
		uint8_t u8NumDec = CountDecimalPlaces(pNum);

		//  No decimal places allowed for this value
		if (u8NumDec == 0)
		{
			// Cannot change Sample Time while sampling
			// so, set ADC off
			ADC3->CR2 &= ~ADC_CR2_ADON;		// ADC off

			// Check entry - must be one of 3, 15, 28, 56, 84, 112, 144, 480
			//					determined and set in switch statement below
			switch (ulNum)
			{
			case 3:
				// '000'
				ADC3->SMPR2 &= ~(ADC_SMPR2_SMP4_0 | ADC_SMPR2_SMP4_1 | ADC_SMPR2_SMP4_2);
				break;
			case 15:
				// '001'
				ADC3->SMPR2 &= ~(ADC_SMPR2_SMP4_1 | ADC_SMPR2_SMP4_2);
				ADC3->SMPR2 |=  (ADC_SMPR2_SMP4_0);
				break;
			case 28:
				// '010'
				ADC3->SMPR2 &= ~(ADC_SMPR2_SMP4_0 | ADC_SMPR2_SMP4_2);
				ADC3->SMPR2 |=  (ADC_SMPR2_SMP4_1);
				break;
			case 56:
				// '011'
				ADC3->SMPR2 &= ~(ADC_SMPR2_SMP4_2);
				ADC3->SMPR2 |=  (ADC_SMPR2_SMP4_0 | ADC_SMPR2_SMP4_1);
				break;
			case 84:
				// '100'
				ADC3->SMPR2 &= ~(ADC_SMPR2_SMP4_0 | ADC_SMPR2_SMP4_1);
				ADC3->SMPR2 |=  (ADC_SMPR2_SMP4_2);
				break;
			case 112:
				// '101'
 			ADC3->SMPR2 &= ~(ADC_SMPR2_SMP4_1);
				ADC3->SMPR2 |=  (ADC_SMPR2_SMP4_0 | ADC_SMPR2_SMP4_2);
				break;
			case 144:
				// '110'
				ADC3->SMPR2 &= ~(ADC_SMPR2_SMP4_0);
				ADC3->SMPR2 |=  (ADC_SMPR2_SMP4_1 | ADC_SMPR2_SMP4_2);
				break;
			case 480:
				// '111'
				ADC3->SMPR2 |=  (ADC_SMPR2_SMP4_0 | ADC_SMPR2_SMP4_1 | ADC_SMPR2_SMP4_2);
				break;
			default:
				bBadNum = TRUE;			// Entered number is incorrect
				break;
			}
			if (!bBadNum)
			{
				// Turn ADC back on
				ADC3->CR2 |= ADC_CR2_ADON;

				// Send 'ACK'
				USARTRequestTx((char *)COMMAND_ACTIONED_RESPONSE, strlen(COMMAND_ACTIONED_RESPONSE));
			}
			else
			{
				// Out of range error
				USARTRequestTx((char *)OUT_OF_RANGE_RESPONSE, strlen(OUT_OF_RANGE_RESPONSE));
			}
		}
		else
		{
			// Too many decimal places
			USARTRequestTx((char *)WRONG_DECIMAL_RESPONSE, strlen(WRONG_DECIMAL_RESPONSE));
		}
	}
	else
	{
		// Badly formatted command
		USARTRequestTx((char *)MALFORMED_COMMAND_RESPONSE, strlen(MALFORMED_COMMAND_RESPONSE));
	}

	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);

}

/**************************************************************************************
 * Function:	cmdSetADCSampleTime()
 * Synopsis:	Set the time between taking samples for the 'output to array' routine.
 * 				The value input is in micro-seconds and is between 500 and 100000 uS.
 * Arguments:	char *pData, pointer to command message following unique command identifier.
 * 				The message is an integer between the above limits, inclusively.
 * Retval:		None
 * **************************************************************************************/
void cmdSetADCSampleTime(char *pData)
{
	// local 'auto' variables
	char * pNum = FindNumberInString(pData);
	uint32_t ulNum = atol(pNum);

	if (pNum != NULL)
	{
		// Count the number of decimal places (if any) in the number
		uint8_t u8NumDec = CountDecimalPlaces(pNum);

		//  No decimal places allowed for this value
		if (u8NumDec == 0)			// OK
		{
			// Check that entered number is within permitted range.
			if (ulNum >= 20 && ulNum <= 1000
					)			// OK
			{
				// Save the entry in the ADC module static data
				ADCStoreSampleTime(ulNum);

				// Send 'ACK'
				USARTRequestTx((char *)COMMAND_ACTIONED_RESPONSE, strlen(COMMAND_ACTIONED_RESPONSE));
			}
			else
			{
				// Out of range error
				USARTRequestTx((char *)OUT_OF_RANGE_RESPONSE, strlen(OUT_OF_RANGE_RESPONSE));
			}
		}
		else
		{
			// Too many decimal places
			USARTRequestTx((char *)WRONG_DECIMAL_RESPONSE, strlen(WRONG_DECIMAL_RESPONSE));
		}
	}
	else
	{
		// Badly formatted command
		USARTRequestTx((char *)MALFORMED_COMMAND_RESPONSE, strlen(MALFORMED_COMMAND_RESPONSE));
	}

	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);

}

/**************************************************************************************
 * Function:	cmdSetADCStart()
 * Synopsis:	Start the ADC sampling.
 * Arguments:	char *pData, pointer to command message following unique command identifier.
 * 				Message must be null.
 * Retval:		None
 * **************************************************************************************/
void cmdSetADCStart(char *pData)
{
	// local 'auto' variables
	char * pNum = FindNumberInString(pData);

	if (pNum == NULL)			// no value expected
	{
		// call helper routine to start the ADC sampling
		ADCStart();


		// Send 'ACK'
		USARTRequestTx((char *)COMMAND_ACTIONED_RESPONSE, strlen(COMMAND_ACTIONED_RESPONSE));
	}
	else
	{
		// Badly formatted command
		USARTRequestTx((char *)MALFORMED_COMMAND_RESPONSE, strlen(MALFORMED_COMMAND_RESPONSE));
	}

	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);

}

/**************************************************************************************
 * Function	: cmdGetType
 * Synopsis : Get the waveform Type
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: None
 *****************************************************************************************/
void cmdGetType(char *pData)
{
// Respond with current Waveform Type
	WaveformDescriptor_t Waveform = WFGGetWaveform();

	switch (Waveform.eWaveType)
	{
	case eWTSine:
		sprintf((char *) zCommandResponseBuffer, "Sine\r\n");
		break;
	case eWTSquare:
		sprintf((char *)zCommandResponseBuffer, "Square\r\n");
		break;
	case eWTSawtoothUp:
		sprintf((char *)zCommandResponseBuffer, "SawtoothUp  (Triangle Duty=100%%)\r\n");
		break;
	case eWTSawtoothDown:
		sprintf((char *)zCommandResponseBuffer, "SawtoothDown (Triangle Duty=0%%)\r\n");
		break;
	case eWTTriangle:
		sprintf((char *)zCommandResponseBuffer, "Triangle\r\n");
		break;
	case eWTRectangle:
		sprintf((char *)zCommandResponseBuffer, "Rectangle\r\n");
		break;
	case eWTCustom:
		sprintf((char *)zCommandResponseBuffer, "Custom\r\n");
		break;
	}
	USARTRequestTx((char *)zCommandResponseBuffer, strlen((char *)zCommandResponseBuffer));
	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}

/**************************************************************************************
 * Function	: cmdGetFreq
 * Synopsis : Get the waveform frequency - calculated from Frequency = 1/Period
 * 			  Display in Hz (decimal)
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: None
 *****************************************************************************************/
void cmdGetFreq(char *pData)
{
	// Respond with current waveform frequency
	WaveformDescriptor_t Waveform = WFGGetWaveform();

	// IMPORTANT: to use floating point in sprintf you must configure STM Project Settings.
	sprintf((char *)zCommandResponseBuffer, "%.2f Hz\n", ((1.0f / (float)Waveform.ullPeriod) * (float) ONE_MILLION));
	USARTRequestTx((char *)zCommandResponseBuffer, strlen((char *)zCommandResponseBuffer));
	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}

/**************************************************************************************
 * Function	: cmdGetPeriod
 * Synopsis : Get the waveform period, display in microseconds
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: NoneSpecific command handler
 *****************************************************************************************/
void cmdGetPeriod(char *pData)
{
	// Respond with current waveform period
	WaveformDescriptor_t Waveform = WFGGetWaveform();

	sprintf((char *)zCommandResponseBuffer, "%.0f uSec\r\n", (float)Waveform.ullPeriod);
	USARTRequestTx((char *)zCommandResponseBuffer, strlen((char *)zCommandResponseBuffer));
	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}

/**************************************************************************************
 * Function	: cmdGetDuty
 * Synopsis : Get the waveform proportion used in 'Triangle' and 'Rectangle'.
 * 			  Display as X10, 0 - 1000 = 0-100% and percentage.
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: NoneSpecific command handler
 *****************************************************************************************/
void cmdGetDuty(char *pData)
{
	// Respond with current waveform proportion
	WaveformDescriptor_t Waveform = WFGGetWaveform();

	sprintf((char *)zCommandResponseBuffer, "%d (%.1lf%%)\n", Waveform.usDutyX10, (float)(Waveform.usDutyX10 / 10.0));
	USARTRequestTx((char *)zCommandResponseBuffer, strlen((char *)zCommandResponseBuffer));
	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}

/**************************************************************************************
 * Function	: cmdGetAmp
 * Synopsis : Get waveform amplitude.Offset
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: None
 *****************************************************************************************/
void cmdGetAmp(char *pData)
{
	// Respond with current waveform amplitude.
	WaveformDescriptor_t Waveform = WFGGetWaveform();

	sprintf((char *)zCommandResponseBuffer, "%.0f (%.1f%%)\r\n", Waveform.fAmplitudeX10, (Waveform.fAmplitudeX10 / 10.0));

	USARTRequestTx((char *)zCommandResponseBuffer, strlen(zCommandResponseBuffer));
	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}

/**************************************************************************************
 * Function	: cmdGetOffset
 * Synopsis : Get the current waveform offset
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: None
 *****************************************************************************************/
void cmdGetOffset(char *pData)
{
	// Respond with current waveform amplitude
	WaveformDescriptor_t Waveform = WFGGetWaveform();

	sprintf((char *)zCommandResponseBuffer, "%.0lf%%\r\n", Waveform.fOffsetX1);

	USARTRequestTx((char *)zCommandResponseBuffer, strlen((char *)zCommandResponseBuffer));
	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}

/**************************************************************************************
 * Function	: cmdGetPWM
 * Synopsis : Get the current waveform offset
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: None
 *****************************************************************************************/
void cmdGetPWM(char *pData)
{
	// Respond with current PWM base frequency

	sprintf((char *)zCommandResponseBuffer, "%lu Hz\r\n", PWMGetBaseFrequency());

	USARTRequestTx((char *)zCommandResponseBuffer, strlen((char *)zCommandResponseBuffer));
	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}

/**************************************************************************************
 * Function	: cmdGetNumDMAPoints()
 * Synopsis : Get the current number of DMA Data Points and display
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: None
 *****************************************************************************************/
void cmdGetNumDMAPoints(char *pData)
{
	// Respond with current number of DMA Data Points
	sprintf((char *)zCommandResponseBuffer, "%u points\r\n", DACFetchDMAPoints());

	USARTRequestTx((char *)zCommandResponseBuffer, strlen((char *)zCommandResponseBuffer));
	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}

/**************************************************************************************
 * Function	: cmdGetMaxPeriodOutputtedMicrosecs()
 * Synopsis : Get the current Max Period Manualy Outputted, in microsecs.
 * Args		: none
 * retval	: Max Period Manually Outputted (variable), microsecs
 *****************************************************************************************/
void cmdGetMaxPeriodOutputtedMicrosecs(char *pData)
{
	ulMaxPeriodManuallyOutputtedMicrosecs =  WFGFetchMaxPeriod();

	sprintf((char *)zCommandResponseBuffer, "Max period=%ld uSecs (freq=%6.2f Hz)\r\n",
										ulMaxPeriodManuallyOutputtedMicrosecs,
										1.0e6/ulMaxPeriodManuallyOutputtedMicrosecs);

	USARTRequestTx((char *)zCommandResponseBuffer, strlen((char *)zCommandResponseBuffer));
	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}

/**************************************************************************************
 * Function	:CmdHandlerGetTIM4Period
 * Synopsis : Fetch the Timer4 period (calculated ulClockCount value)
 *			  A helper routine for WFG
 * Args		: none
 * retval	: u16int_t value in ticks
 *****************************************************************************************/
void cmdGetTIM4Ticks(char *pData)
{
	float fTIM4Period, fTIM4Freq, fSysClockPeriod;
	uint32_t ulTIM4Ticks;

	// Evaluate SYS_Clock period
	uint32_t ulSysClockFreq = mainFetchSysClock();
	fSysClockPeriod = 1.0 / (float) ulSysClockFreq;			// seconds

	// Fetch the Tier4 ARR value (TIM4Ticks)
	ulTIM4Ticks = DACFetchTIM4Ticks();

	// Calculate TIMER4 roll-over period
	fTIM4Period = ulTIM4Ticks * fSysClockPeriod;		// seconds
	fTIM4Freq = 1.0F / fTIM4Period;						// Hz

	// Display
	sprintf(zCommandResponseBuffer, "Timer4: Ticks=%ld Period=%6.1f microsec Freq = %6.1f Hz\r\n",
						ulTIM4Ticks, fTIM4Period * 1e6, fTIM4Freq);
	USARTRequestTx((char *)zCommandResponseBuffer, strlen(zCommandResponseBuffer));

	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}


/**************************************************************************************
 * Function	:CmdGetSettings
 * Synopsis : Fetch the three critical values that determine the WFG performance
 * 				and display them.
 * 			  Used as a debugging aid.
 * Args		: none
 * retval	: none
 *****************************************************************************************/
void cmdGetSettings(char *pData)
{
	uint64_t ullMaxPeriod = WFGFetchMaxPeriod();
	float fTIM4Period, fTIM4Freq, fSysClockPeriod;
	uint32_t ulTIM4Ticks;
	bool_t bAuto;

	// Evaluate SYS_Clock period
	uint32_t ulSysClockFreq = mainFetchSysClock();
	fSysClockPeriod = (float)ONE_MILLION / (float) ulSysClockFreq;			// micro-seconds

	// Fetch the Tier4 ARR value (TIM4Ticks)
	ulTIM4Ticks = DACFetchTIM4Ticks();

	// Calculate TIMER4 roll-over period
	fTIM4Period = ulTIM4Ticks * fSysClockPeriod;		// seconds
	fTIM4Freq = (float)ONE_MILLION / fTIM4Period;						// Hz

	// Get waveform Period and Duty
	WaveformDescriptor_t Waveform = WFGGetWaveform();

	// Calculate the waveform frequency from the period
	float fFreq = (1.0f / (float)Waveform.ullPeriod) * (float) ONE_MILLION;		// Hz								// uSec

	// Are we in DMA mode?
	bool_t DMAMode = !(Waveform.ullPeriod >= ullMaxPeriod);

	// Fetch number of DMA Data Points
	uint16_t u16NumDMAPoints = DACFetchDMAPoints();

	// Determine the waveform Type
	char zWaveformType[16] = "";
	switch (Waveform.eWaveType)
	{
		case eWTSine:			strcpy(zWaveformType, "Sine");			break;
		case eWTRectangle:		strcpy(zWaveformType, "Rectangle");		break;
		case eWTTriangle:		strcpy(zWaveformType, "Triangle");		break;
		case eWTSquare:			strcpy(zWaveformType, "Square");		break;
		case eWTSawtoothUp:		strcpy(zWaveformType, "SawtoothUp");	break;
		case eWTSawtoothDown:	strcpy(zWaveformType, "SawtoothDown");	break;
		case eWTCustom:			strcpy(zWaveformType, "Custom");		break;
		default:				strcpy(zWaveformType, "Unknown");
	}

	// Retrieve the Auto flag
	bAuto = WFGFetchAuto();

	// Display settings
	sprintf(zCommandResponseBuffer, "SysClock=%3.0fMHz, Type=%s, Duty=%3.1f%%\r\n"
									"MaxPeriod=%8.1f usecs, DMAPoints=%d\r\n"
									"WaveFreq=%6.1f Hz, WavePeriod=%6.1f usec\r\n"
									"Timer4 ticks=%ld, Timer4Freq=%6.1f, Timer4 is %s\r\n"
									"DMAOn=%s  Auto=%s\r\n",
						(float)ulSysClockFreq / ONE_MILLION, zWaveformType, ((float)Waveform.usDutyX10) / 10,
						(float)ullMaxPeriod, u16NumDMAPoints,
						fFreq, (float)ONE_MILLION / fFreq,
						ulTIM4Ticks, fTIM4Freq, (TIM4->CR1 & TIM_CR1_CEN)?"enabled":"disabled",
						DMAMode?"On":"Off", bAuto?"On":"Off") ;
	USARTRequestTx((char *)zCommandResponseBuffer, strlen(zCommandResponseBuffer));

	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}

/********************************************************************************t******
 * Function	: cmpGetSysClock
 * Synopsis : Display the System Clock in MHZ.
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: None
 *****************************************************************************************/
void cmdGetSysClock (char *pData)
{
	uint32_t ulSysClockFreq = mainFetchSysClock();
	sprintf(zCommandResponseBuffer, "System Clock Frequency=%d MHz\r\n", (uint16_t)(ulSysClockFreq / ONE_MILLION));
	USARTRequestTx((char *)zCommandResponseBuffer, strlen(zCommandResponseBuffer));

	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}

/**************************************************************************************
 * Function	: cmpGetAuto
 * Synopsis : Display the Auto setting bool_t -> on/off.
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: None
 *****************************************************************************************/
void cmdGetAuto (char *pData)
{
	bool_t bAuto;

	bAuto = WFGFetchAuto();
	sprintf(zCommandResponseBuffer, "Auto is \'%s\'\r\n", bAuto ? "on" : "off");
	USARTRequestTx((char *)zCommandResponseBuffer, strlen(zCommandResponseBuffer));

	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}

/*************************************************************************************
 * Function:	cmdGetADCTemperature()
 * Synopsis:	Retrieve and display the M4 chip temperature.
 * Arguments:	char *pData, pointer to command message following unique identifier
 * 				  the message pointed to must be null.
 * 	Retval:		None
 **********************************************************************************/
void cmdGetADCTemperature(char *pData)
{
	float fADCTemperature;

	fADCTemperature = ADCFetchChipTemp();
	sprintf(zCommandResponseBuffer, "Temperature is %4.1f degC\r\n", fADCTemperature);
	USARTRequestTx((char *)zCommandResponseBuffer, strlen(zCommandResponseBuffer));

	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);

}

/*************************************************************************************
 * Function:	cmdGetADCFilter()
 * Synopsis:	Retrieve the smoothing filter parameter from ADC.c module static
 * 				   data and display it.
 * 	Arguments:	pointer to parameter on commaand line; is NULL here
 * 	RetVal:		None
 *************************************************************************************
 *************************************************************************************/
void cmdGetADCFilter(char *pData)
{
	uint16_t usFilter;

	usFilter = ADCFetchFilter();
	sprintf(zCommandResponseBuffer, "ADC Filter averaging parameter is %d, "
									"equivalent smoothing factor is %5.3f\r\n",
									usFilter, 1.0f / usFilter);
	USARTRequestTx((char *)zCommandResponseBuffer, strlen(zCommandResponseBuffer));

	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);


}
/*************************************************************************************
 * Function:	cmdGetADCStatus()
 * Synopsis:	Retrieve and display the status of the ADC sampling,
 * 				   either Sampling or Finished.
 * Arguments:	char *pData, pointer to command message following unique identifier
 * 				  the message pointed to must be null.
 * 	Retval:		None
 **********************************************************************************/
void cmdGetADCStatus(char *pData)
{
	char cStatus;		// TRUE=Sampling, FALSE=Finished
	char zADCStatusMsg[25];

	// Call helper function to determine status
	cStatus = ADCFetchStatus();

	// Set display string
	switch (cStatus)
	{
		case 'N':
			strcpy(zADCStatusMsg, "Not running");
			break;
		case 'C':
			strcpy(zADCStatusMsg, "Still converting");
			break;
		case 'F':
			strcpy(zADCStatusMsg, "Finished");
			break;
		default:
			strcpy(zADCStatusMsg, "Error: incorrect status");
	}

	sprintf(zCommandResponseBuffer, "Status is '%s'\r\n", zADCStatusMsg);
	USARTRequestTx((char *)zCommandResponseBuffer, strlen(zCommandResponseBuffer));

	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}
/*************************************************************************************
 * Function:	cmdGetADCSingleReading()
 * Synopsis:	Fetch a single reading from the ADC results array and display the content.
 * 				   in ADC units (0 to 4095).
 * Arguments:	char *pData, pointer to command message following unique identifier
 * 				  the message pointed to must be an integer between 0 and ADC_ARRAY_SIZE.
 * 	Retval:		None
 **********************************************************************************/
void cmdGetADCSingleReading(char *pData)
{
	// local 'auto' variables
	char * pNum = FindNumberInString(pData);
	uint32_t ulNum = atol(pNum);
	uint32_t ulADCElapsedTime;
	uint32_t ulADCAmplitude;
	// static data
	static int i;


	if (pNum != NULL)
	{
		// Count the number of decimal places (if any) in the number
		uint8_t u8NumDec = CountDecimalPlaces(pNum);

		//  No decimal places allowed for this value
		if (u8NumDec == 0)			// OK
		{
			// Check that entered number is within permitted range.
			if (ulNum >= 0 && ulNum <= ADC_ARRAY_SIZE - 1)			// OK
			{
				// Save the entry in the static data
				i = ulNum -1;

				// Fetch the two results from the ADC array
				ADCFetchArrayItem(i, &ulADCElapsedTime, &ulADCAmplitude);

				// Display two result lines
				sprintf(zADCResults, "Elapsed time  = %ld\r\n"
									 "ADC Amplitude = %ld\r\n",
									 ulADCElapsedTime,
									 ulADCAmplitude);
				USARTRequestTx((char *)zADCResults, strlen(zADCResults));
			}
			else
			{
				// Out of range error
				USARTRequestTx((char *)OUT_OF_RANGE_RESPONSE, strlen(OUT_OF_RANGE_RESPONSE));
			}
		}
		else
		{
			// Too many decimal places
			USARTRequestTx((char *)WRONG_DECIMAL_RESPONSE, strlen(WRONG_DECIMAL_RESPONSE));
		}
	}
	else
	{
		// Badly formatted command
		USARTRequestTx((char *)MALFORMED_COMMAND_RESPONSE, strlen(MALFORMED_COMMAND_RESPONSE));
	}

	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);

}
/*************************************************************************************
 * Function:	cmdGetADCSampleCycles()
 * Synopsis:	Retrieve and display the sample time setting of the IN4 channel.
 * Arguments:	char *pData, pointer to command message following unique identifier
 * 				  the message pointed to must be null.
 * 	Retval:		None
 **********************************************************************************/
void cmdGetADCSampleCycles(char *pData)
{
	uint16_t u16ADCSampleCycles;		// as number of cycles


	// Call helper function to determine sample time
	u16ADCSampleCycles = ADCFetchSampleCycles();

	sprintf(zCommandResponseBuffer, "Sample Cycles are %d\r\n", u16ADCSampleCycles);
	USARTRequestTx((char *)zCommandResponseBuffer, strlen(zCommandResponseBuffer));

	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}

/*************************************************************************************
 * Function:	cmdGetADCSampleTime()
 * Synopsis:	Retrieve and display the time (in uS) between ADC samples.
 * Arguments:	char *pData, pointer to command message following unique identifier
 * 				  the message pointer is ignored
 * 	Retval:		None
 **********************************************************************************/
void cmdGetADCSampleTime(char *pData)
{
	uint32_t ulADCSampleTime;		// as number micro-seconds

	// Call helper function to determine sample time
	ulADCSampleTime = ADCFetchSampleTime();

	sprintf(zCommandResponseBuffer,
			"Sample Time is %ld (uS); equivalent sample frequency is %5.1f Hz\r\n",
			ulADCSampleTime, ((float) ONE_MILLION / ulADCSampleTime));
	USARTRequestTx((char *)zCommandResponseBuffer, strlen(zCommandResponseBuffer));

	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);

}
/*************************************************************************************
 * Function:	GetADC data()
 *  * Synopsis:	Retrieve and display the ADC data array generated from ADC channel IN4.
 * 				The array is fetched from ADC.c
 * 				The array holds an elapsed time (in uS) and the ADC count.
 * Arguments:	char *pData, pointer to command message following unique identifier
 * 				  the message pointed to must be null.
 * 	Retval:		None
 **********************************************************************************/
void cmdGetADCData(char *pData)
{
	// Auto variables
//	uint16_t usADCElapsedTime;
	uint32_t ulADCAmplitude;
	bool_t bTxDone;
	// Static variables
	static uint32_t ulADCArrayIndex = 0;
	static uint16_t usTxCount = 0;
	static uint32_t ulADCCumulativeElapsedTime;
	static uint32_t ulADCPrevCumulativeElapsedTime = 0;
	static uint32_t ulADCSampleElapsedTime;
	static bool_t bFTT = TRUE;

	if (pData != NULL)		// No parameter permitted
	{
		// Check if previous message has completed
		bTxDone = USARTTxRequestComplete();
		if ( ! bTxDone)
		{
			usTxCount++;		// debug
			return;
		}

		// Fetch next ADC Data item
		ADCFetchArrayItem(ulADCArrayIndex, &ulADCCumulativeElapsedTime, &ulADCAmplitude);
		// Calculate an initial value of the Previous Cumulative Elapsed Time
		if (bFTT)
		{
//			uint16_t usSampleTime = ADCFetchSampleTime();		// Default: 30uSec
			ulADCPrevCumulativeElapsedTime = ulADCCumulativeElapsedTime;
			bFTT = FALSE;
		}
		// Calculate sample elapsed time
		ulADCSampleElapsedTime = ulADCCumulativeElapsedTime - ulADCPrevCumulativeElapsedTime;

		// Format and display
		sprintf(zADCResults, "%ld, %ld, %ld, %ld\r\n", 					// '.csv' format
				ulADCArrayIndex, ulADCCumulativeElapsedTime, ulADCSampleElapsedTime, ulADCAmplitude);

		// for next iteration
		ulADCPrevCumulativeElapsedTime = ulADCCumulativeElapsedTime;

		WFGStoreMessageWaitingFlag(TRUE);

		while (! USARTTxRequestComplete())
		{
			return;
		}

		USARTRequestTx((char *)zADCResults, strlen(zADCResults));

		// Next item
		ulADCArrayIndex++;
		if (ulADCArrayIndex >= ADC_ARRAY_SIZE)		// Check for end of array
		{
			// Reset re-entry counter for next invocation
			ulADCArrayIndex = 0;
			ulADCCumulativeElapsedTime = 0;
			usTxCount = 0;
			CommandFinished();
		}	// End of all .csv lines
	}
	else
	{
		// Badly formatted command
		USARTRequestTx((char *)MALFORMED_COMMAND_RESPONSE, strlen(MALFORMED_COMMAND_RESPONSE));
	}


	WFGStoreMessageWaitingFlag(TRUE);
}
/**************************************************************************************
 * Function	: cmpHelp
 * Synopsis : Display help
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: None
 *****************************************************************************************/

void cmdHelp(char *pData)
{
	static uint16_t u16CommandIndex;


	// Transmit another command detail?
	if (u16CommandIndex < sizeof(CommandTable) / sizeof(CommandFormat_t))
	{
		// Can we commit next command detail?
		const char *pStr = CommandTable[u16CommandIndex].zHelpText;
		if (USARTRequestTx((char *)pStr, strlen(pStr)))
		{
			// Transmission underway, set up for next
			do
			{
				u16CommandIndex++;
				if (u16CommandIndex >= sizeof(CommandTable) / sizeof(CommandFormat_t))
				{
					// All commands exhausted
					u16CommandIndex = 0;
					CommandFinished();
				}
			} while (CommandTable[u16CommandIndex].bShowInHelp == FALSE);
		}
		// else - come back here to go again
	}

	// Finished
//	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}

/**************************************************************************************
 * Function	:cmdHandleUnknownCommands
 * Synopsis : Handle any unknown commands
 * Args		: char *pData, pointer to command message following unique identifier
 * retval	: None
 *****************************************************************************************/
void cmdHandleUnknownCommand(char *pData)
{
	USARTRequestTx((char *)UNKNOWN_COMMAND_RESPONSE, strlen(UNKNOWN_COMMAND_RESPONSE));
	CommandFinished();
	WFGStoreMessageWaitingFlag(TRUE);
}

//   End of CommandHandler.c source file
