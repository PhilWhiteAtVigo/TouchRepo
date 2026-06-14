/************************************************************************
 * Project:		Waveform Generator
 * File:		SysTick.c
 * Author:		Phil White
 * Synopsis:	Implements SysTick functionality.
 * 				Adds some helper routines to implement time measurements.
 * 				Uses SysTick and helper routines to flash the LEDs at 1Hz.
 *
 *
 *
 **************************************************************************/

/***********************************************************************8
 * Further notes can go here
 *
 */
/************************************************************************/

/***********************************************************************
 * Required header files		****/
#include <stdint.h>

#include "GlobalDefs.h"
#include "SysTick.h"
#include "stm32f429xx.h"
#include "core_cm4.h"
#include "main.h"



/******************************************************************************
 * local-only definitions		****/

/****************************************************************************
 * GPIO pins in use
 * PG13		green LED
 * PG14		red LED
 * PC9		HCLK out		*******/

/********************************************************************************
 * Enumerations      ***********/

/*********************************************************************************
 * Structure type			*************/

/*********************************************************************************
 * Global variable references			****/


/******************************************************************************
 * static variable declarations  ***/

uint64_t ullSysTickIRQCount = 0;	// counts number of SysTick interrupts
									//   i.e. each sysTick counter roll-over

/***************************************************************************
 * local function prototypes  */



 /**************************************************************************
 * function:		SysTickHandler()
 * Synopsis:		Interrupt handler routine for SysTick
 * 					Called each time the SysTick counter counts down to zero
 * argument:		none
 * retval:			none
**************************************************************************/
 void SysTick_Handler (void)
{
	 // increment the SysTick interrupt count
	 ullSysTickIRQCount++;
}

 /************************************************************************
  * Function:		SysTickInit()
  * Synopsis:		Initialisation for SysTick
  * arguments:		none
  * retval:			none
  * ************************************************************************/
void SysTickInit (void)
 {
	 uint32_t ulSysClockFreq;
	 // Initialise IRQ Interrupt count
	 ullSysTickIRQCount = 0;			 	// defined static, already initialised

	 // Initialise the SysTick interrupt
	 ulSysClockFreq = mainFetchSysClock();
	 SysTick_Config (ulSysClockFreq / 1000);		// 72,000 or 180,000 ticks per interrupt
 }

 /***************************************************************************
  * Function:		SysTickGetTimestamp()
  * Synopsis:		Supply high-resolution timestamp from SysTick
  * arguments:		none
  * retval:			none
  * *************************************************************************/
 uint64_t SysTickGetTimeStamp (void)
 {
	 uint64_t ullNewCount;
	 uint32_t ulInterruptFlag;		// the interrupt-fired flag

	 // Clear the count flag in SysTick_CTRL by reading the SysTick_CTRL
	 //		register. The assignment is superfluous.
	 ulInterruptFlag = SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk;

	 // Monitor the calculation and do again if SysTick interrupt occurred
	 do
	 {
		 // Calculate the number count already
		 ullNewCount = (uint64_t)(ullSysTickIRQCount * SysTick->LOAD);

		 // Factor in the current count-down timer register value
		 ullNewCount += (SysTick->LOAD - SysTick->VAL);

		 // Test if an interrupt occurred during the above calculation, repeat
		 //		calculation, if so.
		 // Reading SysTick_CTRL clears the Count Flag
		 ulInterruptFlag = SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk;
	 } while (ulInterruptFlag);

	 return ullNewCount;
}

 /************************************************************************
  * Function:		SysTickElapsedMicroseconds()
  * Synopsis:		Calculate the elapsed time (in usec) since the start
  * 				  in counts and convert to microseconds
  * arguments:		start timestamp
  * retval:			elapsed time since start in microseconds
  * ********************************************************************/
 uint64_t SysTickElapsedMicroseconds (uint64_t ullStartTimestamp)
 {
	 uint32_t ulSysClockFreq;
	 // Fetch the System Clock value.
	 ulSysClockFreq = mainFetchSysClock();

	 // Get the latest count
	 int64_t ullElapsedCount = SysTickGetTimeStamp();

	 // Subtract the Start count from the latest value
	 ullElapsedCount -= ullStartTimestamp;

	 // Convert count to microseconds
	 uint64_t ullMicroSeconds =
			 (uint64_t)(ullElapsedCount / (ulSysClockFreq / ONE_MILLION));

	 return ullMicroSeconds;
}

/********************************************************************
 * Function:		SysTickMicrosecondsToCount()
 * Synopsis:		Return the count equivalent of the microsecond
 * 					  value passed in
 * arguments:		microseconds
 * retval:			`equivalent count
 * *********************************************************************/
 uint64_t SysTickMicrosecondsToCounts (uint64_t ullMicroseconds)
 {
	 // Fetch System Clock value
	 uint32_t ulSysClockFreq = mainFetchSysClock();

	 return (uint64_t)(ullMicroseconds * (ulSysClockFreq / ONE_MILLION));
 }

 /***********************************************************************
  * Function:		SysTickPeriod()
  * SDynopsis:		Calculate the elapsed time between counts and convert to
  * 				  microseconds
  * arguments:		start count, finish count
  * retVal:			period in microseconds
  * **********************************************************************/
 uint64_t SysTickPeriodMicroseconds (uint64_t ullStartCount, uint64_t ullFinishCount)
 {
	 // local variables
	 uint64_t ullElapsedCount, ullMicroseconds;

	 // Fetch System Clock value.
	 uint32_t ulSysClockFreq = mainFetchSysClock();

	 // Subtract the start count from the finish count
	 ullElapsedCount = (ullFinishCount - ullStartCount);

	 // Convert to microseconds
	 ullMicroseconds =
			 (uint64_t)(ullElapsedCount /(ulSysClockFreq / ONE_MILLION));

	 return ullMicroseconds;

 }

// End of source file SysTick.c
