/*************************************************************************
 * Project	:		WaveformGenerator
 * File	:			LED.c
 * Synopsis	:		Provides functionality for the LED peripherals
 * Arguments	:	LEDTimeStamp
 * Retval	:		none
 * ***********************************************************************
 * Further notes can go here                               *****/

/******************************************************************
 * Required header files                               */
#include "stm32f429xx.h"
#include "SysTick.h"
#include "GlobalDefs.h"
#include "LED.h"

/* GPIO pins for LEDs on Port G13 and G14 */
#define Pin13           (1 << GPIO_ODR_OD13_Pos)
#define Pin14           (1 << GPIO_ODR_OD14_Pos)
#define GREEN_LED_PIN   Pin13
#define RED_LED_PIN     Pin14


/*******************************************************************
 * Local-only definitions           */

/******************************************************************
 * Enumerations          *******/

/*****************************************************************
 * Structure types                    **/

/*******************************************************************
 * Global variable references              ***/
 uint64_t ullLEDTimeStamp;

/*****************************************************************
 * Local-only variable declarations            **********/

/****************************************************************
 * Local-only function prototypes            ********/

/****************************************************************
 * Function	:   LEDInit
 * Synopsis	:	Initialise the LED peripherals and timestamp
 * Arguments:	none
 * Retval	:	none
 * ****************************************************************/

void LEDInit (uint64_t LEDTimeStamp)
{
	ullLEDTimeStamp = LEDTimeStamp;
	return;
}

/****************************************************************
 * Function	:		LEDFlash
 * Synopsis	:	Flash the LEDs in anti-phase at 1Hz
 * Arguments:	timestamp
 * Retval	:	none
 * ****************************************************************/
void LEDFlash (void)
{
	//Test for 1 sec flash frequency, 1Hz
	uint64_t x = SysTickElapsedMicroseconds(ullLEDTimeStamp);
	if(x > ONE_MILLION / 2)
	{
		// Update Timestamp count
		ullLEDTimeStamp	+= SysTickMicrosecondsToCounts(ONE_MILLION / 2);

		// Toggle the red and green LEDs in anti-phase
//		GPIOG->ODR ^= (RED_LED_PIN | GREEN_LED_PIN);
		// debug - toggle only the Green lED
		GPIOG->ODR ^= GREEN_LED_PIN;
	}
}

/****************************************************************
 * Function	:	LEDStoreLEDTimeStamp
 * Synopsis	:	Reset the ullLEDTimeSta\mp value.
 * 				A helper function used when the program is reset.
 * Arguments:	timestamp
 * Retval	:	none
 * ****************************************************************/
void LEDStoreTimeStamp (uint64_t ullNewTimeStamp)
{
	ullLEDTimeStamp = ullNewTimeStamp;

}   	// end of LEDFlash function
