/**************************************************************************
 * Project			: WaveformGenerator
 * File           	: PWM.c
 * Author         	: Phil White
 * Synopsis       	: This source module adds Pulse Width Modulation
 * 					    functionality using Timer2.
 **************************************************************************
 *	Further notes can go here
 *
 *
 *************************************************************************/

/********************************************
 * Required header files			*/
#include "GlobalDefs.h"
#include "stm32f429xx.h"
#include "main.h"
#include "PWM.h"
#include "CommandHandler.h"

/*******************************************************************/
/* local-only definitions   */

/*****************************************************************************
*  Enumerations  */

/***************************************************************************
 * structure types  *****/

/************************************************************************
 * Global Variable references   */


/********************************************************************88
 * local-only static variable declarations */
uint32_t ulPWMConfiguredFrequency;

/****************************************************************
 *  Function	: PWMInit()
 * Synopsis		: Initialises the PWM functionality of Timer2
 * arguments	: PWM pulse repetition frequency
 * retval		: none
 * ****************************************************************/
void PWMInit (uint32_t ulPWMFrequency)
{
	// Disable the peripheral as we may be reinitialising.
	RCC->APB1ENR &= ~RCC_APB1ENR_TIM2EN;
	TIM2->CR1 = TIM2->ARR = TIM2->CCMR1 = TIM2->CNT = TIM2->CCER = TIM2->CCER = 0;

	// Fetch System Clock value
	uint32_t ulSysClockFreq = mainFetchSysClock();

	// Note the configured frequency in module storage
	ulPWMConfiguredFrequency = ulPWMFrequency;

	// Timer2 configuration, channel 1
	// enable the timer clock
	RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;

	// Note: no prescaler

	// Set the auto-reload value - set for 100kHz
	TIM2->ARR = (ulSysClockFreq / ulPWMFrequency) - 1;

	// Set PWM mode 1 = '110' = PWM mode;
	// set bit0 = 0, set bits 1 and 2 = 1
	TIM2->CCMR1 &= ~TIM_CCMR1_OC1M_0;
	TIM2->CCMR1 |= TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2;

	// Initialise the counter to zero
	TIM2->CNT = 0;

	// Enable PWM on channel 1
	TIM2->CCER |= TIM_CCER_CC1E;

	// Set duty cycle to zero until set otherwise
	TIM2->CCR1 = 0;

	// Start timer with auto-preload enabled
	TIM2->CR1 |= TIM_CR1_CEN;

}
		// *****   end of PWMInit() function   *****


/**************************************************************
 *  Function	: PWMSetDutyX10()
 * Synopsis		: Set the duty cycle of the PWM generator to the
 * 				  passed-in value converted to clock cycles.
 * 				  This value is in tenths of a percent resolution.
 * 				  i.e. value=123 --> 12.3%
 * arguments	: PWM duty cycle, 0 - 100.0%, 0.1% granularity
 * retval		: none.
 * ************************************************************/

void PWMSetDutyCycleX10 (uint16_t usNewDemandX10)
{
	// Fetch System Clock value
	uint32_t ulSysClockFreq = mainFetchSysClock();

	// Check and limit the duty cycle requested
	if (usNewDemandX10 > 1000)
	{
		usNewDemandX10 = 1000;
	}
	// No need to check < 0 since value is unsigned

	// Calculate number of clock cycles in PWM cycle
	uint32_t ulClockCycles =
					(ulSysClockFreq / ulPWMConfiguredFrequency) - 1;

	// Set the required duty cycle in clock cycles
	TIM2->CCR1 = (ulClockCycles * usNewDemandX10) / ONE_THOUSAND;

}   // end of PWMSetDutyX10() function

/**************************************************************
 *  Function	: PWMGetBaseFrequency()
 * Synopsis		: Gets the current PWM base frequency.
 * 				  Helper function called from CommanfHandler module.
 * arguments	: None
 * retval		: Base frequency (uint32_t) Hz
 * ************************************************************/
uint32_t PWMGetBaseFrequency(void)
{
	return ulPWMConfiguredFrequency;
}

// end of PWM.c source file
