/************************************************************************
 * Project:		Waveform Generator - Standard Waveforms -DMA
 * File:		main.c
 * Author:		Phil White
 * 				This version of the project provides basic UART functionality.
 * 				Characters received from a terminal are echoed back.
 * 				The previous version of this program used USART interrupts but
 * 				here the transfers are made by Direct Memory Access (DMA).
 *				Feb-2024 Functionality for a Command Handler via PC/STLink
 *				   allows users to enter and view control parameters.
 *				   The generation of an array of waveform values is introduced
 *				   and the update of the DAC is via DMA, triggered by a Timer.
 *				   The switch-over depends on a fixed period constant (MAX_PERIOD_MANUALLY_OUTPUTTED_uSEC).
 *				Apr/Jun-2024 Extra commands are added and the switch-overer from software
 *				   generation to DMA update is determined via a look-up table that
 *				   sets the switch-over period value. This 'Auto' feature can turned on and off.
 *				   The contents of the look-up table were determined by experiment.
 *				Jun-2024 The System Clock frequency can be set to either 72MHz or 180MHz and
 *				this feature is incorporated into the look-up table.
 *
 * 				The multi-waveform generator continues to work
 *
 *				The green LEDs is flashed at 1Hz. The red LED now indicated that the DMA
 *				   generation method is in use.
 *
 *				   Commit of this version  17-Aug-2024
 *
 *				   Added code for Digital Input processing (no interrupt) in 3 commits, last commit 15-Jan-2025
 *				   Altered code to use interrupts, committed 25-Jan-2025.
 *				   Added functionality for ADC in ADC.c.   Changed ADC.c to use DMA (challenge).
 ****************************************************************/
#include <stdio.h>
#include <math.h>
#include <string.h>

#include "stm32f429xx.h"
#include "GlobalDefs.h"
#include "SysTick.h"
#include "main.h"
#include "PWM.h"
#include "USART.h"
#include "DAC.h"
#include "WaveformGenerator.h"
#include "CommandHandler.h"
#include "DigitalInputs.h"
#include "I3GGyro.h"
#include "Touch.h"
#include "LM75a.h"
#include "SPI_IO.h"
#include "I2C_IO.h"
#include "ADC.h"
#include "LED.h"
#include "FPU.h"

// Define parameters used
#define MAX_PWM 		1000			// 100%
#define MIN_PWM 		0				// 0%
#define MAX_DAC 		10000			// set DAC max @100%
#define MIN_DAC 		0				// set DAC min@ 0%
#define DAC_STEP		5				// Adjust DAC value by 0.05% each RAMP_INTERVAL
/**********************************/
/*Enumerations*/

/**********************************/

/*Structure Types*/
/**********************************/

/*Global Variable References  */
// This setting defines the default SysClock
uint32_t u32SysClock = SYS_CLOCK_FREQ_72MHz;		// System Clock in Hz
//uint32_t u32SysClock = SYS_CLOCK_FREQ_180MHz;		// System Clock in Hz
// Declare the internal bus clock frequencies
uint32_t ulAHBClock;
uint32_t ulAPB1Clock;
uint32_t ulAPB2PeriphClock;
uint32_t ulAPB2TimerClock;
/**********************************/

/*Local Only variable declarations*/
static uint64_t ullTimeStamp;

/* Local Function advance declaration Prototypes */
void InitialiseMicro(void);
void InitialiseGPIO(void);
void InitialiseExternalClock(void);
void InitialiseClockOutput(void);

// Create a Waveform structure
WaveformDescriptor_t Waveform;

// *****  Instantiate an SPI instance and handle for SPI5 *****
//   The data is stored here
SPI_HandleTypeDef sSPI5;
// To instantiate other SPI peripherals, add declarations here -
//		SPI_HandleTypeDef  sSPIx;		// x 1, 3 or 4; 2 and 6 not available

// *****  Instantiate two I2C instances for I2C3 *****
// The first for the Touch Screen device
I2C_HandleTypeDef sI2CTouch;
// The second for the LM75a (temperature) device
I2C_HandleTypeDef sI2CLM75a;

/*************************************************************************
 * Function:	main()
 * Synopsis:	Program entry point
 *				Initialises all required hardware.
 *				Sweeps DAC and PWM up and down with SysTick-timed loop.
 *				Generates various standard waveforms.
 *				Receives message from external terminal over UART serial
 *				 link and echoes the (upper-cased) message back over the
 *				 same link.  In this version of the program DMA is used
 *				 instead of interrupts.
 *				Flashes green LED at 1Hz.
 * arguments:	none
 * retval:		none
 **************************************************************************/
int main(void) {
	// Instantiate a local waveform data structure

	// Initialise the system clocks and GPIOs	InitialiseMicro();
	InitialiseMicro();

	// Initialise  loop timing
//	GPIOA->ODR &= ~GPIO_ODR_OD8;
//	GPIOF->ODR &= ~GPIO_ODR_OD9;

	// Loop forever
	while (1) {
		//		// Start timing of main loop on pin PA8; half wave period
		//		GPIOA->ODR |= GPIO_ODR_OD8;		// set test pin PA8 high
		//		for (int x=0; x<5; x++) __NOP();		// widen pulse
		//		GPIOA->ODR &= ~GPIO_ODR_OD8;		// set test pin PA8 low

		// Start timing of main loop on pin PF8; half wave period
		GPIOF->ODR |= GPIO_ODR_OD8;		// set test pin PF8 high
		for (int x=0; x<20; x++) __NOP();		// widen pulse
		GPIOF->ODR &= ~GPIO_ODR_OD8;		// set test pin PA8 low


		// Update outputs
		WFGUpdateOutputs();

		// Process any USART input from Command Handler
		//   or WFGUpdateOutputs
		USARTProcess();

		// Run the command handler
		CommandHandlerRun();

		// Run the Digital Inputs handler
//		DIProcess();

		// Run the ADC conversion
//		ADCRun();

		// Run the Gyro read/integrate routine
//		GyroRun(&sSPI5);

		// Run the TouchScreen routine
//		TouchProcess(&sI2CTouch);

		// Measure temperature using external LM75a chip via I2c
	//	LM75aRun(&sI2CLM75a);

		// Flash LEDs
//		LEDFlash();		// disabled for testing DigitalInputs, which use on-board LEDs

		//		// End timing of main loop on pin PA8; half wave period
		//		GPIOA->ODR &= ~GPIO_ODR_OD8_Msk;		// set test pin PA8 low
		//		for (int x=0; x<5; x++) __NOP();		// widen pulse
		//		GPIOA->ODR |=  GPIO_ODR_OD8_Msk;		// set test pin PA8 high

		// End timing of main loop on pin PF8; half wave period
//		GPIOF->ODR |= GPIO_ODR_OD8_Msk;			// set test pin PF8 high
//		for (int x=0; x<20; x++) __NOP();		// widen pulse
//		GPIOF->ODR &= ~GPIO_ODR_OD8_Msk;		// set test pin PF8 low

	}			// end of 'forever' loop
}

/**************************************************************************
 / Function:	InitialiseMicro()
 * Synopsis:	Set up clock, set up GPIOs.
 * 				Initialise the PWM, set up the DAC
 * arguments:	none
 * retval: 		none
 ***************************************************************************/
void InitialiseMicro(void) {
	//Initialise External Clock
	InitialiseExternalClock();

	//Initialise the Ports
	InitialiseGPIO();

	// initialise the MCO2 clock output on PC9
//	InitialiseClockOutput();

	//Initialise the system interrupt
	SysTickInit();

	// Initialise the LEDFlash task
	LEDInit(ullTimeStamp);			// initialise to 0

	// Initialise the PWM (TIM2) and set the PRF
	PWMInit(PWM_PRF);

	//Initialise DAC Output
	DACInit();

	//Initialise the DAC start value to 0
	DACSetOutputX100(MIN_DAC);

	//set the PWM start duty cycle to 0%
	PWMSetDutyCycleX10(0);

	// Enable the floating point unit (FPU)
	SCB->CPACR |= (FPU_CP10_FULL | FPU_CP11_FULL);

	// Initialise USART1
	//USARTInit(BAUD_RATE_DEFAULT_2M);		// Set baud rate to 2000000 bits/sec
	USARTInit(BAUD_RATE_DEFAULT_115K2);		// Set baud rate to 2000000 bits/sec

	//Set up initial values in the Waveform structure
	WFGInitialise(&Waveform);

	//Initialise the starting waveform
	WFGSetInitialWaveform(Waveform);

	// Initialise the ADC module - moved to here from ADCRun() in ADC.c
//	ADCInit();
//
//	// Initialise the MEMS Gyro chip
//	// The data structure sSPI5 was instantiated in the static data of this source module
//	sSPI5.Instance = (SPI_TypeDef *) SPI5;
//	GyroInit((SPI_HandleTypeDef*) &sSPI5);
//	// ***** To initialise other SPIs -
//	//	add code:
//	//		sSPIx.Instance = (SPI_typeDef &*) SPIx;		// x 1, 3,4 or 5
//	//		GyroInit((SPI_HandleTypeDef *) &sSPIx;
//
//	//***  Set up two I2C device handles  *************
//	// Set up initialisation of the Touch Screen I2C peripheral (I2C3)
//	// The data structure sI2C was instantiated in the static data of this source module
//	sI2CTouch.Instance = (I2C_TypeDef *) I2C3;
//	sI2CTouch.Init.BusMode			=  I2C_CCR_MODE_Sm;		   	   // Specifies if I2C or SMB bus
//	sI2CTouch.Init.ClockSpeed		 =	ONE_HUNDRED_THOUSAND;		   // Specifies the clock frequency, Hz.
//	sI2CTouch.Init.DutyCycle	 	=	I2C_CCR_DUTYCYCLE_2;   		   // Specifies the I2C standard mode duty cycle, 2 or16/9.
//	sI2CTouch.Init.OwnAddress1	 	=	I2C_OAR1_NOTSLAVE; 			   // Specifies the first device own address.
//	sI2CTouch.Init.AddressingMode 	=	I2C_ADDRESSINGMODE_7BIT;   	   // Specifies if 7-bit or 10-bit addressing mode is selected.
//	sI2CTouch.Init.DualAddressMode 	=	I2C_OAR2_DUALADDRESS_DISABLE;  // Specifies if dual addressing mode is selected.
//	sI2CTouch.Init.OwnAddress2    	=	I2C_OAR2_NOTSLAVE; 			   // Specifies the second device own address if dual addressing mode is selected
//	sI2CTouch.Init.GeneralCallMode 	=	I2C_CR1_GENERALCALL_DISABLE;   // Specifies if general call mode is selected (slave).
//	sI2CTouch.Init.NoStretchMode	=	I2C_CR1_NOSTRETCH_DISABLE;	   // Specifies if nostretch mode is selected (slave).
//	sI2CTouch.u32ErrorCode 		 	= 0;							   // ops above set ErrorCode to 32; reset	  sI2CTouch.u8DevAddr			 =  STMPE811_DEVICE_ADDRESS;      // I2C Target slave device address
//	sI2CTouch.u8CmdReg			 	= 0;							   // I2C Target memory address
//	sI2CTouch.u16MemAddrSize		= 0;
//	sI2CTouch.u32EventCount		  	= 0;	   // I2C Event counter
//
//	// Point BuffPtrs to actual Tramsmit receive buffer memory
//	sI2CTouch.pRxBuffPtr = sI2CTouch.u8RxBuff;
//	sI2CTouch.pTxBuffPtr = sI2CTouch.u8TxBuff;
//
//	// Majority of initialisation is sharedd by both handles.
//	memcpy(&sI2CLM75a, &sI2CTouch, sizeof(sI2CTouch));
//
//	// Initialise the Touch Screen I2C peripheral
//	I2CInit((I2C_HandleTypeDef *) &sI2CTouch);
//
//	// Initialise the Touch Screen device
//	// Specify Touch Screen I2C slave device address (7-bit).
//	sI2CTouch.u8DevAddr = 0x41;					// Touch Screen device slave address
//	TouchInit((I2C_HandleTypeDef *) &sI2CTouch);
//
//	// Initialise the LM75a I2C peripheral
//	I2CInit((I2C_HandleTypeDef *) &sI2CLM75a);
//
//	// Initialise the LM75a I2C temperature sensor device
//	// Specify LM75a I2C slave device address (7-bit here).
//	sI2CLM75a.u8DevAddr = 0x48;					// LM75a device slave address
//	LM75aInit((I2C_HandleTypeDef *) &sI2CLM75a);
}

/**************************************************************************
 / Function:	Initialise GPIO	pins
 *
 * Synopsis:	This function initialises the GPIO pins for the LEDs on
 * 				   pins PG13 (green) and PG14 (red), respectively.
 * 				 Sets pin PA5 as an Alternate Function mapped to TIM1/2
 * 				 Set pin PA4 as an analog output pin ready for the DAC
 * arguments:	none
 * retval: 		none
 ***************************************************************************/

void InitialiseGPIO(void) {
	// Disable the clock for these buses as we may be restating
	RCC->AHB1ENR &= ~(RCC_AHB1ENR_GPIOGEN | 		// Disable GPIO
					  RCC_AHB1ENR_GPIOAEN |
					  RCC_AHB1ENR_GPIOCEN |
					  RCC_AHB1ENR_GPIOFEN);
	RCC->APB2ENR &= ~RCC_APB2ENR_USART1EN;			// Disable USART1
	RCC->AHB1ENR &= ~RCC_AHB1ENR_DMA2EN;			// Disable DMA2

	// Enable the clock for the buses GPIOA, GPIOC, GPIOG and GPIOF
	// These are all the gPIO Ports we use, including SPI and I2C
	//   configured elsewhere.
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOCEN |
					RCC_AHB1ENR_GPIOFEN | RCC_AHB1ENR_GPIOGEN;
//  ... and reset to clean
	RCC->AHB1RSTR |=  (RCC_AHB1RSTR_GPIOARST | RCC_AHB1RSTR_GPIOCRST |
					   RCC_AHB1RSTR_GPIOFRST | RCC_AHB1RSTR_GPIOGRST);
	RCC->AHB1RSTR &= ~(RCC_AHB1RSTR_GPIOARST | RCC_AHB1RSTR_GPIOCRST |
					   RCC_AHB1RSTR_GPIOFRST | RCC_AHB1RSTR_GPIOGRST);

	// Enable clock access to USART1
	RCC->APB2ENR |= RCC_APB2ENR_USART1EN;

	// Enable clock access to DMA2
	RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN;

	// Set pin PG13 (green LED) as an output, set mode to '01'
	GPIOG->MODER &= ~(GPIO_MODER_MODER13_1);
	GPIOG->MODER |= (GPIO_MODER_MODER13_0);

	// Set pin PG14 (red LED) as an output, set mode to '01'
	GPIOG->MODER |= (GPIO_MODER_MODER14_0);
	GPIOG->MODER &= ~(GPIO_MODER_MODER14_1);

	// Set LEDs to on and off, respectively (initiate anti-phase)
//	GPIOG->ODR |= (GPIO_ODR_OD13_Msk);		// Green on
//	GPIOG->ODR &= ~(GPIO_ODR_OD14_Msk);		// Red off
	// Both LEDs initially off for testing DigialInputs
	GPIOG->ODR &= ~(GPIO_ODR_OD13_Msk | GPIO_ODR_OD14_Msk);

	//Configure pin PA5 for PWM output
	// Set PA5 as Alternate Function, mode = '10'
	GPIOA->MODER &= ~GPIO_MODER_MODER5_0;
	GPIOA->MODER |= GPIO_MODER_MODER5_1;
	//Configure the Alternate function to map to TIM1/2 ('01')
	GPIOA->AFR[0] |=  GPIO_AFRL_AFRL5_0;
	GPIOA->AFR[0] &= ~GPIO_AFRL_AFRL5_1;

	//Configure Pin PA4 as Analogue Out for DAC.  Set Mode to '11'
	GPIOA->MODER |= GPIO_MODER_MODE4_0;
	GPIOA->MODER |= GPIO_MODER_MODE4_1;

	// Configure USART1 PA9 (tx), PA10 (rx) for AF=7 (USART)
	GPIOA->AFR[1] |=  GPIO_AFRH_AFRH1_0 |
	                  GPIO_AFRH_AFRH1_1 |
	                  GPIO_AFRH_AFRH1_2;
	GPIOA->AFR[1] &= ~GPIO_AFRH_AFRH1_3;	// PA9 is AF=7 (USARTX)

	GPIOA->AFR[1] |=  GPIO_AFRH_AFRH2_0 |
	                  GPIO_AFRH_AFRH2_1 |
	                  GPIO_AFRH_AFRH2_2;
	GPIOA->AFR[1] &= ~GPIO_AFRH_AFRH2_3;	// PA10 is AF=7 (USARTX)
	// Set PA9 and PA10 MODER to AF '10'
	GPIOA->MODER |=  (GPIO_MODER_MODE9_1 | GPIO_MODER_MODE10_1);
	GPIOA->MODER &= ~(GPIO_MODER_MODE9_0 | GPIO_MODER_MODE10_0);
	// default: push-pull, no pullup/dn, normal speed

	// Configure pin PA12 as a 'test' pin
	// Output mode '01'
	GPIOA->MODER |= (GPIO_MODER_MODER12_0);
	GPIOA->MODER &= ~(GPIO_MODER_MODER12_1);
	// Type Push-pull '0'
	GPIOA->OTYPER &= ~GPIO_OTYPER_OT12;
	// speed very high '11'
	GPIOA->OSPEEDR |= (GPIO_OSPEEDR_OSPEED12_1 | GPIO_OSPEEDR_OSPEED12_0);
	// No pullup/down '00'
	GPIOA->PUPDR &= ~(GPIO_PUPDR_PUPD12_1 | GPIO_PUPDR_PUPD12_0);
	// output low
	GPIOA->ODR &= ~GPIO_ODR_OD12;


	// Enable interrupt for pin A0 (blue user button) on EXTI0.
	// Set Interrupt Mask for line 0 (all pin 0's)
	EXTI->IMR |= EXTI_IMR_IM0;
	// Trigger on rising edge (button 'on' to 'off')
	EXTI->RTSR = EXTI_RTSR_TR0;
	// Trigger on falling edge (blue button from 'on' to 'off')
	EXTI->FTSR = EXTI_FTSR_TR0;
	// Finally, enable the interrupts
	NVIC_EnableIRQ(EXTI0_IRQn);
}

/****************************************************************/
/* Function:	InitialiseExternalClock()
 * Synopsis:	This function configures the device to use the
 * 				  external clock source (an 8MHz crystal) and also
 * 				  sets up the PLL and appropriate pre- and
 * 				  post-scalers.
 * 				  Resulting HCLK is 72MHz.
 * 				  Jun 2024.  Modified to allow change of frequency
 * 				     between 72Mhz and 180MHz.  This is controlled
 * 				     via a new Command and also via the Auto look-upn table.
 * arguments:	none
 * retval:		none
 *
 ****************************************************************/
void InitialiseExternalClock(void) {
	/* Set up parameters for  PLL*/
	uint32_t ulPLL_M, ulPLL_Q, ulPLL_P, ulPLL_N, ulPLL_SRC;
	uint8_t u8WaitStates;

	// Fetch the current System Clock Frequency (held in CommandHandler.c)
	uint32_t ulSysClockFreq = mainFetchSysClock();

	// The steps following are required when we switch clocks on the fly.
	// Switch back to the internal 16MHz clock (HSI)
	RCC->CFGR |= RCC_CFGR_SW_HSI;			// enable 16MHz internal clock
	RCC->CFGR &= ~RCC_CFGR_SW_PLL;			// disable 72Mhz external/PLL clock
	RCC->CR &= ~RCC_CR_PLLON;				// Set PLL off

	// Setup PLL and Flash parameters; these depend on System Clock Frequency
	if (ulSysClockFreq == 72000000)		// 72MHz
			{
		ulPLL_M = 4;
		ulPLL_N = 72;
		ulPLL_P = 0;		// = /2
		ulPLL_Q = 3;
		ulPLL_SRC = 1;		// use HSE, 8MHz
		u8WaitStates = FLASH_ACR_LATENCY_2WS;
	} else								// 180MHz
	{
		ulPLL_M = 4;
		ulPLL_N = 180;
		ulPLL_P = 0;		// = /2
		ulPLL_Q = 8;
		ulPLL_SRC = 1;
		u8WaitStates = FLASH_ACR_LATENCY_5WS;
	}

	//Enable HSE  and wait for it to become ready
	RCC->CR |= RCC_CR_HSEON;
	while (!(RCC->CR & RCC_CR_HSERDY))
		;

	//Enable power to bus and set voltage regulator on
	RCC->APB1ENR |= RCC_APB1ENR_PWREN;

	PWR->CR |= PWR_CR_VOS;

	//Configure the Flash prefetch and latency and add wait states
	FLASH->ACR |= FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_PRFTEN
			| u8WaitStates;

	//Configure the pre-scalers for HCLK, PCLK1 and PCLK2
	RCC->CFGR |= RCC_CFGR_HPRE_DIV1;// no AHB prescaling; SYSCLOCK is 180 or 72 MHz
	if (ulSysClockFreq == 180000000) {
		RCC->CFGR |= RCC_CFGR_PPRE1_DIV4;// '101'=/4; PCLK1/APB1Clock is 45MHz
		RCC->CFGR |= RCC_CFGR_PPRE2_DIV2;// '100'=/2; PCLK2/APB2PeriphClock is 90MHz
		ulAHBClock = u32SysClock;					// 180MHz
		ulAPB1Clock = ulAHBClock / 4;				//  45MHz
		ulAPB2PeriphClock = ulAHBClock / 2;			//  90MHz
		ulAPB2TimerClock = ulAPB2PeriphClock * 2;	// 180MHZ
	} else {	// ulSysClockFreq == 72000000
		RCC->CFGR |= RCC_CFGR_PPRE1_DIV2;// '100'=/2; PCLK1/APB1Clock is 36MHz
		RCC->CFGR |= RCC_CFGR_PPRE2_DIV1;// '0xx'=/1; PCLK2APBPeriphClock is 72MHz
		ulAHBClock = u32SysClock;					// 72MHz
		ulAPB1Clock = ulAHBClock / 2;				// 36MHz
		ulAPB2PeriphClock = ulAHBClock;				// 72MHz
		ulAPB2TimerClock = ulAPB2PeriphClock;		// 72MHz
	}
	// Note: APB1 clock is either 45 or 36MHz
	//       APB2 peripheral clock is PCLK2 = 90 or 72MHz
	//       APB2 timer clock is PCLK2 x 2 = 180 or 72MHz

	// Set the system clock frequency to either 72MHz or 180MHz
	// Configure the main PLL - these parameters set above
	RCC->PLLCFGR = (ulPLL_M << 0) | (ulPLL_N << 6) | (ulPLL_P << 16)
			| (ulPLL_Q << 24) | (ulPLL_SRC << 22);

	//Enable the main PLL and wait for it to stabilise
	RCC->CR |= RCC_CR_PLLON;
	//Wait for the PLL to become ready
	while (!(RCC->CR & RCC_CR_PLLRDY))
		;

	//Select the clock source and wait for it to become ready
	RCC->CFGR |= RCC_CFGR_SW_PLL;
	while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL)
		;

}   // end of function InitialiseExternalClock()

/****************************************************************/
/* Function:	InitialiseClockOutput()
 * Synopsis:	This function configures the clock output on
 * 				  PC9 (as MCO2).
 * 				  The PLL clock ispost-scaled by /4 to allow the clock
 * 				  to be resolved on a 100MHz bandwidth oscilloscope.
 * arguments:	none
 * retval:		none
 *
 ****************************************************************/
void InitialiseClockOutput(void) {
	// Set MCO2 to '11' to output PLL Clock.
	RCC->CFGR |= RCC_CFGR_MCO2;
	// Set MCO2 post-scaler to '110'  (= /4)
	RCC->CFGR |= (RCC_CFGR_MCO2PRE_2 | RCC_CFGR_MCO2PRE_1);
	RCC->CFGR &= ~ RCC_CFGR_MCO2PRE_0;

}		// end of 'InitialiseClockOutput' procedure.

/*********************************************************************************
 * 			Helper functions - declared here, used elsewhere
 ********************************************************************************/
/*****************************************************************************
 * Function:		mainFetchSysClock
 * Synopsis:		Helper function to fetch SysClock value.
 * args:	none
 * retval:	Current System Clock frequency in Hz
 * *************************************************************************/
uint32_t mainFetchSysClock(void) {
	return u32SysClock;
}

/*****************************************************************************
 * Function:		mainFetchAHBClock
 * Synopsis:		Helper function to fetch AHBClock value.
 * args:	none
 * retval:	Current AHB bus frequency in Hz
 * *************************************************************************/
uint32_t mainFetchAHBClock(void) {
	return ulAHBClock;
}

/*****************************************************************************
 * Function:		mainFetchAPB1Clock
 * Synopsis:		Helper function to fetch SysClock value.
 * args:	none
 * retval:	Current APB1bus frequency in Hz
 * *************************************************************************/
uint32_t mainFetchAPB1Clock(void) {
	return ulAPB1Clock;
}

/*****************************************************************************
 * Function:		mainFetchAPB2PeriphClock
 * Synopsis:		Helper function to fetch APB2PeriphClock value.
 * args:	none
 * retval:	Current APB2PeriphClock frequency in Hz
 * *************************************************************************/
uint32_t mainFetchAPB2PeriphClock(void) {
	return ulAPB2PeriphClock;
}

/*****************************************************************************
 * Function:		mainFetchAPB2TimerClock
 * Synopsis:		Helper function to fetch APB2PeriphClock value.
 * args:	none
 * retval:	Current APB2TimerClock frequency in Hz
 * *************************************************************************/
uint32_t mainFetchAPB2TimerClock(void) {
	return ulAPB2TimerClock;
}

// NOTE: There is also an APB2TimerClock but this does not seem to be accessible to the user.

/*****************************************************************************
 * Function:		mainStoreSysClock
 * Synopsis:		Helper function to fetch SysClock value.
 * 					Called from CommandHandler module.
 * args:	none
 * retval:	Current System Clock frequency in MHz
 * *************************************************************************/
void mainStoreSysClock(uint32_t u32NewVal) {
	u32SysClock = u32NewVal;
}

//		end of main.c source file

/****************************************************************************
 * Function:	Delay
 * Synopsis:	Delay (and block) for given number of microseconds.
 * Arguments:	Number of microseconds to delay.
 * RetVal:	none
 *****************************************************************************/
void Delay(uint32_t usec)
{
	 uint64_t ullStartTimeStamp;
	 ullStartTimeStamp = SysTickGetTimeStamp();

	 while (SysTickElapsedMicroseconds(ullStartTimeStamp) < usec);	// wait (and block)
}
