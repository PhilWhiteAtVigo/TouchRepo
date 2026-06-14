/***************************************************************************
 * Project	: WaveformGenerator
 * File		: main.h
 * Author	: Phil White
 * Date		: 3 July 2024
 * Synopsis : This module provides header info for the main.c module.
  * *********************************************************************/

#ifndef MAIN_H_
#define MAIN_H_

#include <stdint.h>

// *****  Function definitions  ***
uint32_t mainFetchSysClock (void);
uint32_t mainFetchAHBClock(void);
uint32_t mainFetchAPB1Clock(void);
uint32_t mainFetchAPB2PeriphClock(void);
uint32_t mainFetchAPB2TimerClock();
void     mainStoreSysClock (uint32_t);
void     InitialiseExternalClock(void);
void 	 Delay(uint32_t uSec);


#endif /* MAIN_H_ */
