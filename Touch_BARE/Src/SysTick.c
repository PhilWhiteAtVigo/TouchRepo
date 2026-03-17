/************************************************************************
 * Project:		Waveform Generator
 * File:		SysTick.h
 * Author:		Phil White
 * Synopsis:	Header file for SysTick functionality
 * 				Modified for SPI_GYRO project (in GitHub branch GYRO_HAL)
 *
 **************************************************************************/

/***********************************************************************8
 * Further notes can go here
 *
 */
/************************************************************************/

#ifndef SYSTICK_H
#define SYSTICK_H

#include "GlobalDefs.h"
#include <stdint.h>

// Function prototypes
//void     SysTick_Handler (void);
void     SysTickInit (void);
uint64_t SysTickGetTimeStamp (void);
uint64_t SysTickElapsedMicroseconds (uint64_t ullMicroseconds);
uint64_t SysTickMicrosecondsToCounts (uint64_t ullMicroseconds);
uint64_t SysTickPeriodMicroseconds  (uint64_t ullStartCount, uint64_t ullFinishCount);

/**********************************************************************
 * Definitions required by module     ******/

/***********************************************************************
 * Types used by module **/

/********************************************************************
 * Externally available	variables		******/

/**********************************************************************
 * Externally available functions       *******/

#endif		// SYSTICK_H

// end of file SysTick.h
