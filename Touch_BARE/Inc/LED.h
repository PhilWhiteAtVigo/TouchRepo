/***************************************************************************
 * Project	: WaveformGenerator
 * File		: LED.h
 * Author	: Phil White
 * Date		: 10 Dec 2023
 * Synopsis : This module provides header info LED flashing functionality.
  * *********************************************************************/

#ifndef LED_H_
#define LED_H_

/**********************************************************
 * Function prototypes        *****/
void LEDInit(uint64_t);
void LEDFlash(void);
// Helper function
void LEDStoreTimeStamp(uint64_t);


#endif 	/*  LED_H_  */
