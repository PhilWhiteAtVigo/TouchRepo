/************************************************************************
 * Project:		Waveform Generator
 * File:		PWM.h
 * Author:		Phil White
 * Synopsis:	Header file for definitions used in PWM.c
 *
 *********************************************************************/

#ifndef PWM_H
#define PWM_H

/**********************************************************************
 * Local definitions		*/

/************************************************************************
 * globally available variables   */

/************************************************************************
 * structure templates   ***/

/************************************************************************
 * function prototypes   */
void     PWMInit (uint32_t ulPWMFrequency);
void     PWMSetDutyCycleX10 (uint16_t usNewDemandX10);
uint32_t PWMGetBaseFrequency(void);


#endif

//    end of PWM.h header
