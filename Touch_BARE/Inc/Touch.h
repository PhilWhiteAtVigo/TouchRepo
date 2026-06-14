/****************************************************************************
 * File:		Touch.h
 * Content:		Header definitions for the Touch.c function
 *
 *******************************************************************************/

#ifndef TOUCH_H_
#define TOUCH_H_

#include "I2C_IO.h"

#define TOUCHSCREEN_I2C_DEVICE_ADDRESS		0x41		// 7-bit slave address

void TouchProcess(I2C_HandleTypeDef * I2C);
void TouchInit(I2C_HandleTypeDef *I2C);
void Delay(uint32_t uSec);
#endif
