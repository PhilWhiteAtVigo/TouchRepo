/******************************************************************************
 * Project:		Touch_BARE
 * File:		I2C_IO.c
 * Synopsis:	This file contains the functionality to read and write to the
 * 				   I2C peripheral directly vi Bare Metal registers.
 * 				   It contains the following procedurtes:
 *
 */

// Includes
#include "I2C_IO.h"
#include<stdint.h>

bool_t I2CMemWrite(I2C_HandleTypeDef *hI2C,
				   uint8_t u8Addr,
				   uint16_t I2Reg,
                   uint8_t *I2CValue,
					int8_t I2CSize1,
					 uint32_t I2CTimeOut);
bool_t I2CMemRead (I2C_HandleTypeDef *hI2C,
				   uint8_t u8I2CAddr,
				   uint8_t u8I2CReg,
				   uint8_t I2C_MEMADD_SIZE_8BIT,
			       uint8_t *pu8I2CValue,
				   uint8_t u8I2CSize,
				   uint32_t I2CTimeOut);

