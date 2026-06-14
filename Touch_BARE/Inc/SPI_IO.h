/*
 * SPI_IO.h
 *
 *  Created on: Mar 17, 2026
 *      Author: Phil White
 */

#ifndef SPI_IO_H_
#define SPI_IO_H_

#include "GlobalDefs.h"
#include "stm32f429xx.h"
#include <stdint.h>

// Local defines
#define GYRO_REG_CTRL1		0x20
#define GYRO_REG_CTRL2		0x21
#define GYRO_REG_CTRL3		0x22
#define GYRO_REG_CTRL4		0x23
#define GYRO_REG_CTRL5		0x24

#define __IO		volatile

typedef struct
{
	 SPI_TypeDef		*Instance;
	 uint8_t 			* pTxBuffPtr;
	 uint8_t			* pRxBuffPtr;
	 uint16_t			u16TxCount;
	 uint16_t   		u16TxSize;
	 uint8_t *  		pZero;
	 uint16_t			u16RxCount;
	 uint16_t			u16RxSize;

}  SPI_HandleTypeDef;


// function devlarations for SPI.c
bool_t SPITransmit(SPI_HandleTypeDef * phSPI,
				   uint8_t * pData,
		 	 	   uint16_t u16Size,
				   uint32_t u32Timeout);

bool_t SPIReceive(SPI_HandleTypeDef * phSPI,
		          uint8_t * pRxData,
				  uint16_t u16RxSize,
				  uint32_t u32Timeout);

void ErrNull(volatile uint32_t);
#endif /* SPI_IO_H_ */
