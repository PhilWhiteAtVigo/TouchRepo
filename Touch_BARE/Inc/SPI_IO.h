/*
 * SPI_IO.h
 *
 *  Created on: Mar 17, 2026
 *      Author: TSM_PROD_ONE
 */

#ifndef SPI_IO_H_
#define SPI_IO_H_

#include "GlobalDefs.h"
#include <stdint.h>

typedef struct
{

}  SPI_HandleTypeDef;

bool_t SPITransmit(SPI_HandleTypeDef * phSPI,
				   uint8_t * pData,
		 	 	   uint16_t u16Size,
				   uint32_t u32Timeout);

bool_t SPIReceive(SPI_HandleTypeDef * phSPI,
		          uint8_t * pRxData,
				  uint16_t u16RxSize,
				  uint32_t u32Timeout);

#endif /* SPI_IO_H_ */
