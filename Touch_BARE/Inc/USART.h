/***********************************************
 * Project	:		WaveformGenerator_USART
 * File		:		USART.h
 * Synopsis :		Support header for USART.c
 * Author	:		Phil White
 * Date	:	06-12-2023
 * *********************************************/

#ifndef USART_H_
#define USART_H_

/***************************************************
 * Definitions required for this module **/

/***************************************************
 * Types used by this module */
typedef struct
	{
		uint16_t	u16DataLen;		// Number of bytes in data
		char 		*pData;			// pointer to data
	} RxData_t;

/***************************************************
 * Externally available variables */

/****************************************************
 * Externally available function   */
void     USARTInit (uint32_t ulBaudRate);
void     USARTProcess(void);
RxData_t USARTFetchRx(void);
void     USARTClearRx(void);
uint8_t  USARTRequestTx(char *pTxDataRequested,
					   uint32_t TxDataCountRequested);
bool_t   USARTTxRequestComplete(void);

#endif 	// USART_H_
