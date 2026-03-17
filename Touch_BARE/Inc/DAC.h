/******************************************************************************
 * Project	: WaveformGenerator_DAC
 * File		: DAC.h
 * Synopsis : Header file for DAC.c routines
 * Author	: Phil White
 * Date		: 7 Nov 2023
 ******************************************************************************/

#ifndef DAC_H_
#define DAC_H

/*******************************************************************************
 * Function prototypes		*/
void     DACInit (void);
void     DACSetOutputX100 (uint32_t ulNewDemandX100);
uint16_t DACGetOutputForDemand(uint16_t u16RequredDemand);
bool_t   DACInitDMATransfer(uint16_t *pDataPoints, uint16_t ulNumPoints, uint64_t ullPeriod);
void     DACTerminateDMATransfer(void);
//uint16_t DACFetchNumDMADataPoints(void);

/*********  Helper functions, defined here, used elsewhere  ******/
uint16_t DACFetchDMAPoints(void);
void     DACStoreDMAPoints(uint16_t);
uint32_t DACFetchTIM4Ticks (void);

#endif /* DAC_H_ */
