/* File:		ADC.h
 * Synopsis:	Header file for the ADC module
 * Created: 	Feb 8, 2025
 *  Author: 	Phil White
 */

#ifndef ADC_H_
#define ADC_H_

// Externally available functions
void ADCRun(void);
void ADCInit(void);

void 	 ADCStart(void);
void 	 ADCEnd(void);		// local, not a helper

void     ADCStoreFilter(uint32_t ulADCFilter);
void 	 ADCStoreSampleTime(uint32_t ulADCSampleTime);

// Helper functions
float    ADCFetchChipTemp(void);
uint32_t ADCFetchFilter(void);
char     ADCFetchStatus(void);
uint32_t ADCFetchSingleReading(void);
uint32_t ADCFetchArraySize(void);
void     ADCFetchArrayItem(int, uint32_t *, uint32_t *);
uint32_t ADCFetchSampleTime(void);
uint16_t ADCFetchSampleCycles(void);
void	 ADCFetchData(void);

#endif /* ADC_H_ */
