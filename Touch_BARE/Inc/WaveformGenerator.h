/*************************************************************
 * Project:		WaveformGeneratorMulti
 * File:		WaveformGenerator.h
 * Synopsis:	Contains definitions for the WaveformGenerator code
 * Created:		20-Nov-2023
 * Author: 		Phil White
 */

#ifndef WAVEFORMGENERATOR_H_
#define WAVEFORMGENERATOR_H_

/**************************************************8********
 *** Definitions required by this module	        ********/
#include "GlobalDefs.h"
#include "main.h"
#include "DAC.h"
#include "PWM.h"


/**********************************************************0
 ***  Structures used in this module   ***/
// enumeration list of Waveform Types
typedef enum
{
	eWTSine = 1,		//
	eWTTriangle,		// Use Duty=50.0 for symmetric triangle,
						//         =0 for SawtoothdDown,
						//	       = 100.0 for SawtoothUp,
						//          = any other value for asymmetric triangle
	eWTSawtoothUp,		// As Triangle but with Duty = 100%
	eWTSawtoothDown,	// As Triangle but with Duty = 0%
	eWTRectangle,		// Uses Duty for on/off ratio
	eWTSquare,			// Uses Duty=50.0%
	eWTCustom			// Uses entered custom data
} eWaveformType;

// structure template to hold waveform description data
typedef struct
{
	eWaveformType	eWaveType;
	uint64_t		ullPeriod;		// microseconds
	uint16_t		usDutyX10;		// Duty ratio x10, 0-1000 ((0-100% of duty ratio)
	float			fAmplitudeX10;	// 0-1000 (0 to 100.0% of max DAC output voltage)
	float			fOffsetX1;		// 0-100 (0 to 100.0% of max DAC output voltage)
} WaveformDescriptor_t;



/***************************************************************
 * Externally available variables   ***/


/***************************************************************
 * Function prototypes   ***/
void      WFGSetInitialWaveform (WaveformDescriptor_t NewWave);
void      WFGSetWaveform (WaveformDescriptor_t NewWave);
WaveformDescriptor_t
          WFGGetWaveform (void);
float     WFGComputeSignal ( WaveformDescriptor_t *pWave,
									   uint64_t ullTimeStamp);
float     InterpolateOverTime (uint64_t X1, float Y1,   // first point
						   uint64_t X2, float Y2,   // second point
							uint64_t X  );   		// independent variable
void      WFGUpdateOutputs(void);
uint8_t   WFGAddCustomData (uint16_t *, uint16_t);
void      WFGClearCustomData (void);
void      WFGInitialise(WaveformDescriptor_t *);
void	  WFGCreateDMAPatterns(bool_t *, bool_t *);
bool_t    WFGDetermineOptimumParameters(uint64_t);
//    DACTerminateDMATransfer(void);

/* ***** Helper functions: defined here, used elsewhere  *****/
WaveformDescriptor_t
         WFGFetchWaveform(void);
void     WFGStoreWaveform(WaveformDescriptor_t);
uint64_t WFGFetchMaxPeriod(void);
bool_t   WFGFetchAuto(void);
void     WFGStoreAuto(bool_t);
void     WFGStoreUnderDMAControlFlag(bool_t);
void	 WFGSetWaveStampToZero(void);
void	 WFGStoreMessageWaitingFlag (bool_t);
void     WFGStoreMaxPeriod(uint32_t);
bool_t   WFGFetchCriticalParameterFlag(void);
void     WFGStoreCriticalParameterFlag(bool_t);
void	 WFGStoreAutoActionedFlag(bool_t);
void     WFGSetWaveStampToZero(void);

#endif /* WAVEFORMGENERATOR_H_ */

// end of WaveformGenertator.h header file
