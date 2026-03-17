/************************************************************************
 * Project:		Waveform Generator
 * File:		GlobalDefs.h
 * Author:		Phil White
 * Synopsis:	Header file for definitions used throughout the project
 *
 *********************************************************************/

#ifndef GLOBAL_DEFS_H
#define GLOBAL_DEFS_H

/*************************************************************************
 * Global Definitions    */
#define SYS_CLOCK_FREQ_72MHz	72000000	// 72MHz
#define SYS_CLOCK_FREQ_180MHz	180000000	// 180MHz

// 'Easy to read' large integers
#define TEN_MILLION				10000000
#define ONE_MILLION				1000000
#define ONE_HUNDRED_THOUSAND	100000
#define TEN_THOUSAND			10000
#define ONE_THOUSAND			1000

// Define Boolean Type and Variables
#define bool_t uint8_t
#ifndef FALSE
#define FALSE		0
#endif
#ifndef TRUE
#define TRUE		!FALSE
#endif

/**********************************************************************
 * Definitions required by WaveforGenerator - command version  *******/

// Maximum number of 16-bit values in Custom waveform
#define	MAX_CUSTOM_DATA_LENGTH			1000

// 5msec / 200Hz max for manually outputting data via main loop
#define	MAX_PERIOD_MANUALLY_OUTPUTTED_uSEC	5000		// 5msec = 200 Hz

// Number of Data Points when using DMA automation
#define NUM_DMA_DATA_POINTS		300

// Maximum number of data points in the
#define COMMAND_RESPONSE_MAX_LENGTH		250

// Default baud rate for USART
#define BAUD_RATE_DEFAULT_2M				2000000			// bits/sec
#define BAUD_RATE_DEFAULT_115K2				115200			// bits/sec

// Default PWM Pulse Repetition Frequency
#define PWM_PRF								10000			// 10kHz

// Number of data points to parse per pass during Custom Data processing,
//    to avoid hogging the main loop
#define CUSTOM_ADD_POINTS_TO_PROCESS_PER_PASS	10

// Number of data points to parse per pass during DMA data processing,
//	to avoid hogging the main loop
#define DMA_POINTS_TO_PROCESS_PER_PASS			10

// Size of array used in ADC to Array routine
#define ADC_ARRAY_SIZE			1000


// Size of 'chunks' used in processinf ADC to Array routine
#define CONV_BLOCK_SIZE			10

/**********************************************************************
 * Definitions required by module     ******/

/***********************************************************************
 * Types used by module **/

/********************************************************************
 * Externally available	variables		******/


/**********************************************************************
 * Externally available functions       *******/

#endif 	// GLOBAL_DEFS_H
