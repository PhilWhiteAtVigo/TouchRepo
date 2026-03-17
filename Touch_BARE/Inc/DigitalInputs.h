/*******************************************************
 * File:		DigitalInputs.h
 * Synopsis:	Header file for DigitalInputs.h
 * Author:		Phil White
 * Date:		11-Jan-2025
 ******************************************************/

#ifndef DIGITALINPUTS_H
#define DIGITALINPUTS_H_

// Req2uired header files
#include "GlobalDefs.h"
// Types used by this module

// Enumerations for available digital inputs (One real and two 'pretend'
//    for demo purposes and future expansion
typedef enum
{
	DIUserButton1,
	DIExampleOtherInput,
	DIExampleAnotherInput
} eDigitalInput;

// Externally available variables

// Externally available functions
void DIProcess(void);
bool_t DIGetInput(eDigitalInput eInputRequied);

// Local-only function prototypes
void DIProcessShortClick(void);
void DIProcessLongClick(void);
void DIProcessDoubleClick(void);

#endif /* DIGITALINPUTS_H */
