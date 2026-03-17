/*************************************************************
 * Project:		WaveformGeneratorMulti
 * File:		CommandHandler.h
 * Synopsis:	Contains definitions for the External Command Handler code
 * Created:		18-Feb-2024
 * Author: 		Phil White
 */

#ifndef COMMAND_HANDLER_H_
#define COMMAND_HANDLER_H_

/**********************************************************
 *** Definitions required by this module	        ********/
#include <stdint.h>

/**********************************************************
 ***  Structures used in this module   ***/

/***************************************************************
 * Externally available variables   ***/


/***************************************************************
 * Function prototypes   ***/
void     CommandHandlerRun(void);
long unsigned int
		 cmdFetchSysClock(void);
void     cmdSendMessage(char *);
void     CommandFinished(void);

#endif /* COMMAND_HANDLER_H_ */

// end of WaveformGenertator.h header file
