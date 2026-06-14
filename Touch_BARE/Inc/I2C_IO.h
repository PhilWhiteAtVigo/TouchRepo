/*****************************************************************************
 * Project:		Touch_BARE
 * File:		I2C_IO.h
 * Synopsis:	Header file for I2C_IO module
 * 				Contains HAL-like data structures as well as funtion prototypes.
 * Author:		Phil White
 * Date:		17Mar2026
 */

#ifndef I2C_IO_H_
#define I2C_IO_H_

#include <stdint.h>
#include "GlobalDefs.h"
#include "stm32f429xx.h"

// Local defines - used in I2C_IO.c and Touch.c
#define I2C_OAR1_NOTSLAVE				0x0000
#define I2C_OAR1_ADDRESSINGMODE_7BIT   ~I2C_OAR1_ADDMODE
#define I2C_OAR1_ADDRESSINGMODE_10BIT	I2C_OAR1_ADDMODE
#define I2C_OAR2_NOTSLAVE				0x00000
#define I2C_OAR2_DUALADDRESS_ENABLE		I2C_OAR2_ENDUAL
#define I2C_OAR2_DUALADDRESS_DISABLE   ~I2C_OAR2_ENDUAL

#define I2C_CR1_GENERALCALL_ENABLE		I2C_CR1_ENGC
#define I2C_CR1_GENERALCALL_DISABLE	   ~I2C_CR1_ENGC
#define I2C_CR1_NOSTRETCH_ENABLE		I2C_CR1_NOSTRETCH
#define I2C_CR1_NOSTRETCH_DISABLE	   ~I2C_CR1_NOSTRETCH
#define I2C_CR1_BUSMODE_I2CBUS		   ~I2C_SMBUS
#define I2C_CR1_BUSMODE_SMBUS			I2C_SMBUS
#define I2C_CR1_SWRST_ON				I2C_CR1_SWRST
#define I2C_CR1_SWRST_OFF			   ~I2C_CR1_SWRSR

#define I2C_CR2_FREQ_36MHz				0d36

#define I2C_CCR_MODE_Sm					I2C_CCR_FS
#define I2C_CCR_MODE_Fm				   ~I2C_CCR_FS
#define I2C_CCR_DUTYCYCLE_16_9			I2C_CCR_DUTY
#define I2C_CCR_DUTYCYCLE_2			   ~I2C_CCR_DUTY

#define I2C_ADDRESSINGMODE_7BIT			0
#define I2C_ADDRESSINGMODE_10BIT		1


//  Declarations of HAL-like data structures

#define __IO		volatile

typedef enum
{
  I2C_MODE_NONE               = 0x00U,   /*!< No I2C communication on going             */
  I2C_MODE_MASTER             = 0x10U,   /*!< I2C communication is in Master Mode       */
  I2C_MODE_SLAVE              = 0x20U,   /*!< I2C communication is in Slave Mode        */
  I2C_MODE_MEM                = 0x40U    /*!< I2C communication is in Memory Mode       */

} I2C_ModeTypeDef;

typedef struct
{
  uint32_t Channel;              // Specifies the channel used for the specified stream.
  uint32_t Direction;            // Specifies if the data will be transferred from memory to peripheral,
                                 //   from memory to memory or from peripheral to memory.
  uint32_t PeriphInc;            // Specifies whether the Peripheral address register should be incremented or not.
  uint32_t MemInc;               // Specifies whether the memory address register should be incremented or not.
  uint32_t PeriphDataAlignment;  // Specifies the Peripheral data width.
   uint32_t MemDataAlignment;    // Specifies the Memory data width.
   uint32_t Mode;                 // Specifies the operation mode of the DMAy Streamx.
                                  //  @note The circular buffer mode cannot be used if the memory-to-memory
                                  //        data transfer is configured on the selected Stream
  uint32_t Priority;             // Specifies the software priority for the DMAy Streamx.
  uint32_t FIFOMode;             // Specifies if the FIFO mode or Direct mode will be used for the specified stream.
                                 //   @note The Direct mode (FIFO mode disabled) cannot be used if the
                                 //         memory-to-memory data transfer is configured on the selected stream       */
  uint32_t FIFOThreshold;        // Specifies the FIFO threshold level.
  uint32_t MemBurst;             // Specifies the Burst transfer configuration for the memory transfers.
                                 //   It specifies the amount of data to be transferred in a single non interruptible
                                 //   transaction.
                                 //   @note The burst mode is possible only if the address Increment mode is enabled.
  uint32_t PeriphBurst;          // Specifies the Burst transfer configuration for the peripheral transfers.
                                 //   It specifies the amount of data to be transferred in a single non interruptible
                                 //     transaction.
                                 //   @note The burst mode is possible only if the address Increment mode is enabled.
} DMA_InitTypeDef;


typedef struct
{
  DMA_Stream_TypeDef         *Instance;                                                        /*!< Register base address                  */
  DMA_InitTypeDef            Init;                                                             /*!< DMA communication parameters           */
  void                       *Parent;                                                          /*!< Parent object state                    */
  __IO uint32_t              ErrorCode;                                                        /*!< DMA Error code                          */
  uint32_t                   StreamBaseAddress;                                                /*!< DMA Stream Base Address                */
  uint32_t                   StreamIndex;
  uint8_t 					 *pTxBuffPtr;
  uint16_t					 u16TxCount;
  uint16_t					 u16TxSize;
  uint8_t					 *pRxBuffPtr;
  uint16_t					 u16RxCount;
  uint16_t 					 u16RxSize;
/*!< DMA Stream Index                       */
} DMA_HandleTypeDef;

typedef struct
{
   uint32_t BusMode;		  // Specifies bus mode: I2C or SMB
   uint32_t ClockSpeed;       // Specifies the clock frequency.
   uint32_t AddressingMode;   // Specifies if 7-bit or 10-bit addressing mode is selected.
   uint32_t AcknowledgeEnable;// Specifies if    uint32_t DutyCycle;        // Specifies the I2C fast mode duty cycle.
   uint32_t DutyCycle;		  // I2C clock Duty Cycle for fast mode
   uint32_t OwnAddress1;      // Specifies the first device own address.
   uint32_t OwnAddress2;      // Specifies the second device own address if dual addressing mode is selected
   uint32_t DualAddressMode;  // Specifies if dual addressing mode is selected.
   uint32_t GeneralCallMode;  // Specifies if general call mode is selected.
   uint32_t NoStretchMode;    // Specifies if nostretch mode is selected.
 } I2C_InitTypeDef;

typedef struct
{
  __IO I2C_TypeDef          *Instance;       // I2C registers base address
  __IO I2C_InitTypeDef       Init;           // I2C communication parameters
  __IO uint8_t               u8TxBuff[2];       // Allocat memory to I2C transmit buffer
  __IO uint8_t				 u8RxBuff[6];	   	  // Pointer to the receive buffer
  __IO uint8_t *			 pRxBuffPtr;	  // Pointer to Receive buffer
  __IO uint8_t *			 pTxBuffPtr;      // Poiter to transmit buffer
  __IO uint16_t              u16TxCount;      // Count of bytes to transmit
  __IO uint16_t              u16RxCount;      //  Count of bytes to receive or actually received
  __IO uint32_t              XferOptions;     // I2C transfer options
  __IO uint32_t              PreviousState;   // I2C communication Previous state and mode
          	  	  	  	  	  	  	  	  	  // context for internal usage
  DMA_HandleTypeDef          *hdmatx;         // I2C Tx DMA handle parameters
  DMA_HandleTypeDef          *hdmarx;         // I2C Rx DMA handle parameters
  __IO I2C_ModeTypeDef   	 Mode;            // I2C communication mode
  __IO uint32_t              u32ErrorCode;    // I2C Error code
  __IO uint8_t               u8DevAddr;    	  // I2C Target device address
  __IO uint8_t               u8CmdReg;		  // I2C Target memory address
  __IO uint16_t              u16MemAddrSize;  // I2C Target memory address  size
  __IO uint32_t              u32EventCount;   // I2C Event counter
} I2C_HandleTypeDef;

// End of structure declarations


// I2C bare metal access function prototypes
int I2CMasterMemWrite(I2C_HandleTypeDef *hI2C);
int I2CMasterMemRead (I2C_HandleTypeDef *hI2C);
void I2CInit(I2C_HandleTypeDef * hI2C);
void I2CError(char *ztsModule, char *ztsFunction, char *Command, uint32_t u32ErrCode);

void Delay(uint32_t uSec);

#endif /* I2C_IO_H_ */
