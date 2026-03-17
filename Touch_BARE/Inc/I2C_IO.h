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



#define __IO		volatile

typedef struct
{
  __IO uint32_t CR1;        /*!< I2C Control register 1,     Address offset: 0x00 */
  __IO uint32_t CR2;        /*!< I2C Control register 2,     Address offset: 0x04 */
  __IO uint32_t OAR1;       /*!< I2C Own address register 1, Address offset: 0x08 */
  __IO uint32_t OAR2;       /*!< I2C Own address register 2, Address offset: 0x0C */
  __IO uint32_t DR;         /*!< I2C Data register,          Address offset: 0x10 */
  __IO uint32_t SR1;        /*!< I2C Status register 1,      Address offset: 0x14 */
  __IO uint32_t SR2;        /*!< I2C Status register 2,      Address offset: 0x18 */
  __IO uint32_t CCR;        /*!< I2C Clock control register, Address offset: 0x1C */
  __IO uint32_t TRISE;      /*!< I2C TRISE register,         Address offset: 0x20 */
  __IO uint32_t FLTR;       /*!< I2C FLTR register,          Address offset: 0x24 */
} I2C_TypeDef;

typedef enum
{
  I2C_MODE_NONE               = 0x00U,   /*!< No I2C communication on going             */
  I2C_MODE_MASTER             = 0x10U,   /*!< I2C communication is in Master Mode       */
  I2C_MODE_SLAVE              = 0x20U,   /*!< I2C communication is in Slave Mode        */
  I2C_MODE_MEM                = 0x40U    /*!< I2C communication is in Memory Mode       */

} I2C_ModeTypeDef;

typedef struct
{
  __IO uint32_t CR;     /*!< DMA stream x configuration register      */
  __IO uint32_t NDTR;   /*!< DMA stream x number of data register     */
  __IO uint32_t PAR;    /*!< DMA stream x peripheral address register */
  __IO uint32_t M0AR;   /*!< DMA stream x memory 0 address register   */
  __IO uint32_t M1AR;   /*!< DMA stream x memory 1 address register   */
  __IO uint32_t FCR;    /*!< DMA stream x FIFO control register       */
} DMA_Stream_TypeDef;

typedef struct
{
  __IO uint32_t LISR;   /*!< DMA low interrupt status register,      Address offset: 0x00 */
  __IO uint32_t HISR;   /*!< DMA high interrupt status register,     Address offset: 0x04 */
  __IO uint32_t LIFCR;  /*!< DMA low interrupt flag clear register,  Address offset: 0x08 */
  __IO uint32_t HIFCR;  /*!< DMA high interrupt flag clear register, Address offset: 0x0C */
} DMA_TypeDef;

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
}DMA_InitTypeDef;


typedef struct
{
  DMA_Stream_TypeDef         *Instance;                                                        /*!< Register base address                  */
  DMA_InitTypeDef            Init;                                                             /*!< DMA communication parameters           */
  void                       *Parent;                                                          /*!< Parent object state                    */
  __IO uint32_t              ErrorCode;                                                        /*!< DMA Error code                          */
  uint32_t                   StreamBaseAddress;                                                /*!< DMA Stream Base Address                */
  uint32_t                   StreamIndex;                                                      /*!< DMA Stream Index                       */
} DMA_HandleTypeDef;

typedef struct
{
  uint32_t ClockSpeed;       // Specifies the clock frequency.
   uint32_t DutyCycle;        // Specifies the I2C fast mode duty cycle.
   uint32_t OwnAddress1;      // Specifies the first device own address.
   uint32_t AddressingMode;   // Specifies if 7-bit or 10-bit addressing mode is selected.
   uint32_t DualAddressMode;  // Specifies if dual addressing mode is selected.
   uint32_t OwnAddress2;      // Specifies the second device own address if dual addressing mode is selected
   uint32_t GeneralCallMode;  // Specifies if general call mode is selected.
   uint32_t NoStretchMode;    // Specifies if nostretch mode is selected.
 } I2C_InitTypeDef;

typedef struct
{
  I2C_TypeDef                *Instance;      // I2C registers base address
  I2C_InitTypeDef            Init;           // I2C communication parameters
  uint8_t                    *pBuffPtr;      // Pointer to I2C transfer buffer
  uint16_t                   XferSize;       // I2C transfer size
  __IO uint16_t              XferCount;      // I2C transfer counter
  __IO uint32_t              XferOptions;    // I2C transfer options
  __IO uint32_t              PreviousState;  // I2C communication Previous state and mode
          	  	  	  	  	  	  	  	  	 // context for internal usage
  DMA_HandleTypeDef          *hdmatx;        // I2C Tx DMA handle parameters
  DMA_HandleTypeDef          *hdmarx;        // I2C Rx DMA handle parameters
  __IO I2C_ModeTypeDef   	 Mode;           // I2C communication mode
  __IO uint32_t              ErrorCode;      // I2C Error code
  __IO uint32_t              Devaddress;     // I2C Target device address
  __IO uint32_t              Memaddress;     // I2C Target memory address
  __IO uint32_t              MemaddSize;     // I2C Target memory address  size
  __IO uint32_t              EventCount;     // I2C Event counter
} I2C_HandleTypeDef;

// I2C bare metal access function prototypes
bool_t I2CMemWrite(I2C_HandleTypeDef *hI2C,
				   uint8_t u8Addr,
				   uint16_t I2Reg,
                   uint8_t *I2CValue,
					int8_t I2CSize1,
					 uint32_t I2CTimeOut);
bool_t I2CMemRead (I2C_HandleTypeDef *hI2C,
				   uint8_t u8I2CAddr,
				   uint8_t u8I2CReg,
				   uint8_t I2C_MEMADD_SIZE_8BIT,
			       uint8_t *pu8I2CValue,
				   uint8_t u8I2CSize,
				   uint32_t I2CTimeOut);

#endif /* I2C_IO_H_ */
