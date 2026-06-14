/*
 * I3G2450D_Gyro.h
 *
 *  Created on: May 4, 2025
 *      Author: phil
 */

#ifndef I3GGyro_H_
#define I3GGyro_H_

#include "stm32f429xx.h"
#include "SPI_IO.h"
// function prototypes
void GyroInit(SPI_HandleTypeDef *spi_handle);
void GyroRun(SPI_HandleTypeDef *spi_handle);
//static inline void    GyroWrite(SPI_HandleTyprDef *spi_handle,
//								  uint8_t u8RegisterAddress,
//								  uint8_t u8DataToWrite),
//static inline uint8_t GyroRead(sPI_HandleTypeDef *spi_handle,
//								 uint8_t u8RegisterAddress);

// device register addresses
#define GYRO_REG_WHOAMI					0x0F
#define GYRO_REG_STATUS					0x27		// STATUS_REG
#define GYRO_REG_OUT_X_L				0x28
#define GYRO_REG_OUT_X_H				0x29
#define GYRO_REG_OUT_Y_L				0x2A
#define GYRO_REG_OUT_Y_H				0x2B
#define GYRO_REG_OUT_Z_L				0x2C
#define GYRO_REG_OUT_Z_H				0x2D

#define GYRO_STATUS_ZYX_DATA_AVAILABLE_BIT	0x08	// bit ZYXDA in STATUS_REG

// chip functional defines
// Defined configuration constants for CTRL_REG1 (at 20h)
#define CTRL1_DRBW_ODR100_BW12d5			0x00
#define CTRL1_DRBW_ODR100_BW25  			0x10
#define CTRL1_DRBW_ODR100_BW25x	    		0x20
#define CTRL1_DRBW_ODR100_BW25y 	    	0x30

#define CTRL1_DRBW_ODR200_BW12d5			0x40
#define CTRL1_DRBW_ODR200_BW25				0x50
#define CTRL1_DRBW_ODR200_BW50				0x60
#define CTRL1_DRBW_ODR200_BW70				0x70

#define CTRL1_DRBW_ODR400_BW20				0x80
#define CTRL1_DRBW_ODR400_BW25				0x90
#define CTRL1_DRBW_ODR400_BW50				0xA0
#define CTRL1_DRBW_ODR400_BW110				0xB0

#define CTRL1_DRBW_ODR800_BW30				0xC0
#define CTRL1_DRBW_ODR800_BW35				0xD0
#define CTRL1_DRBW_ODR800_BW50				0xE0
#define CTRL1_DRBW_ODR800_BW110				0xF0

#define CTRL1_PDPowerDown					0x00
#define CTRL1_PDSleepNormal					0x08
#define CTRL1_ZenDisable					0x00
#define CTRL1_ZenEnable						0x04
#define CTRL1_YenDisable					0x00
#define CTRL1_YenEnable						0x02
#define CTRL1_XenDisable					0x00
#define CTRL1_XenEnable						0x01

// Defined configuration constants for CTRL_REG2 (at 21h)
#define CTRL2_HPFilterMode1_0_Normal0		0x0 << 6
#define CTRL2_HPFilterMode1_0_SigRef		0x1 << 6
#define CTRL2_HPFilterMode1_0_Normal1		0x2 << 6
#define CTRL2_HPFilterMode1_0_AutoResetInt	0x3 << 6

#define CTRL2_HPCutoffFreqODR100_8d00	0x0
#define CTRL2_HPCutoffFreqODR100_4d00	x01
#define CTRL2_HPCutoffFreqODR100_2d00	0x2
#define CTRL2_HPCutoffFreqODR100_1d00	0x3
#define CTRL2_HPCutoffFreqODR100_0d50	0x4
#define CTRL2_HPCutoffFreqODR100_0d20	0x0
#define CTRL2_HPCutoffFreqODR100_0d10	0x6
#define CTRL2_HPCutoffFreqODR100_0d05	0x7
#define CTRL2_HPCutoffFreqODR100_0d02	0x8
#define CTRL2_HPCutoffFreqODR100_0d01	0x9

#define CTRL2_HPCutoffFreqODR200_15d00	0x0
#define CTRL2_HPCutoffFreqODR200_8d00	0x1
#define CTRL2_HPCutoffFreqODR200_4d00	0x2
#define CTRL2_HPCutoffFreqODR20002d00_	0x3
#define CTRL2_HPCutoffFreqODR200_1d00	0x4
#define CTRL2_HPCutoffFreqODR200_0d50	0x5
#define CTRL2_HPCutoffFreqODR200_0d20	0x6
#define CTRL2_HPCutoffFreqODR200_0d10	0x7
#define CTRL2_HPCutoffFreqODR200_0d05	0x8
#define CTRL2_HPCutoffFreqODR200_0d02	0x9

#define CTRL2_HPCutoffFreqODR400_30d00	0x0
#define CTRL2_HPCutoffFreqODR400_15d00	0x1
#define CTRL2_HPCutoffFreqODR400_8d00	0x2
#define CTRL2_HPCutoffFreqODR400_4d00	0x3
#define CTRL2_HPCutoffFreqODR400_2d00	0x4
#define CTRL2_HPCutoffFreqODR400_1d00	0x5
#define CTRL2_HPCutoffFreqODR400_0d50	0x6
#define CTRL2_HPCutoffFreqODR400_0d20	0x7
#define CTRL2_HPCutoffFreqODR400_0d10	0x8
#define CTRL2_HPCutoffFreqODR400_0d05	0x9

#define CTRL2_HPCutoffFreqODR800_56d00	0x0
#define CTRL2_HPCutoffFreqODR800_30d00	0x1
#define CTRL2_HPCutoffFreqODR800_15d00	0x2
#define CTRL2_HPCutoffFreqODR800_8d00	0x3
#define CTRL2_HPCutoffFreqODR800_4d00	0x4
#define CTRL2_HPCutoffFreqODR800_2d00	0x5
#define CTRL2_HPCutoffFreqODR800_1d00	0x6
#define CTRL2_HPCutoffFreqODR800_0d50	0x7
#define CTRL2_HPCutoffFreqODR800_0d20	0x8
#define CTRL2_HPCutoffFreqODR800_0d10	0x9

// Defined configuration constants for CTRL_REG3 (at 22h)
#define CTRL3_IntDisable				0x00
#define CTRL3_IntEnable					0x80
#define CTRL3_I1BootDisable				0x00
#define CTRL3_IBootDisable				0x40
#define CTRL3_HLactionHigh				0x00
#define CTRL3_HLActionLow				0x20
#define CTRL3_PP_ODPushPull				0x00
#define CTRL3_PP_ODOpenDrain			0x10
#define CTRL3_I2_DRDYDiable				0x00
#define CTRL3_I2_DRDYEnable				0x08
#define CTRL3_I2_WTMDisable				0x00
#define CTRL3_I2_WTMEnable				0x04
#define CTRL3_I2_ORunDisable			0x00
#define CTRL3_I2_ORunEnable				0x02
#define CTRL3_I2_EmptyDisable			0x00
#define CTRL3_I2_EmptyEnable			0x01

// Defined configuration constants for CTRL_REG4 (at 23h)
#define CTRL4_BLE_LSB					0x00
#define CTRL4_BLE_MSB					0x40
#define CTRL4_FS1_0_245					0x00
#define CTRL4_FS1_0_500					0x10
#define CTRL4_FS1_0_2000				0x20
#define CTRL4_FS1_0_2000x				0x10
#define CTRL4_ST1_0_Normal				0x00
#define CTRL4_ST1_0_SelfTestPlus			0x02
#define CTRL4_ST1_0_Null				0x04
#define CTRL4_ST1_0_SelfTestMinus		0x06
#define CTRL4_ST1_0_SIM_4Wire			0x00
#define CTRL4_ST1_0_SIM_3Wire			0x01


// Defines configuration constants for CTRL_REG5 (at 24h)
#define CTRL5_BOOT_NormalBoot			0x00
#define CTRL5_BOOT_MemoryBoot			0x80
#define CTRL5_FIFO_EN_Disable			0x00
#define CTRL5_FIFO_EN_Enable			0x40
// Bit 0x20 is not used
#define CTRL5_HPen_Disable				0x00
#define CTRL5_HPen_Enable				0x10
// Configure INT1 filtering
#define CTRL5_INT1_Sel1_0_HPFilterDisabled_LPFilterDisabled	0x00
#define CTRL5_INT1_Sel1_0_HPFilterDisabled_LPFilterEnabled	0x08
#define CTRL5_INT1_Sel1_0_HPFilterEnables_LPFilterDisabled	0x14
#define CTRL5_INT1_Sel1_0_HPFilterEnabled_LPFileterEnabled	0x1C
// Other combinations are either illegal or repetitious

// Configure OUT filtering
#define CTRL5_OUT_Sel1_0_HPFilterDisabled_LPFilterDisabled	0x00
#define CTRL5_OUT_Sel1_0_HPFilterDisabled_LPFilterEnabled	0x08
#define CTRL5_OUT_Sel1_0_HPFilterEnabled_LPFilterDisabled	0x14
#define CTRL5_OUT_Sel1_0_HPFilterEnabled_LPFileterEnabled	0x1C
// Other combinations are either illegal or repetitious

// Define status constants for the STATUS register (at 27h)
#define STATUS_ZYXOR_NoORun				0x00
#define STATUS_ZYXOR_OverRun			0x80
#define STATUS_ZOR_NoORun				0x00
#define STATUS_ZOR_OverRun				0x40
#define STATUS_YOR_NoORun				0x00
#define STATUS_YOR_OverRun				0x20
#define STATUS_XOR_NoORun				0x00
#define STATUS_XOR_OverRun				0x10
#define STATUS_ZYXData_NotAvail			0x00
#define STATUS_ZYXDA_Available			0x08
#define STATUS_ZDA_NotAvail				0x00
#define STATUS_ZDA_Available			0x04
#define STATUS_YDA_NotAvail				0x00
#define STATUS_YDA_Available			0x02
#define STATUS_XDA_NotAvail				0x00
#define STATUS_XDA_Avaiable				0x01

#endif /* I3GGyro_H_ */
