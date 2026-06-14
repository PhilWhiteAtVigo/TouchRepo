/****************************************************************************
 * Project:		Touch_BARE
 * File:		LM75a.h
 * Synopsis:	  Header for LM75a (SE95) I2c temperature sensor device
 *				  Contains configuration constants
 **************************************************************************/

#ifndef LM75a_H
#define LM75a_H

// Slave device base address
#define LM75a_SLAVE_BASE_ADDR   0x48

// Configuration register mask values; only for SE95 etc., not LM75a
#define LM75a_TEMP_13BIT_BITS	13
#define LM75a_TEMP_13BIT_MASK	0xFFF8
#define LM75a_TEMP_13BIT_SCALE	32.0
#define LM75a_TEMP_13BIT_SMASK	0xE000
#define LM75a_TEMP_11BIT_BITS	11
#define LM75a_TEMP_11BIT_MASK	0xFFE0
#define LM75a_TEMP_11BIT_SCALE	8.0
#define LM75a_TEMP_11BIT_SMASK	0xF800
#define LM75a_TEMP_9BIT_BITS	9
#define LM75a_TEMP_9BIT_MASK	0xFF80
#define LM75a_TEMP_9BIT_SCALE	2.0
#define LM75a_TEMP_9BIT_SMASK	0xFE00

// Device register pointers
#define LM75a_DEV_REG_TEMP	0
#define LM75a_DEV_REG_CONFIG	1
#define LM75a_DEV_REG_THYST	2
#define LM75a_DEV_REG_TOS	3
#define LM75a_DEV_REG_ID	5			// Only for SE95 etc., not LM75a.

// Configuration register configuration bits
// Conversion rates do not apply to LM75a
#define LM75a_CONFIG_CONVRATE_10	0x00    // 10 conversions/sec
#define LM75a_CONFIG_CONVRATE_r8	0x20    // 0.125 conversions/sec
#define LM75a_CONFIG_CONVRATE_1		0x40    // 1 conversion/sec
#define LM75a_CONFIG_CONVRATE_30	0x60    // 30 conversions/sec
#define LM75a_CONFIG_OSQUE_1		0x00
#define LM75a_CONFIG_OSQUE_2		0x08
#define LM75a_CONFIG_OSQUE_4		0x10
#define LM75a_CONFIG_OSQUE_6		0x18
#define LM75a_CONFIG_OSPOL_LO		0x00
#define LM75a_CONFIG_OSPOL_HI		0x04
#define LM75a_CONFIG_OSMODE_COMP	0x00
#define LM75a_CONFIG_OSMODE_INT		0x02
#define LM75a_CONFIG_PWR_NORMAL		0x00
#define LM75a_CONFIG_PWR_SHTDWN		0x01

#define  LM75A_I2C_DEVICE_ADDRESS	0x48

// local function declarations
void LM75aInit(I2C_HandleTypeDef *);
void LM75aRun(I2C_HandleTypeDef *);
float LM75aConvertTemp(int16_t i16Rslt);

#endif 	// LM75a_h
