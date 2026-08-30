#ifndef codecSetup
#include "main.h"

// I2c handle and reset pin def
#define I2C_HANDLE				hi2c4
#define I2C_ADDRESS				(0x48 << 1)
#define NRST_PORT 				Codec_RST_GPIO_Port
#define NRST_PIN 				Codec_RST_Pin

#define DEVICEID				0xC0

#define REG_DEVICEID			0x01
#define REG_POWERCONTROL		0x02
#define REG_MODECONTROL			0x03
#define REG_ADCDACCONTROL		0x04
#define REG_TRANSITIONCONTROL	0x05
#define REG_MUTECONTROL			0x06
#define REG_DACAVOLCONTROL		0x07
#define REG_DACBVOLCONTROL		0x08

// Register config
extern uint8_t REG_CONFIG_SETTINGS[8];

// I2C handle
extern I2C_HandleTypeDef I2C_HANDLE;

// Functions
uint8_t Codec_Init();
void Codec_Reset();

HAL_StatusTypeDef Codec_RegWrite(uint8_t regAddr, uint8_t regData);
HAL_StatusTypeDef Codec_RegRead(uint8_t regAddr, uint8_t *regData);
#endif
