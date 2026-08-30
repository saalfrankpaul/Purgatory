#include "codecSetup.h"

uint8_t REG_CONFIG_SETTINGS[8] = {DEVICEID,		// Device ID
									0x00,		// Power up
									0x31,		// Mode (slave, normal Speed, pop guard enable)
									0x09,		// ADC/DAC (disable HPF, I2s format)
									0x00,		// Transistion (independent volume controls)
									0x12,		// Mute right channel
									0x00,		// DAC A Vol (0db)
									0xFF};		// DAC B Vol (-127.5db)

uint8_t Codec_Init() {
	HAL_StatusTypeDef i2cStatus;

	// Hard reset
	Codec_Reset();

	// Put Codec in power down mode before adjusting config
	i2cStatus = Codec_RegWrite(REG_POWERCONTROL, 0xA3);

	if (i2cStatus != HAL_OK) {
		return 1;
	}

	// Check device ID
	uint8_t deviceID = 0x00;

	i2cStatus = Codec_RegRead(REG_DEVICEID, &deviceID);

	if ( (i2cStatus != HAL_OK) || ((deviceID & 0xF0) != DEVICEID)) {
		return 2;
	}
	uint8_t regIndex;
	uint8_t regData;
	for (regIndex = REG_DACBVOLCONTROL; regIndex >= REG_POWERCONTROL; regIndex--) {
		// Write array values to register
		i2cStatus = Codec_RegWrite(regIndex, REG_CONFIG_SETTINGS[regIndex - 1]);

		if (i2cStatus != HAL_OK) {
			return regIndex;
		}

		// Read back written value
		i2cStatus = Codec_RegRead(regIndex, &regData);

		if ((i2cStatus != HAL_OK) || (regData != REG_CONFIG_SETTINGS[regIndex - 1])) {
			return regIndex;
		}

	}
	return 0;

}

void Codec_Reset() {

	HAL_GPIO_WritePin(NRST_PORT, NRST_PIN, GPIO_PIN_RESET);
	HAL_Delay(25);

	HAL_GPIO_WritePin(NRST_PORT, NRST_PIN, GPIO_PIN_SET);
	HAL_Delay(25);
}

HAL_StatusTypeDef Codec_RegWrite(uint8_t regAddr, uint8_t regData) {

	return HAL_I2C_Mem_Write(&I2C_HANDLE, I2C_ADDRESS, regAddr, I2C_MEMADD_SIZE_8BIT, &regData, 1, HAL_MAX_DELAY);

}

HAL_StatusTypeDef Codec_RegRead(uint8_t regAddr, uint8_t *regData) {

	return HAL_I2C_Mem_Read(&I2C_HANDLE, I2C_ADDRESS, regAddr, I2C_MEMADD_SIZE_8BIT, regData, 1, HAL_MAX_DELAY);

}
