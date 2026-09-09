#include "codecSetup.h"

uint8_t REG_CONFIG_SETTINGS[8] = {DEVICEID,		// device ID
									0x00,		// power up
									0x31,		// mode (slave, normal speed, pop guard enable)
									0x09,		// ADC/DAC (HPF off, I2S format)
									0x00,		// transition control (independent volume controls)
									0x12,		// mute right channel
									0x00,		// DAC A volume (0 dB)
									0xFF};		// DAC B volume (-127.5 dB)

uint8_t Codec_Init() {
	HAL_StatusTypeDef i2cStatus;

	// hard reset
	Codec_Reset();

	// power down the codec before adjusting config
	i2cStatus = Codec_RegWrite(REG_POWERCONTROL, 0xA3);

	if (i2cStatus != HAL_OK) {
		return 1;
	}

	// check device ID
	uint8_t deviceID = 0x00;

	i2cStatus = Codec_RegRead(REG_DEVICEID, &deviceID);

	if ( (i2cStatus != HAL_OK) || ((deviceID & 0xF0) != DEVICEID)) {
		return 2;
	}
	uint8_t regIndex;
	uint8_t regData;
	for (regIndex = REG_DACBVOLCONTROL; regIndex >= REG_POWERCONTROL; regIndex--) {
		// write the array value to the register
		i2cStatus = Codec_RegWrite(regIndex, REG_CONFIG_SETTINGS[regIndex - 1]);

		if (i2cStatus != HAL_OK) {
			return regIndex;
		}

		// read the written value back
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
