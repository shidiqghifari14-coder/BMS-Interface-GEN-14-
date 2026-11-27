#include "ADS8684.h"
#include <stdio.h>

/*
* INITIALISATION
*/

uint32_t ADS8684_Init(ADS8684 *ads, SPI_HandleTypeDef *spiHandle, GPIO_TypeDef *csPinBank, uint16_t csPin){

    /* Store interface parameters in struct */
	ads->spiHandle = spiHandle;
	ads->csPinBank = csPinBank;
	ads->csPin = csPin;

	uint8_t ads_data[2] = {0};
	uint8_t state = 0;

    // 1. Reset all registers to default (Reset Device)
    state += ADS_Cmd_Write(ads, RST, ads_data);
	HAL_Delay(100);

    // Enable auto mode after reset (optional, but recommended early)
	state += ADS_Cmd_Write(ads, AUTO_RST, ads_data);
	HAL_Delay(10);

    // 2. Enable auto sequence for all channels (based on datasheet page 54)
    ads_data[0] = 0x0F;  
	state += ADS_Prog_Write(ads, AUTO_SEQ_EN, ads_data);
	HAL_Delay(10);

    // Optional: readback for debug
	uint8_t check_data[2];
	ADS_Prog_Read(ads, AUTO_SEQ_EN, check_data);
	printf("AUTO_SEQ_EN = 0x%02X\n", check_data[0]);  // Should print 0F

    // 3. Set channel input ranges (0V - 5.12V since the current sensor is 2.5V - 5V operating voltage)
	ads_data[0] = RANGE_UNIPOLAR_5V12; state += ADS_Prog_Write(ads, CHN_0_RANGE, ads_data); HAL_Delay(10);
	ads_data[0] = RANGE_UNIPOLAR_5V12; state += ADS_Prog_Write(ads, CHN_1_RANGE, ads_data); HAL_Delay(10);
	ads_data[0] = RANGE_UNIPOLAR_5V12; state += ADS_Prog_Write(ads, CHN_2_RANGE, ads_data); HAL_Delay(10);
	ads_data[0] = RANGE_UNIPOLAR_5V12; state += ADS_Prog_Write(ads, CHN_3_RANGE, ads_data); HAL_Delay(10);

    return state;
}


/*
 * REGISTER ACCESS FUNCTIONS
 */
HAL_StatusTypeDef ADS_Prog_Read(ADS8684 *ads, uint8_t addr, uint8_t *data) {
	HAL_StatusTypeDef ret;
	uint16_t txbuf[1] = {((addr << 1) & 0xFE) << 8};
	uint16_t rxbuf[1];

	HAL_GPIO_WritePin(ads->csPinBank, ads->csPin, GPIO_PIN_RESET);
	ret = HAL_SPI_TransmitReceive(ads->spiHandle, (uint8_t *)txbuf, (uint8_t *)rxbuf, 1, 10);
	HAL_GPIO_WritePin(ads->csPinBank, ads->csPin, GPIO_PIN_SET);

	data[0] = (rxbuf[0] >> 8) & 0xFF;
	data[1] = rxbuf[0] & 0xFF;
	return ret;
}

HAL_StatusTypeDef ADS_Prog_Write(ADS8684 *ads, uint8_t addr, uint8_t *data) {
	HAL_StatusTypeDef ret;
	// Alamat digeser 1 bit ke kiri, bit LSB = 1 untuk WRITE
	uint16_t txbuf[1] = {((addr << 1) | 0x01) << 8 | data[0]};
	uint16_t rxbuf[1];

	HAL_GPIO_WritePin(ads->csPinBank, ads->csPin, GPIO_PIN_RESET);
	ret = HAL_SPI_TransmitReceive(ads->spiHandle, (uint8_t *)txbuf, (uint8_t *)rxbuf, 1, 10);
	HAL_GPIO_WritePin(ads->csPinBank, ads->csPin, GPIO_PIN_SET);

	data[0] = rxbuf[0] & 0xFF;
    data[1] = 0;
	return ret;
}

HAL_StatusTypeDef ADS_Cmd_Write(ADS8684 *ads, uint8_t cmd, uint8_t *data) {
	HAL_StatusTypeDef ret;
	uint16_t txbuf[1] = {cmd << 8}; // Command di High Byte
	uint16_t rxbuf[1];

	HAL_GPIO_WritePin(ads->csPinBank, ads->csPin, GPIO_PIN_RESET);
	ret = HAL_SPI_TransmitReceive(ads->spiHandle, (uint8_t *)txbuf, (uint8_t *)rxbuf, 1, 10);
	HAL_GPIO_WritePin(ads->csPinBank, ads->csPin, GPIO_PIN_SET);

    data[0] = (rxbuf[0] >> 8) & 0xFF;
	data[1] = rxbuf[0] & 0xFF;

	return ret;
}

/*
 * READ ALL CHANNELS (AUTO MODE)
 */
HAL_StatusTypeDef ADS_Read_All_Raw(ADS8684 *ads, uint16_t *data) {
    HAL_StatusTypeDef ret = HAL_OK;
    // Command (choose channel 0, 1, 2, 3, and back to 0)
    const uint16_t man_commands[4] = {MAN_0 << 8, MAN_1 << 8, MAN_2 << 8, MAN_3 << 8, MAN_0 << 8};

    //Dummy Read
    uint16_t txbuf_dummy[2] = {man_commands[0], 0x000};
    uint16_t rxbuf_dummy[2] = {0, 0};

    HAL_GPIO_WritePin(ads->csPinBank, ads->csPin, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(ads->spiHandle, (uint8_t *)txbuf_dummy, (uint8_t *)rxbuf_dummy, 2, 100);
    HAL_GPIO_WritePin(ads->csPinBank, ads->csPin, GPIO_PIN_SET);

    for (int i = 0; i < CHNS_NUM_READ; i++) {
        // Buffer size 2 (2x 16-bit)
        // txbuf[0] = Command (Choose Channel)
        // txbuf[1] = Dummy (0x0000) -> Push the data out
        uint16_t txbuf[2] = { man_commands[i + 1], 0x0000 };
        uint16_t rxbuf[2] = { 0, 0 };

        // 1. Pull CS Low (Start the SPI communication)
        HAL_GPIO_WritePin(ads->csPinBank, ads->csPin, GPIO_PIN_RESET);

        // 2. Send Command and Dummy (Total 32 clock)
        // Size = 2 element
        ret = HAL_SPI_TransmitReceive(ads->spiHandle, (uint8_t *)txbuf, (uint8_t *)rxbuf, 2, 100);

        // 3. Pull CS high to end SPI transaction
        HAL_GPIO_WritePin(ads->csPinBank, ads->csPin, GPIO_PIN_SET);

        if (ret != HAL_OK) {
            printf("SPI Error on channel %d\r\n", i);
            return ret;
        }

        data[i] = rxbuf[1];
//        HAL_Delay(1);
    }

    return HAL_OK;
}
