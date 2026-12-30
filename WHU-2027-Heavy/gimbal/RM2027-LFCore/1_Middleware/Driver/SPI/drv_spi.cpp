/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_spi.c
  * @brief          : bsp spi functions 
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "drv_spi.h"

#include "spi.h"

static uint8_t spi_failed;
void bmi088SpiClearError(void) { spi_failed = 0; }
uint8_t bmi088SpiFailed(void) { return spi_failed; }

/**
  * @brief returns the spi receive data after transmiting the specified data 
  * @param Tx_Data: the specified data
  * @retval the spi receive data
  */
uint8_t bmi088ReadWriteByte(uint8_t tx_data) {
    uint8_t rx_data = 0;

    if (HAL_SPI_TransmitReceive(&hspi2, &tx_data, &rx_data, 1, 2) != HAL_OK) {
        spi_failed = 1;
    }

    return rx_data;
}
