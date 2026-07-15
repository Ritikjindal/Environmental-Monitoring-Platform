#ifndef INC_SD_SPI_H_
#define INC_SD_SPI_H_

#include "stm32l4xx_hal.h"
#include <stdbool.h>

typedef enum
{
    SD_TYPE_UNKNOWN = 0,
    SD_TYPE_SDSC,      /* Standard Capacity - byte addressing */
    SD_TYPE_SDHC_SDXC  /* High/Extended Capacity - block (512B) addressing */
} SD_CardType_t;

HAL_StatusTypeDef SD_SPI_Init(void);
HAL_StatusTypeDef SD_SPI_ReadBlock(uint32_t blockAddr, uint8_t *buff);
HAL_StatusTypeDef SD_SPI_WriteBlock(uint32_t blockAddr, const uint8_t *buff);
bool SD_SPI_IsInitialized(void);

#endif /* INC_SD_SPI_H_ */
