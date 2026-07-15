#include "stm32l4xx_hal.h"
#include "main.h"
#define BME680_ADDR (0x76 <<1)
typedef struct
{
    float temperature;
    float humidity;
    float pressure;
    float gas_resistance;
    bool gas_valid;

} BME680_Data_t;

HAL_StatusTypeDef BME680_Init(I2C_HandleTypeDef *hi2c);

HAL_StatusTypeDef BME680_ReadData(BME680_Data_t *data);
