#ifndef SENSOR_MANAGER_H
#define SENSOR_MANAGER_H
#include "stm32l4xx_hal.h"
#include <stdbool.h>

typedef struct
{
    float    temperature;
    float    humidity;
    float    pressure;
    float    gas_resistance;
    bool     gas_valid;
    float    lux;
    uint8_t  rtc_hour;
    uint8_t  rtc_minute;
    uint8_t  rtc_second;
    uint8_t  rtc_day;
    uint8_t  rtc_month;
    uint16_t rtc_year;
} SensorData_t;

HAL_StatusTypeDef SensorManager_Init (I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef SensorManager_Update(SensorData_t *data);
#endif
