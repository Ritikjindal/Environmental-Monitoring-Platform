#ifndef BH1750_H
#define BH1750_H

#include "stm32l4xx_hal.h"
#define BH1750_ADDR (0x23 <<1)
#define BH1750_POWER_DOWN        0x00
#define BH1750_POWER_ON          0x01
#define BH1750_RESET             0x07

#define BH1750_CONT_H_RES        0x10
#define BH1750_CONT_H_RES2       0x11
#define BH1750_CONT_L_RES        0x13

#define BH1750_ONE_TIME_H_RES    0x20
#define BH1750_ONE_TIME_H_RES2   0x21
#define BH1750_ONE_TIME_L_RES    0x23

HAL_StatusTypeDef BH1750_Init(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef BH1750_ReadLux( I2C_HandleTypeDef *hi2c,uint8_t mode,float *lux);

#endif
