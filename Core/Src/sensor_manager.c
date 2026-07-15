#include "sensor_manager.h"
#include "bme680.h"
#include "bh1750.h"
#include "stdio.h"
static I2C_HandleTypeDef *sensor_i2c;

HAL_StatusTypeDef SensorManager_Init (I2C_HandleTypeDef *hi2c){

	sensor_i2c = hi2c;

	if(BME680_Init(sensor_i2c) != HAL_OK)
	{

	    return HAL_ERROR;
	}

	if(BH1750_Init(sensor_i2c) != HAL_OK)
	{

	    return HAL_ERROR;
	}
	return HAL_OK;

}

HAL_StatusTypeDef SensorManager_Update(SensorData_t *data){
		BME680_Data_t env;
		float lux;
		if(data == NULL){
			return HAL_ERROR;
		}
		if(BME680_ReadData(&env) == HAL_OK){
			if(BH1750_ReadLux(sensor_i2c,BH1750_ONE_TIME_H_RES, &lux) == HAL_OK){
				data->temperature    = env.temperature;
				data->humidity       = env.humidity;
				data->pressure       = env.pressure;
				data->gas_resistance = env.gas_resistance;
				data->gas_valid      = env.gas_valid;
				data->lux            = lux;
				return HAL_OK;
			}
			else{
				return HAL_ERROR;
			}
		}
		else{
			return HAL_ERROR;
		}
}
