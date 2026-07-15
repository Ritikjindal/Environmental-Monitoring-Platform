#define BME68X_USE_FPU
#include "main.h"
#include "bme68x.h"
#include "bme680.h"
#include "cmsis_os.h"
#include "stdio.h"
osSemaphoreId_t bme680_tx_sem;
osSemaphoreId_t bme680_rx_sem;
static struct bme68x_dev bme;
static uint8_t bme_dev_addr = BME680_ADDR;
static struct bme68x_conf conf;
static struct bme68x_heatr_conf heatr_conf;
static struct bme68x_data bme_data[3];
uint8_t n_fields;
extern UART_HandleTypeDef huart2;
static I2C_HandleTypeDef *bme_i2c;


HAL_StatusTypeDef BME680_ReadReg(uint8_t reg, uint8_t *data)
{
    return HAL_I2C_Mem_Read(bme_i2c, BME680_ADDR, reg , 1, data, 1, 100);

}

int8_t bme680_read(uint8_t reg_addr, uint8_t *reg_data, uint32_t length, void *intf_ptr){
	uint8_t i2c_addr = *((uint8_t *)intf_ptr);

	I2C1_SetPendingOp(I2C1_OP_BME680_RX);
	if(HAL_I2C_Mem_Read_DMA(bme_i2c, i2c_addr, reg_addr, I2C_MEMADD_SIZE_8BIT, reg_data, length) == HAL_OK){
		osSemaphoreAcquire(bme680_rx_sem, osWaitForever);
		if (I2C1_CheckAndClearError())
		{
			return -1;
		}
		return 0;
	}
	I2C1_SetPendingOp(I2C1_OP_NONE);
	return -1;
}

int8_t bme680_write(uint8_t reg_addr, const uint8_t *reg_data, uint32_t length, void *intf_ptr){
	uint8_t i2c_addr = *((uint8_t *)intf_ptr);

	I2C1_SetPendingOp(I2C1_OP_BME680_TX);
	if(HAL_I2C_Mem_Write_DMA(bme_i2c, i2c_addr, reg_addr, I2C_MEMADD_SIZE_8BIT, (uint8_t*)reg_data, length) == HAL_OK){
		osSemaphoreAcquire(bme680_tx_sem, osWaitForever);
		if (I2C1_CheckAndClearError())
		{
			return -1;
		}
		return 0;
	}
	I2C1_SetPendingOp(I2C1_OP_NONE);
	return -1;
}

void bme680_delay(uint32_t period, void *intf_ptr)
	{
		(void)intf_ptr;
	    if(period < 1000)
	        osDelay(1);
	    else
	        osDelay(period/1000);
	}
HAL_StatusTypeDef BME680_Init(I2C_HandleTypeDef *hi2c)
{
	bme680_tx_sem = osSemaphoreNew(1, 0, NULL);
	bme680_rx_sem = osSemaphoreNew(1, 0, NULL);
	int8_t rslt;
    bme_i2c = hi2c;
    bme.intf_ptr = &bme_dev_addr;
    bme.read = bme680_read;
    bme.write = bme680_write;
    bme.delay_us = bme680_delay;
    bme.intf = BME68X_I2C_INTF;

    rslt = bme68x_init(&bme);

    conf.os_hum  = BME68X_OS_2X;
    conf.os_temp = BME68X_OS_4X;
    conf.os_pres = BME68X_OS_4X;
    conf.filter  = BME68X_FILTER_SIZE_3;
    conf.odr     = BME68X_ODR_NONE;

    rslt = bme68x_set_conf(&conf,&bme);

    heatr_conf.enable = BME68X_ENABLE;
    heatr_conf.heatr_temp = 300;   // 300°C
    heatr_conf.heatr_dur = 100;    // 100 ms

    rslt = bme68x_set_heatr_conf(BME68X_FORCED_MODE,&heatr_conf,&bme);

    return HAL_OK;
}


HAL_StatusTypeDef BME680_ReadData(BME680_Data_t *data){
	int8_t rslt;
	uint32_t del_period;
	rslt = bme68x_set_op_mode(BME68X_FORCED_MODE, &bme);
	del_period = bme68x_get_meas_dur(BME68X_FORCED_MODE,&conf, &bme);
	osDelay((del_period)/1000 + 100);

	rslt = bme68x_get_data(BME68X_FORCED_MODE,bme_data,&n_fields,&bme);

	if (rslt != BME68X_OK || n_fields == 0){
		return HAL_ERROR;
	}

	data->temperature    = bme_data[0].temperature;
	data->humidity       = bme_data[0].humidity;
    data->pressure       = bme_data[0].pressure;
    data->gas_resistance = bme_data[0].gas_resistance;
    data->gas_valid       = (bme_data[0].status & BME68X_HEAT_STAB_MSK)
    		&& (bme_data[0].status & BME68X_GASM_VALID_MSK);

    return HAL_OK;
}



