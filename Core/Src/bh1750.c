#include "main.h"
#include "bh1750.h"
#include "cmsis_os.h"
#include "stdio.h"
osSemaphoreId_t bh1750_tx_sem;
osSemaphoreId_t bh1750_rx_sem;
HAL_StatusTypeDef BH1750_Init(I2C_HandleTypeDef *hi2c){
	bh1750_tx_sem = osSemaphoreNew(1, 0, NULL);
	bh1750_rx_sem = osSemaphoreNew(1, 0, NULL);
	uint8_t cmd = BH1750_POWER_ON;

	I2C1_SetPendingOp(I2C1_OP_BH1750_TX);
	HAL_StatusTypeDef ret = HAL_I2C_Master_Transmit_DMA(hi2c, BH1750_ADDR, &cmd, 1);

	if(ret != HAL_OK)
	{
		I2C1_SetPendingOp(I2C1_OP_NONE);
		return HAL_ERROR;
	}
	osSemaphoreAcquire(bh1750_tx_sem, osWaitForever);
	if (I2C1_CheckAndClearError())
	{
		return HAL_ERROR;
	}
	return HAL_OK;
}

HAL_StatusTypeDef BH1750_ReadLux(I2C_HandleTypeDef *hi2c, uint8_t mode, float *lux){
	uint8_t cmd = mode;
	uint8_t data[2];

	I2C1_SetPendingOp(I2C1_OP_BH1750_TX);
	if(HAL_I2C_Master_Transmit_DMA(hi2c, BH1750_ADDR, &cmd, 1) != HAL_OK)
	{
		I2C1_SetPendingOp(I2C1_OP_NONE);
		return HAL_ERROR;
	}
	osSemaphoreAcquire(bh1750_tx_sem, osWaitForever);
	if (I2C1_CheckAndClearError())
	{
		return HAL_ERROR;
	}
	osDelay(130);

	I2C1_SetPendingOp(I2C1_OP_BH1750_RX);
	if(HAL_I2C_Master_Receive_DMA(hi2c, BH1750_ADDR, data, 2) != HAL_OK)
	{
		I2C1_SetPendingOp(I2C1_OP_NONE);
		return HAL_ERROR;
	}
	osSemaphoreAcquire(bh1750_rx_sem, osWaitForever);
	if (I2C1_CheckAndClearError())
	{
		return HAL_ERROR;
	}

	uint16_t raw = (data[0] << 8) | data[1];
	*lux = raw / 1.2;
	return HAL_OK;
}
