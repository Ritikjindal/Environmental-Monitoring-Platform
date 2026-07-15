#include "sd_spi.h"
#include "main.h"
#include "stdio.h"
#include "string.h"
extern SPI_HandleTypeDef hspi2;

#define SD_CS_GPIO_Port   GPIOB
#define SD_CS_Pin         GPIO_PIN_1

#define SD_TIMEOUT_MS     500U
#define SD_TOKEN_START_BLOCK   0xFE

static SD_CardType_t sdCardType = SD_TYPE_UNKNOWN;
static bool sdInitialized = false;

static void SD_CS_Low(void) {
	HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_RESET);
}
static void SD_CS_High(void) {
	HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_SET);
}

extern UART_HandleTypeDef huart2;
static uint8_t SD_SPI_TxRx(uint8_t data) {
	uint8_t rx = 0xFF;
	HAL_SPI_TransmitReceive(&hspi2, &data, &rx, 1, SD_TIMEOUT_MS);
	return rx;
}

/* SD cards require their own bus to go idle (8 clock pulses, CS high)
 after most transactions - not optional, the card uses this to finish
 internal housekeeping. */
static void SD_SPI_Idle8Clocks(void) {
	SD_CS_High();
	SD_SPI_TxRx(0xFF);
}

/**
 * @brief  Wait for the card to stop signaling "busy" (0x00) and return
 *         to ready (0xFF) on MISO. Used after writes.
 */
static bool SD_WaitReady(uint32_t timeoutMs) {
	uint32_t start = HAL_GetTick();
	uint8_t resp;
	do {
		resp = SD_SPI_TxRx(0xFF);
		if (resp == 0xFF)
			return true;
	} while ((HAL_GetTick() - start) < timeoutMs);
	return false;
}

/* SD command frame: 0x40|cmd, 4 arg bytes, CRC byte (with stop bit). CRC is
 only actually checked by the card during the init handshake (CMD0, CMD8);
 afterward, with CRC disabled (the default), the card ignores this byte
 except needing the low stop-bit set to 1. We send correct CRCs for the
 two commands that need them and a dummy-but-valid byte otherwise. */
static uint8_t SD_SendCommand(uint8_t cmd, uint32_t arg, uint8_t crc) {
	uint8_t resp;
	uint32_t start;
	SD_CS_High();
	SD_SPI_TxRx(0xFF);

	SD_CS_Low();
	SD_SPI_TxRx(0xFF);
	/* CMD12 (stop transmission) needs one throwaway byte first per spec */

	if (cmd == 12) {
		SD_SPI_TxRx(0xFF);
	}

	SD_SPI_TxRx(0x40 | cmd);
	SD_SPI_TxRx((uint8_t) (arg >> 24));
	SD_SPI_TxRx((uint8_t) (arg >> 16));
	SD_SPI_TxRx((uint8_t) (arg >> 8));
	SD_SPI_TxRx((uint8_t) (arg));
	SD_SPI_TxRx(crc);

	/* Card may need up to 8 clock cycles before responding (R1 response) */
	start = HAL_GetTick();
	do {
		resp = SD_SPI_TxRx(0xFF);
	} while ((resp & 0x80) && ((HAL_GetTick() - start) < SD_TIMEOUT_MS));

	return resp; /* bit7=0 once card responds; 0x01 = "idle, command OK" during init */
}

HAL_StatusTypeDef SD_SPI_Init(void) {
	uint8_t resp;
	uint8_t ocr[4];
	uint32_t start;
	bool isV2 = false;

	sdInitialized = false;
	sdCardType = SD_TYPE_UNKNOWN;

	/* Step 1: card needs >=74 dummy clocks at SLOW speed (<=400kHz) with
	 CS high before it'll listen to anything. SPI2 must be reconfigured
	 to a slow prescaler for this whole init sequence - the bus speed
	 gets raised only after init succeeds. */
	__HAL_SPI_DISABLE(&hspi2);
	hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256; /* slow: ~125kHz-ish off APB1 */
	if (HAL_SPI_Init(&hspi2) != HAL_OK) {
		return HAL_ERROR;
	}

	SD_CS_High();

	for (int i = 0; i < 10; i++) {
		resp = SD_SPI_TxRx(0xFF);
	}/* 80 clocks */

	/* Step 2: CMD0 - GO_IDLE_STATE. Puts the card into SPI mode and idle
	 state. This is the one command that strictly requires a correct
	 CRC (0x95 is the fixed, pre-computed CRC7 for CMD0 with arg=0). */
	start = HAL_GetTick();
	do {
		resp = SD_SendCommand(0, 0, 0x95);
		SD_CS_High();
		SD_SPI_TxRx(0xFF);
		if (resp == 0x01)
			break;
	} while ((HAL_GetTick() - start) < SD_TIMEOUT_MS);

	if (resp != 0x01) {
		return HAL_ERROR; /* card not responding at all - check wiring/power */
	}

	/* Step 3: CMD8 - SEND_IF_COND. Distinguishes SD v2 (SDHC/SDXC capable)
	 from v1/MMC. 0xAA is a recognition pattern the card echoes back if
	 it understands this command; 0x01 0xAA must match exactly. */
	resp = SD_SendCommand(8, 0x000001AA, 0x87);

	if (resp == 0x01) {
		isV2 = true;
		for (int i = 0; i < 4; i++) {
			ocr[i] = SD_SPI_TxRx(0xFF);
		}
		SD_CS_High();
		SD_SPI_TxRx(0xFF);
		if (ocr[2] != 0x01 || ocr[3] != 0xAA) {
			return HAL_ERROR; /* card echoed back something unexpected */
		}
	} else {
		SD_CS_High();
		SD_SPI_TxRx(0xFF);
		/* resp with bit2 set (illegal command) = genuine SD v1 card, fine.
		 Anything else here usually means an MMC card, which this driver
		 doesn't support - treat as error for simplicity. */
		if (!(resp & 0x04)) {
			return HAL_ERROR;
		}
	}

	/* Step 4: ACMD41 (via CMD55 prefix) - SD_SEND_OP_COND. Repeatedly poll
	 until the card exits idle state (resp becomes 0x00). This is where
	 the card actually completes its internal power-up. HCS bit (arg
	 bit30) tells the card we support SDHC/SDXC, only sent for v2 cards. */
	start = HAL_GetTick();
	do {
		SD_SendCommand(55, 0, 0x01); /* CMD55 must precede every ACMD */
		SD_CS_High();
		resp = SD_SendCommand(41, isV2 ? 0x40000000U : 0, 0x01);

		SD_CS_High();
		SD_SPI_TxRx(0xFF);
		if (resp == 0x00)
			break;
	} while ((HAL_GetTick() - start) < SD_TIMEOUT_MS);

	if (resp != 0x00) {
		return HAL_ERROR; /* card never left idle - likely incompatible/dead card */
	}

	/* Step 5: CMD58 - READ_OCR. Check CCS bit to know whether this card
	 uses byte addressing (SDSC) or block addressing (SDHC/SDXC) - this
	 determines how we compute addresses in every later read/write. */
	if (isV2) {
		resp = SD_SendCommand(58, 0, 0x01);

		if (resp != 0x00) {
			SD_CS_High();
			SD_SPI_TxRx(0xFF);
			return HAL_ERROR;
		}
		for (int i = 0; i < 4; i++) {
			ocr[i] = SD_SPI_TxRx(0xFF);
		}
		SD_CS_High();
		SD_SPI_TxRx(0xFF);
		sdCardType = (ocr[0] & 0x40) ? SD_TYPE_SDHC_SDXC : SD_TYPE_SDSC;
	} else {
		sdCardType = SD_TYPE_SDSC;
	}

	/* Step 6: init succeeded - now safe to raise the clock to a normal
	 operating speed for actual data transfer. */
	__HAL_SPI_DISABLE(&hspi2);
	hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4; /* faster, well within card limits */
	if (HAL_SPI_Init(&hspi2) != HAL_OK) {
		return HAL_ERROR;
	}

	sdInitialized = true;
	return HAL_OK;
}

bool SD_SPI_IsInitialized(void) {
	return sdInitialized;
}

HAL_StatusTypeDef SD_SPI_ReadBlock(uint32_t blockAddr, uint8_t *buff) {
	uint8_t resp;
	uint32_t addr =
			(sdCardType == SD_TYPE_SDHC_SDXC) ? blockAddr : (blockAddr * 512U);

	if (!sdInitialized)
		return HAL_ERROR;

	resp = SD_SendCommand(17, addr, 0x01); /* CMD17: READ_SINGLE_BLOCK */

	if (resp != 0x00) {
		SD_CS_High();
		SD_SPI_TxRx(0xFF);
		return HAL_ERROR;
	}

	/* wait for the data start token */
	uint32_t start = HAL_GetTick();
	do {
		resp = SD_SPI_TxRx(0xFF);
	} while (resp != SD_TOKEN_START_BLOCK
			&& (HAL_GetTick() - start) < SD_TIMEOUT_MS);

	if (resp != SD_TOKEN_START_BLOCK) {
		SD_CS_High();
		SD_SPI_TxRx(0xFF);
		return HAL_ERROR;
	}

	uint8_t dummyTx[512];
	memset(dummyTx, 0xFF, sizeof(dummyTx));

	HAL_SPI_TransmitReceive(&hspi2, dummyTx, buff, 512,
	SD_TIMEOUT_MS);
	SD_SPI_TxRx(0xFF); /* discard 2 CRC bytes */
	SD_SPI_TxRx(0xFF);

	SD_SPI_Idle8Clocks();

	return HAL_OK;
}

HAL_StatusTypeDef SD_SPI_WriteBlock(uint32_t blockAddr, const uint8_t *buff) {
	uint8_t resp;
	uint32_t addr =
			(sdCardType == SD_TYPE_SDHC_SDXC) ? blockAddr : (blockAddr * 512U);

	if (!sdInitialized)
		return HAL_ERROR;

	resp = SD_SendCommand(24, addr, 0x01); /* CMD24: WRITE_BLOCK */
	if (resp != 0x00) {
		SD_CS_High();
		SD_SPI_TxRx(0xFF);
		return HAL_ERROR;
	}

	SD_SPI_TxRx(SD_TOKEN_START_BLOCK);
	HAL_SPI_Transmit(&hspi2, (uint8_t*) buff, 512, SD_TIMEOUT_MS);
	SD_SPI_TxRx(0xFF); /* dummy CRC, ignored since CRC checking is off */
	SD_SPI_TxRx(0xFF);

	resp = SD_SPI_TxRx(0xFF);
	if ((resp & 0x1F) != 0x05) /* data response token: xxx00101 = accepted */
	{
		SD_CS_High();
		SD_SPI_TxRx(0xFF);
		return HAL_ERROR;
	}

	if (!SD_WaitReady(SD_TIMEOUT_MS)) /* card busy programming flash internally */
	{
		SD_CS_High();
		return HAL_ERROR;
	}

	SD_CS_High();
	SD_SPI_TxRx(0xFF);
	return HAL_OK;
}

