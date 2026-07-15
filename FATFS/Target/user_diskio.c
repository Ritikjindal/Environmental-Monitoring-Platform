#include "main.h"
#include "fatfs.h"
#include "diskio.h"
#include "ff.h"
#include "ff_gen_drv.h"
#include "user_diskio.h"
#include "sd_spi.h"

#include <string.h>

/* Function prototypes */

DSTATUS USER_initialize(BYTE pdrv);

DSTATUS USER_status(BYTE pdrv);

DRESULT USER_read(BYTE pdrv, BYTE *buff, DWORD sector, UINT count);

#if _USE_WRITE == 1

DRESULT USER_write(BYTE pdrv, const BYTE *buff, DWORD sector, UINT count);

#endif

#if _USE_IOCTL == 1

DRESULT USER_ioctl(BYTE pdrv, BYTE cmd, void *buff);

#endif

/* FatFs driver object */

Diskio_drvTypeDef USER_Driver =

{

    USER_initialize,

    USER_status,

    USER_read,

#if _USE_WRITE == 1

    USER_write,

#endif

#if _USE_IOCTL == 1

    USER_ioctl,

#endif

};

static volatile DSTATUS Stat = STA_NOINIT;

DSTATUS USER_initialize(BYTE pdrv)
{
    if (pdrv != 0)
        return STA_NOINIT;

    if (SD_SPI_Init() == HAL_OK)
    {
        Stat = 0;
    }
    else
    {
        Stat = STA_NOINIT;
    }

    return Stat;
}

DSTATUS USER_status(BYTE pdrv)
{
    if (pdrv != 0)
        return STA_NOINIT;

    if (SD_SPI_IsInitialized())
        Stat = 0;
    else
        Stat = STA_NOINIT;

    return Stat;
}

DRESULT USER_read(BYTE pdrv, BYTE *buff, DWORD sector, UINT count)
{
    if (pdrv != 0)
        return RES_PARERR;

    if (!SD_SPI_IsInitialized())
        return RES_NOTRDY;

    while (count--)
    {
        if (SD_SPI_ReadBlock(sector++, buff) != HAL_OK)
            return RES_ERROR;

        buff += 512;
    }

    return RES_OK;
}

#if _USE_WRITE == 1

DRESULT USER_write(BYTE pdrv, const BYTE *buff, DWORD sector, UINT count)
{
    if (pdrv != 0)
        return RES_PARERR;

    if (!SD_SPI_IsInitialized())
        return RES_NOTRDY;

    while (count--)
    {
        if (SD_SPI_WriteBlock(sector++, buff) != HAL_OK)
            return RES_ERROR;

        buff += 512;
    }

    return RES_OK;
}

#endif

#if _USE_IOCTL == 1

DRESULT USER_ioctl(BYTE pdrv, BYTE cmd, void *buff)
{
    if (pdrv != 0)
        return RES_PARERR;

    switch(cmd)
    {
        case CTRL_SYNC:
            return RES_OK;

        case GET_SECTOR_SIZE:
            *(WORD*)buff = 512;
            return RES_OK;

        case GET_BLOCK_SIZE:
            *(DWORD*)buff = 1;
            return RES_OK;

        case GET_SECTOR_COUNT:
            *(DWORD*)buff = 0;
            return RES_OK;

        default:
            return RES_PARERR;
    }
}

#endif
