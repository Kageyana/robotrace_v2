/******************************************************************************
 *  File        : sd_diskio_spi.h
 *  Author      : ControllersTech
 *  Website     : https://controllerstech.com
 *  Date        : June 26, 2025
 *
 *  Description :
 *    This file is part of a custom STM32/Embedded tutorial series.
 *    For documentation, updates, and more examples, visit the website above.
 *
 *  Note :
 *    This code is written and maintained by ControllersTech.
 *    You are free to use and modify it for learning and development.
 ******************************************************************************/

#ifndef __SD_DISKIO_SPI_H__
#define __SD_DISKIO_SPI_H__

//====================================//
// インクルード
//====================================//
#include "ff_gen_drv.h"

#ifdef __cplusplus
extern "C" {
#endif

//====================================//
// グローバル変数の宣言、定義
//====================================//
extern const Diskio_drvTypeDef SD_Driver;
// Debug: last SD read request/status for f_gets error logs
extern volatile DWORD g_sd_last_read_sector;
extern volatile UINT g_sd_last_read_count;
extern volatile int g_sd_last_read_blocks_status;
extern volatile int g_sd_last_read_multi_status;
//====================================//
// プロトタイプ宣言
//====================================//

DSTATUS SD_disk_status(BYTE drv);
DSTATUS SD_disk_initialize(BYTE drv);
DRESULT SD_disk_read(BYTE pdrv, BYTE *buff, DWORD sector, UINT count);
DRESULT SD_disk_write(BYTE pdrv, const BYTE *buff, DWORD sector, UINT count);
DRESULT SD_disk_ioctl(BYTE pdrv, BYTE cmd, void *buff);

#ifdef __cplusplus
}
#endif

#endif /* __SD_DISKIO_SPI_H__ */
