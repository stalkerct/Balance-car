/*
 * FatFs 磁盘适配层，把逻辑盘扇区读写转换成 TF 卡 SDIO 操作。
 */

#include "cart_tf_sd.h"
#include "ff.h"
#include "diskio.h"

#include <string.h>

#if FF_MIN_SS != CART_TF_SD_SECTOR_SIZE || FF_MAX_SS != CART_TF_SD_SECTOR_SIZE || FF_LBA64
#error FatFs must use 512-byte sectors and 32-bit LBAs for this SDIO driver.
#endif

static int card_initialized;

/* 向 FatFs 提供卡片与设备的当前状态。 */
DSTATUS disk_status(BYTE pdrv)
{
    if (pdrv != 0U) {
        return STA_NOINIT;
    }
    if (!cart_tf_sd_present()) {
        card_initialized = 0;
        return STA_NOINIT | STA_NODISK;
    }
    if (card_initialized && cart_tf_sd_sector_count() == 0U) {
        card_initialized = 0;
    }
    return card_initialized ? 0U : STA_NOINIT;
}

/* 初始化指定逻辑盘对应的 TF 卡。 */
DSTATUS disk_initialize(BYTE pdrv)
{
    DSTATUS status = disk_status(pdrv);

    if (pdrv != 0U || (status & STA_NODISK) != 0U) {
        return status;
    }
    card_initialized = cart_tf_sd_initialize();
    return disk_status(pdrv);
}

/* 检查起始扇区和数量是否落在卡容量内。 */
static int sector_range_valid(LBA_t sector, UINT count)
{
    uint32_t sectors = cart_tf_sd_sector_count();

    return count > 0U && count <= UINT32_MAX / CART_TF_SD_SECTOR_SIZE &&
           sector < sectors && count <= sectors - sector;
}

/* 将底层错误转换成 FatFs 能识别的结果。 */
static DRESULT disk_transfer_error(BYTE pdrv)
{
    return (disk_status(pdrv) & STA_NOINIT) != 0U ? RES_NOTRDY : RES_ERROR;
}

/* 按扇区逐次执行 SDIO 读取。 */
DRESULT disk_read(BYTE pdrv, BYTE *buff, LBA_t sector, UINT count)
{
    if (pdrv != 0U || buff == NULL || count == 0U) {
        return RES_PARERR;
    }
    if ((disk_status(pdrv) & STA_NOINIT) != 0U) {
        return RES_NOTRDY;
    }
    if (!sector_range_valid(sector, count)) {
        return RES_PARERR;
    }
    while (count-- > 0U) {
        if (!cart_tf_sd_read(sector++, buff)) {
            return disk_transfer_error(pdrv);
        }
        buff += CART_TF_SD_SECTOR_SIZE;
    }
    return RES_OK;
}

/* 按扇区逐次执行 SDIO 写入。 */
DRESULT disk_write(BYTE pdrv, const BYTE *buff, LBA_t sector, UINT count)
{
    if (pdrv != 0U || buff == NULL || count == 0U) {
        return RES_PARERR;
    }
    if ((disk_status(pdrv) & STA_NOINIT) != 0U) {
        return RES_NOTRDY;
    }
    if (!sector_range_valid(sector, count)) {
        return RES_PARERR;
    }
    while (count-- > 0U) {
        if (!cart_tf_sd_write(sector++, buff)) {
            return disk_transfer_error(pdrv);
        }
        buff += CART_TF_SD_SECTOR_SIZE;
    }
    return RES_OK;
}

/* 处理同步、扇区几何信息等控制请求。 */
DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void *buff)
{
    if (pdrv != 0U || (cmd != CTRL_SYNC && buff == NULL)) {
        return RES_PARERR;
    }
    if ((disk_status(pdrv) & STA_NOINIT) != 0U) {
        return RES_NOTRDY;
    }
    switch (cmd) {
    case CTRL_SYNC:
        return cart_tf_sd_sync() ? RES_OK : disk_transfer_error(pdrv);
    case GET_SECTOR_COUNT: {
        LBA_t count = cart_tf_sd_sector_count();
        memcpy(buff, &count, sizeof(count));
        return RES_OK;
    }
    case GET_SECTOR_SIZE: {
        WORD size = CART_TF_SD_SECTOR_SIZE;
        memcpy(buff, &size, sizeof(size));
        return RES_OK;
    }
    case GET_BLOCK_SIZE: {
        DWORD block_size = 1U;
        memcpy(buff, &block_size, sizeof(block_size));
        return RES_OK;
    }
    default:
        return RES_PARERR;
    }
}
