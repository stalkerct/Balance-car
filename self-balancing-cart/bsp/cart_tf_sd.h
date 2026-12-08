/*
 * TF 卡底层接口，单扇区固定为 512 字节。
 * 初始化和阻塞读写由停轮后的业务层调用。
 */

#ifndef CART_TF_SD_H
#define CART_TF_SD_H

#include <stdint.h>

#define CART_TF_SD_SECTOR_SIZE 512U
#define CART_TF_SD_NO_COMMAND  255U

typedef struct {
    unsigned command;
    const char *reason;
} CartTfSdError;

/* Call initialize and block I/O only while the motor control is stopped. */
void cart_tf_sd_init_gpio(void);
int cart_tf_sd_present(void);
int cart_tf_sd_initialize(void);
void cart_tf_sd_set_slow(int slow);
CartTfSdError cart_tf_sd_last_error(void);
int cart_tf_sd_read(uint32_t sector, uint8_t *buffer);
int cart_tf_sd_write(uint32_t sector, const uint8_t *buffer);
int cart_tf_sd_sync(void);
uint32_t cart_tf_sd_sector_count(void);

#endif
