/*
 * 主工程蓝牙软件串口接口。
 * 发送接口报告能否一次加入整段，应用层可在队列满时重试。
 */

#ifndef BSP_HC04_H
#define BSP_HC04_H

#include <stddef.h>

void hc04_init(void);

/* Main-loop producer. Returns 1 if the whole message was queued, otherwise 0. */
int hc04_try_write(const char *data, size_t length);

/* Reads one byte (0..255), or returns -1 when empty.
 * A framing error or overflow discards queued RX bytes and returns -2. */
int hc04_read_byte(void);

#endif
