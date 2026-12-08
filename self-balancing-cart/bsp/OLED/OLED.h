/*
 * OLED 显示和板载 EEPROM 的接口，页写接口可由主循环分步轮询。
 */

#ifndef __OLED_H
#define __OLED_H

#include "stm32f4xx.h"

void OLED_Init(void);
/* Main-loop EEPROM access after OLED_Init. Returns 1 on success. */
int oled_eeprom_read(uint16_t address, uint8_t *data, unsigned length);
/* Start one 32-byte-page write and return 1 if accepted; the device may be busy. */
int oled_eeprom_begin_write(uint16_t address, const uint8_t *data, unsigned length);
/* Poll once: 1 for verified, 0 for still busy, or -1 on error. */
int oled_eeprom_check_write(uint16_t address, const uint8_t *data, unsigned length);
/* Blocking wrapper that waits for the write and verifies the data. */
int oled_eeprom_write(uint16_t address, const uint8_t *data, unsigned length);
uint8_t OLED_IsPresent(void);
/* One 8-pixel-high half of a printable ASCII glyph. */
void OLED_ShowCharHalf(uint8_t line, uint8_t column, char ch, uint8_t half);


#endif
