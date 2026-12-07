// Host stand-in for the Adafruit core's flash API (implemented by tools/test/store_test.cpp over a fake flash with the same
// page cache behaviour: writes collect in a one page cache, a page change or flush erases and programs that whole page).
#pragma once
#include <stdint.h>

void flash_nrf5x_flush(void);
bool flash_nrf5x_erase(uint32_t addr);
int flash_nrf5x_write(uint32_t dst, void const *src, uint32_t len);
