// Host stand-in for <Arduino.h>, only what src/flashstore.cpp needs (used by tools/test/store_test.cpp).
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

// FlashStore reads the store in place; on the host the "flash" is an array (fake_flash_mem maps an nRF address into it).
const uint8_t *fake_flash_mem(uint32_t addr);
#define FLASHSTORE_MEM(addr) fake_flash_mem(addr)
