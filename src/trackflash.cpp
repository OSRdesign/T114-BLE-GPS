#include "trackflash.h"
#include <Arduino.h>
#include "flash/flash_nrf5x.h"
#include "nrf_soc.h"

static volatile bool s_pending = false; // one of our sd_flash_write calls is in flight
static volatile uint32_t s_result = 0;

extern "C" void __real_flash_nrf5x_event_cb(uint32_t event);
extern "C" void __wrap_flash_nrf5x_event_cb(uint32_t event)
{
    if (s_pending) {
        s_result = event;
        s_pending = false;
    } else {
        __real_flash_nrf5x_event_cb(event);
    }
}

bool NrfTrackFlash::erase(uint32_t pageOffset) { return flash_nrf5x_erase(kBase + pageOffset); }

bool NrfTrackFlash::write(uint32_t offset, const void *data, size_t len)
{
    if ((offset & 3) || (len & 3) || !len) return false;
    for (uint8_t attempt = 0; attempt < 5; attempt++) {
        s_result = 0;
        s_pending = true;
        uint32_t err = sd_flash_write((uint32_t *)(kBase + offset), (const uint32_t *)data, len / 4);
        if (err != NRF_SUCCESS) {
            s_pending = false; // busy (another flash operation is running) or refused: try again shortly
            delay(2);
            continue;
        }
        uint32_t t0 = millis();
        while (s_pending && millis() - t0 < 300) delay(1);
        if (s_pending) { // no completion event: give up on waiting, but do not leave the flag set for a foreign event
            s_pending = false;
            return false;
        }
        if (s_result == NRF_EVT_FLASH_OPERATION_SUCCESS) return memcmp((const void *)(kBase + offset), data, len) == 0;
        delay(2);
    }
    return false;
}
