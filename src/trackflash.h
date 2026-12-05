// Flash access for the track log (lib/navlink/tracklog.h): the 128 KB region just below the NavLink store,
// 0x7D000..0x9D000 (ld/t114_app.ld ends the application there).
//
// Records are only a few bytes, so they are written with sd_flash_write directly. The Adafruit flash cache
// (flash_nrf5x_write) would rewrite the whole 4 KB page, erase included, for every record. The completion event of
// those writes is taken from the core with the linker option -Wl,--wrap=flash_nrf5x_event_cb (platformio.ini);
// every other event goes on to the core unchanged. Erases use the core's own flash_nrf5x_erase.
#pragma once
#include "tracklog.h"

class NrfTrackFlash : public navlink::FlashIO {
public:
    static constexpr uint32_t kBase = 0x7D000;
    static constexpr uint8_t kPages = 32;
    const uint8_t *mem(uint32_t offset) override { return (const uint8_t *)(kBase + offset); }
    bool erase(uint32_t pageOffset) override;
    bool write(uint32_t offset, const void *data, size_t len) override;
};
