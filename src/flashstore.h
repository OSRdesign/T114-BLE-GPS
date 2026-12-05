// Dedicated NavLink store in the internal flash, outside the 28 KB LittleFS (settings, BLE bonds).
//
// The linker script ld/t114_app.ld ends the application at 0x9D000; 0x9D000..0xED000 (320 KB) belongs to this
// store: two slots of 40 pages. A slot is a header page followed by the payload pages. Saving writes the
// payload into the slot that is NOT current, then the header last (sequence, length, CRC): a power cut at any
// point leaves the previous slot intact and valid. A reflash of the firmware never touches this region (the
// UF2 image only covers the application), so waypoints survive updates.
#pragma once
#include <stddef.h>
#include <stdint.h>

class FlashStore {
public:
    static constexpr uint32_t kBase = 0x9D000;
    static constexpr uint32_t kPage = 4096;
    static constexpr uint32_t kSlotPages = 40;
    static constexpr uint32_t kSlotBytes = kSlotPages * kPage;
    static constexpr uint32_t kPayloadMax = kSlotBytes - kPage;

    void begin();                                       // finds the newest valid slot
    const uint8_t *data(size_t &len) const;             // the current payload, read in place; nullptr if none
    bool commit(const uint8_t *buf, size_t len);        // one buffer at once
    // streaming: beginWrite(), append()..., finishWrite(). False: too big or a flash error; the old copy stays valid.
    bool beginWrite();
    bool append(const uint8_t *buf, size_t len);
    bool finishWrite();
    void abortWrite() { _writing = false; }
    uint32_t sequence() const { return _seq; }
    static uint32_t capacity() { return kPayloadMax; }

private:
    struct Header {
        uint32_t magic, seq, len, crc, hcrc;
    };
    static bool valid(uint32_t slot, Header &h);
    bool flushChunk();
    int8_t _cur = -1;
    uint32_t _seq = 0, _len = 0;
    // write in progress
    bool _writing = false;
    uint8_t _wTarget = 0;
    uint32_t _wLen = 0, _wCrc = 0, _wPages = 0, _wFill = 0;
    uint8_t _wBuf[256];
};

uint32_t crc32Bytes(const uint8_t *p, size_t n, uint32_t crc = 0); // zlib's, crc = result of the previous part
