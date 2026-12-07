#include "flashstore.h"
#include <Arduino.h>
#include "flash/flash_nrf5x.h"

// The store is read in place (memory mapped flash). The host test (tools/test/store_test.cpp) maps it onto a fake flash.
#ifndef FLASHSTORE_MEM
#define FLASHSTORE_MEM(addr) ((const uint8_t *)(uintptr_t)(addr))
#endif

static const uint32_t MAGIC = 0x54534C4E; // "NLST"

uint32_t crc32Bytes(const uint8_t *p, size_t n, uint32_t crc)
{
    uint32_t c = ~crc;
    while (n--) {
        c ^= *p++;
        for (int i = 0; i < 8; i++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1)));
    }
    return ~c;
}

static uint32_t slotAddr(int s) { return FlashStore::kBase + (uint32_t)s * FlashStore::kSlotBytes; }

bool FlashStore::valid(uint32_t slot, Header &h)
{
    const Header *p = (const Header *)FLASHSTORE_MEM(slotAddr(slot));
    h = *p;
    if (h.magic != MAGIC || h.len > kPayloadMax) return false;
    if (h.hcrc != crc32Bytes((const uint8_t *)&h, 16)) return false;
    return crc32Bytes(FLASHSTORE_MEM(slotAddr(slot) + kPage), h.len) == h.crc;
}

void FlashStore::begin()
{
    Header a, b;
    bool va = valid(0, a), vb = valid(1, b);
    _cur = -1;
    if (va && (!vb || (int32_t)(a.seq - b.seq) >= 0)) { _cur = 0; _seq = a.seq; _len = a.len; }
    else if (vb) { _cur = 1; _seq = b.seq; _len = b.len; }
}

const uint8_t *FlashStore::data(size_t &len) const
{
    if (_cur < 0) { len = 0; return nullptr; }
    len = _len;
    return FLASHSTORE_MEM(slotAddr(_cur) + kPage);
}

bool FlashStore::beginWrite()
{
    _wTarget = _cur == 0 ? 1 : 0;
    // erasing the header page first retires whatever was in this slot; the payload pages are erased as the write reaches them
    if (!flash_nrf5x_erase(slotAddr(_wTarget))) return false;
    _wLen = _wFill = 0;
    _wCrc = 0;
    _wPages = 1;
    _writing = true;
    return true;
}

bool FlashStore::flushChunk()
{
    if (!_wFill) return true;
    uint32_t base = slotAddr(_wTarget) + kPage + (_wLen - _wFill);
    uint32_t page = (_wLen - _wFill) / kPage + 1;
    while (_wPages <= page) { // first touch of a payload page
        if (!flash_nrf5x_erase(slotAddr(_wTarget) + _wPages * kPage)) return false;
        _wPages++;
    }
    size_t w = (_wFill + 3) & ~3u;
    memset(_wBuf + _wFill, 0xFF, w - _wFill);
    if (flash_nrf5x_write(base, _wBuf, w) != (int)w) return false;
    _wFill = 0;
    return true;
}

bool FlashStore::append(const uint8_t *buf, size_t len)
{
    if (!_writing) return false;
    if (_wLen + len > kPayloadMax) { _writing = false; return false; }
    _wCrc = crc32Bytes(buf, len, _wCrc);
    while (len) {
        size_t n = sizeof _wBuf - _wFill;
        if (n > len) n = len;
        memcpy(_wBuf + _wFill, buf, n);
        _wFill += n;
        _wLen += n;
        buf += n;
        len -= n;
        // a chunk is flushed when full, always at a word boundary (256 is a multiple of 4)
        if (_wFill == sizeof _wBuf && !flushChunk()) { _writing = false; return false; }
    }
    return true;
}

bool FlashStore::finishWrite()
{
    if (!_writing) return false;
    _writing = false;
    if (!flushChunk()) return false;
    flash_nrf5x_flush();
    Header h;
    h.magic = MAGIC;
    h.seq = _seq + 1;
    h.len = _wLen;
    h.crc = _wCrc;
    h.hcrc = crc32Bytes((const uint8_t *)&h, 16);
    if (flash_nrf5x_write(slotAddr(_wTarget), &h, sizeof h) != (int)sizeof h) { flash_nrf5x_flush(); return false; }
    flash_nrf5x_flush();
    Header check;
    if (!valid(_wTarget, check)) return false;
    _cur = _wTarget;
    _seq = h.seq;
    _len = h.len;
    return true;
}

bool FlashStore::commit(const uint8_t *buf, size_t len)
{
    return beginWrite() && append(buf, len) && finishWrite();
}
