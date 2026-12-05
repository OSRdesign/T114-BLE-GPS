#include "flashstore.h"
#include <Arduino.h>
#include "flash/flash_nrf5x.h"

static const uint32_t MAGIC = 0x54534C4E; // "NLST"

uint32_t crc32Bytes(const uint8_t *p, size_t n)
{
    uint32_t c = 0xFFFFFFFFu;
    while (n--) {
        c ^= *p++;
        for (int i = 0; i < 8; i++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1)));
    }
    return ~c;
}

static uint32_t slotAddr(int s) { return FlashStore::kBase + (uint32_t)s * FlashStore::kSlotBytes; }

bool FlashStore::valid(uint32_t slot, Header &h)
{
    const Header *p = (const Header *)slotAddr(slot);
    h = *p;
    if (h.magic != MAGIC || h.len > kPayloadMax) return false;
    if (h.hcrc != crc32Bytes((const uint8_t *)&h, 16)) return false;
    return crc32Bytes((const uint8_t *)slotAddr(slot) + kPage, h.len) == h.crc;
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
    return (const uint8_t *)slotAddr(_cur) + kPage;
}

bool FlashStore::commit(const uint8_t *buf, size_t len)
{
    if (len > kPayloadMax) return false;
    int target = _cur == 0 ? 1 : 0;
    uint32_t base = slotAddr(target);
    // erase what the new copy needs (header page and the payload pages), invalidating the old content of this slot
    uint32_t pages = 1 + (len + kPage - 1) / kPage;
    for (uint32_t i = 0; i < pages; i++)
        if (!flash_nrf5x_erase(base + i * kPage)) return false;
    // payload first, in whole words (the tail is padded with 0xFF)
    size_t done = 0;
    while (done < len) {
        uint8_t chunk[256];
        size_t n = len - done < sizeof chunk ? len - done : sizeof chunk;
        memset(chunk, 0xFF, sizeof chunk);
        memcpy(chunk, buf + done, n);
        size_t w = (n + 3) & ~3u;
        if (flash_nrf5x_write(base + kPage + done, chunk, w) != (int)w) { flash_nrf5x_flush(); return false; }
        done += n;
    }
    flash_nrf5x_flush();
    // the header is the commit record
    Header h;
    h.magic = MAGIC;
    h.seq = _seq + 1;
    h.len = (uint32_t)len;
    h.crc = crc32Bytes(buf, len);
    h.hcrc = crc32Bytes((const uint8_t *)&h, 16);
    if (flash_nrf5x_write(base, &h, sizeof h) != (int)sizeof h) { flash_nrf5x_flush(); return false; }
    flash_nrf5x_flush();
    Header check;
    if (!valid(target, check)) return false;
    _cur = target;
    _seq = h.seq;
    _len = h.len;
    return true;
}
