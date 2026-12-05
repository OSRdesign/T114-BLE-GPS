// NavLink protocol (see docs/NAVLINK.md): framing, records, waypoint store and the request server.
// Portable C++ (no Arduino): built into the firmware and into the PC tests.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "nav.h"

#ifndef NAVLINK_MAX_WP
#define NAVLINK_MAX_WP 32
#endif

namespace navlink {

constexpr uint8_t kProtoVersion = 1;
constexpr uint8_t kSof = 0xC0;
constexpr size_t kMaxBody = 240;                   // type .. crc, decoded
constexpr size_t kMaxPayload = kMaxBody - 4;       // minus type, seq, crc16
constexpr size_t kMaxEncoded = 1 + (kMaxBody + kMaxBody / 254 + 1) + 1; // SOF + COBS + 0x00

enum Type : uint8_t {
    T_HELLO = 0x01, T_PING = 0x02, T_STREAM_SET = 0x03,
    T_WP_PUT = 0x10, T_WP_DEL = 0x11, T_WP_LIST = 0x12,
    T_RT_BEGIN = 0x20, T_RT_POINTS = 0x21, T_RT_END = 0x22, T_RT_ABORT = 0x23, T_RT_DEL = 0x24, T_RT_LIST = 0x25, T_RT_GET = 0x26,
    T_NAV_GOTO = 0x30, T_NAV_ROUTE = 0x31, T_NAV_CTRL = 0x32, T_NAV_STATE_GET = 0x33,
    T_NAV_STATE = 0x40, T_EVENT = 0x41,
    T_CFG_SET = 0x50, T_CFG_GET = 0x51,
};

enum Status : uint8_t {
    S_OK = 0, S_UNKNOWN_TYPE, S_MALFORMED, S_BAD_PARAM, S_NOT_FOUND, S_EXISTS, S_FULL, S_BUSY,
    S_NOT_PERMITTED, S_BAD_STATE, S_CRC_MISMATCH, S_INTERNAL
};

enum Feature : uint32_t { F_WAYPOINTS = 1u << 0, F_ROUTES = 1u << 1, F_NAV = 1u << 2, F_EVENTS = 1u << 3, F_TRACKLOG = 1u << 4,
                          F_COMPASS = 1u << 5, F_CONFIG = 1u << 6, F_LNS_NAV = 1u << 7 };

// ---- low level ----
uint16_t crc16(const uint8_t *d, size_t n, uint16_t crc = 0xFFFF);
size_t cobsEncode(const uint8_t *in, size_t n, uint8_t *out); // out needs n + n/254 + 1 bytes
bool cobsDecode(const uint8_t *in, size_t n, uint8_t *out, size_t cap, size_t &outLen);
size_t encodeFrame(uint8_t type, uint8_t seq, const uint8_t *payload, size_t plen, uint8_t *out, size_t cap); // 0 = too big

struct Frame {
    uint8_t type = 0, seq = 0;
    uint8_t payload[kMaxPayload];
    size_t len = 0;
};

// Splits a byte stream into frames. Bytes outside a frame (NMEA text, noise) are ignored.
class FrameParser {
public:
    bool feed(uint8_t b, Frame &out); // true when a complete, CRC-checked frame is in `out`
    uint32_t dropped = 0;             // bad CRC, bad COBS, too long
private:
    enum { IDLE, FRAME, SKIP } state_ = IDLE;
    uint8_t buf_[kMaxBody + kMaxBody / 254 + 4];
    size_t n_ = 0;
};

// ---- bounded writer / reader (little endian) ----
struct Writer {
    uint8_t *p;
    size_t cap, n = 0;
    bool ok = true;
    Writer(uint8_t *buf, size_t c) : p(buf), cap(c) {}
    void u8(uint8_t v) { if (n < cap) p[n++] = v; else ok = false; }
    void u16(uint16_t v) { u8(v & 0xFF); u8(v >> 8); }
    void u32(uint32_t v) { u16(v & 0xFFFF); u16(v >> 16); }
    void i16(int16_t v) { u16((uint16_t)v); }
    void i32(int32_t v) { u32((uint32_t)v); }
    void bytes(const uint8_t *d, size_t len) { for (size_t i = 0; i < len; i++) u8(d[i]); }
    void str(const char *s); // u8 length + bytes
};

struct Reader {
    const uint8_t *p;
    size_t n, i = 0;
    bool ok = true;
    bool badText = false; // a string had control characters or invalid UTF-8 (the frame itself was well formed)
    Reader(const uint8_t *buf, size_t len) : p(buf), n(len) {}
    size_t left() const { return n - i; }
    uint8_t u8() { if (i < n) return p[i++]; ok = false; return 0; }
    uint16_t u16() { uint16_t a = u8(); return a | (uint16_t)u8() << 8; }
    uint32_t u32() { uint32_t a = u16(); return a | (uint32_t)u16() << 16; }
    int16_t i16() { return (int16_t)u16(); }
    int32_t i32() { return (int32_t)u32(); }
    // u8 length + UTF-8; fails when longer than maxLen, malformed or containing control characters
    bool str(char *out, size_t maxLen);
};

bool validUtf8Text(const char *s);

// ---- records ----
struct Waypoint {
    uint32_t id = 0;
    int32_t lat = 0, lon = 0; // degrees x 1e7
    int16_t alt = -32768;
    uint16_t radius = 0;
    uint8_t symbol = 0, flags = 0;
    char name[25] = "";
};

Status readWaypoint(Reader &r, Waypoint &w); // S_OK, S_MALFORMED (short or too long) or S_BAD_PARAM (range, text)
void writeWaypoint(Writer &w, const Waypoint &wp);

class WaypointStore {
public:
    size_t count() const { return n_; }
    const Waypoint *at(size_t i) const { return i < n_ ? &wp_[i] : nullptr; }
    const Waypoint *find(uint32_t id) const;
    Status put(const Waypoint &w);   // replaces an id, or adds
    size_t del(uint32_t id);
    void clear();
    uint32_t rev() const { return rev_; }
    void setRev(uint32_t r) { rev_ = r; }
private:
    Waypoint wp_[NAVLINK_MAX_WP];
    size_t n_ = 0;
    uint32_t rev_ = 0;
};

// ---- persistence of the whole navigation state ----
size_t saveState(const WaypointStore &s, const nav::Engine &e, uint8_t *out, size_t cap); // 0 = does not fit
bool loadState(WaypointStore &s, nav::Engine &e, const uint8_t *in, size_t n);

// ---- nav state record (40 bytes) ----
constexpr size_t kNavStateLen = 40;
size_t encodeNavState(const nav::State &st, uint8_t *out, size_t cap);

// ---- server ----
struct Caps {
    uint16_t maxWp = NAVLINK_MAX_WP, maxRt = 0, maxPts = 0;
    uint32_t features = F_WAYPOINTS | F_NAV | F_EVENTS | F_CONFIG;
    uint8_t deviceId[8] = {0};
    const char *model = "device";
    const char *fw = "0";
    uint32_t (*freeBytes)() = nullptr;
};

class Server {
public:
    typedef void (*Emit)(void *ctx, uint8_t channel, const uint8_t *frame, size_t len);
    static constexpr uint8_t kChannels = 2;
    static constexpr uint8_t kAll = 0xFF;

    Server(WaypointStore &s, nav::Engine &e, const Caps &c, Emit emit, void *ctx) : store_(s), eng_(e), caps_(c), emit_(emit), ctx_(ctx) {}

    void handle(uint8_t channel, const Frame &f, uint32_t nowMs);  // process one request, answer on `channel`
    void tick(uint32_t nowMs);                                      // 1 Hz NAV_STATE to the channels that asked
    void onEvent(const nav::Event &e);                              // forward an engine event to the channels that asked
    void channelClosed(uint8_t channel) { if (channel < kChannels) mask_[channel] = 0; }
    bool takeDirty() { bool d = dirty_; dirty_ = false; return d; } // state changed: persist it
    void markDirty() { dirty_ = true; }

private:
    void reply(uint8_t channel, uint8_t type, uint8_t seq, uint8_t status, const uint8_t *body = nullptr, size_t blen = 0);
    void send(uint8_t channel, uint8_t type, const uint8_t *payload, size_t len);
    void hello(uint8_t ch, const Frame &f);
    void wpPut(uint8_t ch, const Frame &f);
    void wpDel(uint8_t ch, const Frame &f);
    void wpList(uint8_t ch, const Frame &f);
    void navGoto(uint8_t ch, const Frame &f, uint32_t now);
    void navCtrl(uint8_t ch, const Frame &f, uint32_t now);
    void cfgSet(uint8_t ch, const Frame &f);
    void cfgGet(uint8_t ch, const Frame &f);

    WaypointStore &store_;
    nav::Engine &eng_;
    Caps caps_;
    Emit emit_;
    void *ctx_;
    uint8_t mask_[kChannels] = {0, 0}; // STREAM_SET: bit0 nav state while active, bit1 events, bit2 nav state when idle
    uint8_t seq_ = 0;
    uint32_t lastTick_ = 0;
    bool dirty_ = false;
};

} // namespace navlink
