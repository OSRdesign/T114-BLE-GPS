// NavLink protocol (see docs/NAVLINK.md): framing, records, waypoint store and the request server.
// Portable C++ (no Arduino): built into the firmware and into the PC tests.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "nav.h"

#ifndef NAVLINK_MAX_WP
#define NAVLINK_MAX_WP 32
#endif
#ifndef NAVLINK_MAX_RT
#define NAVLINK_MAX_RT 8
#endif

namespace navlink {

constexpr uint8_t kProtoVersion = 1;
constexpr uint8_t kSof = 0xC0;
constexpr size_t kMaxBody = 240;                   // type .. crc, decoded
constexpr size_t kMaxPayload = kMaxBody - 4;       // minus type, seq, crc16
constexpr size_t kMaxEncoded = 1 + (kMaxBody + kMaxBody / 254 + 1) + 1; // SOF + COBS + 0x00

enum Type : uint8_t {
    T_HELLO = 0x01, T_PING = 0x02, T_STREAM_SET = 0x03,
    T_WP_PUT = 0x10, T_WP_DEL = 0x11, T_WP_LIST = 0x12, T_WP_PUT2 = 0x13, T_WP_LIST2 = 0x14, T_STORE_DIGEST = 0x15,
    T_RT_BEGIN = 0x20, T_RT_POINTS = 0x21, T_RT_END = 0x22, T_RT_ABORT = 0x23, T_RT_DEL = 0x24, T_RT_LIST = 0x25, T_RT_GET = 0x26,
    T_NAV_GOTO = 0x30, T_NAV_ROUTE = 0x31, T_NAV_CTRL = 0x32, T_NAV_STATE_GET = 0x33,
    T_NAV_STATE = 0x40, T_EVENT = 0x41,
    T_CFG_SET = 0x50, T_CFG_GET = 0x51,
    T_TRK_INFO = 0x60, T_TRK_READ = 0x61, T_TRK_CLEAR = 0x62, T_TRK_SET = 0x63,
};

enum Status : uint8_t {
    S_OK = 0, S_UNKNOWN_TYPE, S_MALFORMED, S_BAD_PARAM, S_NOT_FOUND, S_EXISTS, S_FULL, S_BUSY,
    S_NOT_PERMITTED, S_BAD_STATE, S_CRC_MISMATCH, S_INTERNAL
};

enum Feature : uint32_t { F_WAYPOINTS = 1u << 0, F_ROUTES = 1u << 1, F_NAV = 1u << 2, F_EVENTS = 1u << 3, F_TRACKLOG = 1u << 4,
                          F_COMPASS = 1u << 5, F_CONFIG = 1u << 6, F_LNS_NAV = 1u << 7,
                          F_WP_EXT = 1u << 8,        // v1.1: WP_PUT2 / WP_LIST2 (waypoint records with time)
                          F_STORE_DIGEST = 1u << 9 }; // v1.1: STORE_DIGEST

// ---- low level ----
uint16_t crc16(const uint8_t *d, size_t n, uint16_t crc = 0xFFFF);
uint32_t crc32(const uint8_t *d, size_t n, uint32_t crc = 0); // zlib's: crc = crc32(d, n, crc) to continue (16 entry table)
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
    bool idle() const { return state_ == IDLE; }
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
    uint8_t symbol = 0, flags = 0; // symbol: 0 to 15 registered (docs/NAVLINK.md 5.4), 16 to 127 reserved, 128 to 255 host private
    char name[25] = "";
    uint32_t time = 0; // v1.1: UTC seconds since 1970 of creation or last edit by its author, 0 = unknown
};

Status readWaypoint(Reader &r, Waypoint &w); // S_OK, S_MALFORMED (short or too long) or S_BAD_PARAM (range, text); time is not touched
void writeWaypoint(Writer &w, const Waypoint &wp);

// v1.1 record "wp2": len:u8 + body, body = the v1 record + time:u32. A reader takes the fields it knows and skips to len,
// so later versions can append fields. S_MALFORMED when len passes the end of the data or the body is too short.
constexpr size_t kWp2MaxBytes = 1 + 19 + 24 + 4;
Status readWaypoint2(Reader &r, Waypoint &w);
void writeWaypoint2(Writer &w, const Waypoint &wp);     // len + body
void writeWaypoint2Body(Writer &w, const Waypoint &wp); // body only (what the store digest hashes)

constexpr uint32_t kMarkSeqMax = 0x7FFFFFFFu;
constexpr uint32_t kMinMarkTime = 1704067200u; // 2024-01-01 00:00 UTC: a device mark with an earlier GPS time gets time 0

class WaypointStore {
public:
    size_t count() const { return n_; }
    const Waypoint *at(size_t i) const { return i < n_ ? &wp_[i] : nullptr; }
    const Waypoint *find(uint32_t id) const;
    const Waypoint *findByName(const char *name) const; // exact match, first one
    // Replaces an id, or adds. keepTime: a replaced record keeps the stored time and a new one gets 0 (v1 WP_PUT, which
    // carries no time). Any id with bit 31 raises the mark sequence to at least its number.
    Status put(const Waypoint &w, bool keepTime = false);
    size_t del(uint32_t id);
    void clear();   // deletes every waypoint; the mark sequence stays
    uint32_t rev() const { return rev_; }
    void setRev(uint32_t r) { rev_ = r; }
    // Highest mark number ever handed out (or put by a host). Never lowered by deletes; only by setMarkSeq (undo, load).
    uint32_t markSeq() const { return markSeq_; }
    void setMarkSeq(uint32_t s) { markSeq_ = s > kMarkSeqMax ? kMarkSeqMax : s; }
    void setTime(size_t i, uint32_t t) { if (i < n_) wp_[i].time = t; }
private:
    Waypoint wp_[NAVLINK_MAX_WP];
    size_t n_ = 0;
    uint32_t rev_ = 0;
    uint32_t markSeq_ = 0;
};

// Store digest (STORE_DIGEST): sum mod 2^32 of the crc32 of every record, so the order does not matter and no buffer is needed.
// Waypoint record = the wp2 body (time included). Route record = id, flags, corridor, npoints, name (as in RT_LIST, without
// length_m) followed by every point as RT_GET sends it.
uint32_t waypointDigest(const WaypointStore &s);

// The order in which the device lists waypoints to pick from: marks first, newest first; then the others, nearest first when
// a position is known, otherwise by name. Hidden waypoints (flag bit 0) are left out. Writes indexes into the store.
size_t pickOrder(const WaypointStore &s, bool haveFix, double lat, double lon, uint16_t *order, size_t cap);

// "Mark here": a waypoint made on the device. Id has bit 31 set and counts up from the store's mark sequence (Mark 1, Mark 2,
// ...): a number is never handed out twice, deleted or not, as long as the sequence is persisted. timeUtc is the GPS time of
// the fix (0 = unknown; values before 2024 are stored as 0). S_FULL when the store has no room or the sequence is used up.
Status markWaypoint(WaypointStore &s, double lat, double lon, int altM, Waypoint *out = nullptr, uint32_t timeUtc = 0);
// markWaypoint, then save(ctx) at once: the mark only counts once the save worked. A failed save undoes the waypoint, the
// revision and the mark sequence and returns S_INTERNAL (the caller shows "SAVE FAILED"); S_FULL as markWaypoint.
Status markAndSave(WaypointStore &s, double lat, double lon, int altM, uint32_t timeUtc, bool (*save)(void *ctx), void *ctx,
                   Waypoint *out = nullptr);

// ---- routes ----
// Wire point: lat i32, lon i32, flags u8, label str (at most 12 bytes). Stored point: fixed 21 bytes, label zero padded,
// so a route is an array that can be read in place from flash.
constexpr size_t kPointBytes = 21;
constexpr size_t kMaxLabel = 12;
constexpr size_t kMaxPointsPerImport = 64; // route points taken from one NMEA RTE sequence

Status readRoutePoint(Reader &r, nav::RoutePoint &p);
void writeRoutePoint(Writer &w, const nav::RoutePoint &p);
void packPoint(const nav::RoutePoint &p, uint8_t *rec);   // -> kPointBytes
bool unpackPoint(const uint8_t *rec, nav::RoutePoint &p); // false: coordinates or label invalid

struct RouteInfo {
    uint32_t id = 0;
    uint8_t flags = 0; // bit 0 loop
    uint16_t corridor = 0, npoints = 0;
    uint32_t lengthM = 0;
    char name[25] = "";
    const uint8_t *pts = nullptr; // npoints * kPointBytes, in flash (persisted) or in the staging buffer
};

class RouteStore;
bool parseState(const uint8_t *in, size_t n, WaypointStore *s, RouteStore *r, nav::Engine *e);

class RouteStore {
public:
    size_t count() const { return n_; }
    const RouteInfo *at(size_t i) const { return i < n_ ? &rt_[i] : nullptr; }
    const RouteInfo *find(uint32_t id) const;
    size_t del(uint32_t id);
    void clear();

    struct IndexBackup { RouteInfo rt[NAVLINK_MAX_RT]; size_t n = 0; };
    void backup(IndexBackup &b) const { for (size_t i = 0; i < n_; i++) b.rt[i] = rt_[i]; b.n = n_; }
    void restore(const IndexBackup &b) { for (size_t i = 0; i < b.n; i++) rt_[i] = b.rt[i]; n_ = b.n; }

    // upload in progress (one at a time)
    bool staging() const { return staging_; }
    uint8_t owner() const { return owner_; }
    uint16_t nextExpected() const { return next_; }
    uint32_t stagedCrc() const { return crc_; }
    uint32_t &crcRef() { return crc_; }
    const RouteInfo &stagedInfo() const { return stage_; }
    void begin(uint8_t owner, const RouteInfo &hdr);
    bool append(const uint8_t *recs, uint16_t count); // after the points already held
    void abort() { staging_ = false; }
    bool commitStaged(uint32_t lengthM);              // adds or replaces; the entry points into the staging buffer
    void rollbackStaged();                            // undo commitStaged (persisting failed)
    // read the persisted routes again (after a save: the pointers move to the new copy in flash)
    bool attach(const uint8_t *section, size_t len);  // false: invalid, the index is left alone

private:
    RouteInfo rt_[NAVLINK_MAX_RT];
    size_t n_ = 0;
    uint8_t stagedBuf_[NAV_MAX_ROUTE_PTS * kPointBytes];
    RouteInfo stage_;
    bool staging_ = false, haveReplaced_ = false;
    uint8_t owner_ = 0;
    uint16_t next_ = 0;
    uint32_t crc_ = 0;
    RouteInfo replaced_;
    size_t replacedAt_ = 0;
    friend bool parseState(const uint8_t *, size_t, WaypointStore *, RouteStore *, nav::Engine *);
};

// Adapter so the engine can read a stored route.
struct StoredPoints : nav::PointSource {
    const RouteInfo &ri;
    explicit StoredPoints(const RouteInfo &r) : ri(r) {}
    uint16_t count() const override { return ri.npoints; }
    bool get(uint16_t i, nav::RoutePoint &out) const override { return i < ri.npoints && unpackPoint(ri.pts + (size_t)i * kPointBytes, out); }
};

uint32_t routeDigest(const RouteStore &r); // see waypointDigest

// ---- persistence of the whole navigation state ----
// Image 'N' 'L' version 2 (unchanged since 0.5, so firmware 0.5 to 0.10 still load it). Since 0.11 optional sections follow
// the last route, each tag:u8, len:u16, body: 'T' waypoint times (count:u8, time:u32[count], omitted when all are 0) and
// 'M' mark sequence (u32, omitted when 0). Older firmware stops reading after the routes; unknown tags are skipped and a
// damaged section never blocks the waypoints and routes before it.
struct Sink {
    virtual bool write(const uint8_t *d, size_t n) = 0;
    virtual ~Sink() {}
};
bool saveState(Sink &out, const WaypointStore &s, const RouteStore &r, const nav::Engine &e);
size_t stateSize(const WaypointStore &s, const RouteStore &r, const nav::Engine &e);
// Applies a saved state. The route index points into `in`, which must stay valid (flash).
bool loadState(WaypointStore &s, RouteStore &r, nav::Engine &e, const uint8_t *in, size_t n);
// Only re-points the route index into a newer copy of the same state.
bool reattachRoutes(RouteStore &r, const uint8_t *in, size_t n);

// ---- nav state record (40 bytes) ----
constexpr size_t kNavStateLen = 40;
size_t encodeNavState(const nav::State &st, uint8_t *out, size_t cap);

// ---- server ----
struct Caps {
    uint16_t maxWp = NAVLINK_MAX_WP, maxRt = 0, maxPts = 0;
    uint32_t features = F_WAYPOINTS | F_NAV | F_EVENTS | F_CONFIG | F_WP_EXT | F_STORE_DIGEST;
    uint8_t deviceId[8] = {0};
    const char *model = "device";
    const char *fw = "0";
    uint32_t (*freeBytes)() = nullptr;
    uint32_t storeCapacity = 0; // bytes of the persisted state, 0 = unlimited (tests)
};

// The track log as the protocol server sees it (implemented on the device over tracklog.h, by a fake in the tests).
struct TrackInfo {
    uint32_t count = 0, capacity = 0, firstTime = 0, lastTime = 0;
    bool enabled = false;
};
struct TrackPoint15 { // wire form of a point
    int32_t lat, lon;
    uint32_t time;
    int16_t alt;
    uint8_t flags; // bit 0 segment start, bit 7 damaged record
};
class TrackAccess {
public:
    virtual ~TrackAccess() {}
    virtual void info(TrackInfo &i) = 0;
    virtual bool read(uint32_t index, TrackPoint15 &p) = 0; // false: out of range
    virtual bool clear() = 0;
    virtual bool setEnabled(bool on) = 0;
};

class Server {
public:
    typedef void (*Emit)(void *ctx, uint8_t channel, const uint8_t *frame, size_t len);
    static constexpr uint8_t kChannels = 2;
    static constexpr uint8_t kAll = 0xFF;

    typedef bool (*PersistFn)(void *ctx); // write the state now (route changes are committed before the answer)
    Server(WaypointStore &s, RouteStore &r, nav::Engine &e, const Caps &c, Emit emit, void *ctx)
        : store_(s), routes_(r), eng_(e), caps_(c), emit_(emit), ctx_(ctx) {}
    void setPersist(PersistFn fn, void *ctx) { persist_ = fn; persistCtx_ = ctx; }
    void setTrack(TrackAccess *t) { track_ = t; if (t) caps_.features |= F_TRACKLOG; }
    bool deleteWaypoint(uint32_t id); // the device deleted one (picker): marks the state dirty and announces the change
    bool gotoWaypoint(uint32_t id, uint32_t nowMs); // start navigating to a stored waypoint (false: unknown id)
    // NMEA WPL / RTE received on USB (see nmeain.h). Waypoints are matched by name (a known name is moved, its id kept);
    // a route is made of waypoints already in the store, matched by name. S_NOT_FOUND: a name the store does not know.
    Status importWaypoint(const char *name, int32_t lat, int32_t lon, bool *changed = nullptr);
    Status importRoute(const char *routeName, const char (*names)[25], size_t n);
    void localStoreChange() { dirty_ = true; storeChanged(); } // the device itself changed the waypoints
    void announceStoreChange() { storeChanged(); }              // the change is already saved (mark here): event 10 only

    void handle(uint8_t channel, const Frame &f, uint32_t nowMs);  // process one request, answer on `channel`
    void tick(uint32_t nowMs);                                      // 1 Hz NAV_STATE to the channels that asked
    void onEvent(const nav::Event &e);                              // forward an engine event to the channels that asked
    void channelClosed(uint8_t channel)
    {
        if (channel >= kChannels) return;
        mask_[channel] = 0;
        if (routes_.staging() && routes_.owner() == channel) routes_.abort();
    }
    bool takeDirty() { bool d = dirty_; dirty_ = false; return d; } // state changed: persist it
    void markDirty() { dirty_ = true; }

private:
    void reply(uint8_t channel, uint8_t type, uint8_t seq, uint8_t status, const uint8_t *body = nullptr, size_t blen = 0);
    void send(uint8_t channel, uint8_t type, const uint8_t *payload, size_t len);
    void hello(uint8_t ch, const Frame &f);
    void wpPut(uint8_t ch, const Frame &f, bool v2);
    void wpDel(uint8_t ch, const Frame &f);
    void wpList(uint8_t ch, const Frame &f, bool v2);
    void storeDigest(uint8_t ch, const Frame &f);
    void rtBegin(uint8_t ch, const Frame &f);
    void rtPoints(uint8_t ch, const Frame &f);
    void rtEnd(uint8_t ch, const Frame &f);
    void rtDel(uint8_t ch, const Frame &f);
    void rtList(uint8_t ch, const Frame &f);
    void rtGet(uint8_t ch, const Frame &f);
    void navRoute(uint8_t ch, const Frame &f, uint32_t now);
    void storeChanged();
    Status routeFits(const RouteInfo &h);
    Status commitStagedRoute(uint32_t &len);
    void navGoto(uint8_t ch, const Frame &f, uint32_t now);
    void navCtrl(uint8_t ch, const Frame &f, uint32_t now);
    void cfgSet(uint8_t ch, const Frame &f);
    void cfgGet(uint8_t ch, const Frame &f);
    void trk(uint8_t ch, const Frame &f);

    TrackAccess *track_ = nullptr;
    WaypointStore &store_;
    RouteStore &routes_;
    nav::Engine &eng_;
    PersistFn persist_ = nullptr;
    void *persistCtx_ = nullptr;
    Caps caps_;
    Emit emit_;
    void *ctx_;
    uint8_t mask_[kChannels] = {0, 0}; // STREAM_SET: bit0 nav state while active, bit1 events, bit2 nav state when idle
    uint8_t seq_ = 0;
    uint32_t lastTick_ = 0;
    bool dirty_ = false;
};

} // namespace navlink
