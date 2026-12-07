#include "navlink.h"
#include <stdio.h>
#include <string.h>

namespace navlink {

// ---------------------------------------------------------------------------
// framing

uint16_t crc16(const uint8_t *d, size_t n, uint16_t crc)
{
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)d[i] << 8;
        for (int k = 0; k < 8; k++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

// Reflected polynomial 0xEDB88320, four bits at a time: the same results as the bitwise form, about 4x faster, 64 bytes of table.
static const uint32_t kCrc32Nibble[16] = {
    0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu, 0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
    0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu, 0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu};

uint32_t crc32(const uint8_t *d, size_t n, uint32_t crc)
{
    uint32_t c = ~crc;
    for (size_t i = 0; i < n; i++) {
        c ^= d[i];
        c = (c >> 4) ^ kCrc32Nibble[c & 15];
        c = (c >> 4) ^ kCrc32Nibble[c & 15];
    }
    return ~c;
}

size_t cobsEncode(const uint8_t *in, size_t n, uint8_t *out)
{
    size_t w = 1, codeIdx = 0;
    uint8_t code = 1;
    for (size_t i = 0; i < n; i++) {
        if (in[i] == 0) {
            out[codeIdx] = code;
            codeIdx = w++;
            code = 1;
        } else {
            out[w++] = in[i];
            if (++code == 0xFF) {
                out[codeIdx] = code;
                codeIdx = w++;
                code = 1;
            }
        }
    }
    out[codeIdx] = code;
    return w;
}

bool cobsDecode(const uint8_t *in, size_t n, uint8_t *out, size_t cap, size_t &outLen)
{
    size_t i = 0, w = 0;
    while (i < n) {
        uint8_t code = in[i];
        if (code == 0 || i + code > n) return false;
        i++;
        for (uint8_t k = 1; k < code; k++) {
            if (w >= cap) return false;
            out[w++] = in[i++];
        }
        if (code != 0xFF && i < n) {
            if (w >= cap) return false;
            out[w++] = 0;
        }
    }
    outLen = w;
    return true;
}

size_t encodeFrame(uint8_t type, uint8_t seq, const uint8_t *payload, size_t plen, uint8_t *out, size_t cap)
{
    if (plen > kMaxPayload) return 0;
    uint8_t body[kMaxBody];
    body[0] = type;
    body[1] = seq;
    if (plen) memcpy(body + 2, payload, plen);
    uint16_t crc = crc16(body, 2 + plen);
    body[2 + plen] = crc & 0xFF;
    body[3 + plen] = crc >> 8;
    size_t n = plen + 4;
    if (cap < n + n / 254 + 3) return 0; // SOF + COBS (n + 1 + n/254) + 0x00
    out[0] = kSof;
    size_t m = cobsEncode(body, n, out + 1);
    out[1 + m] = 0;
    return m + 2;
}

bool FrameParser::feed(uint8_t b, Frame &out)
{
    switch (state_) {
    case IDLE:
        if (b == kSof) { state_ = FRAME; n_ = 0; }
        return false;
    case SKIP:
        if (b == 0) state_ = IDLE;
        return false;
    default:
        break;
    }
    if (b != 0) {
        if (n_ >= sizeof buf_) { dropped++; state_ = SKIP; return false; }
        buf_[n_++] = b;
        return false;
    }
    state_ = IDLE;
    uint8_t body[kMaxBody];
    size_t len = 0;
    if (!n_ || !cobsDecode(buf_, n_, body, sizeof body, len) || len < 4) { dropped++; return false; }
    uint16_t crc = (uint16_t)(body[len - 2] | body[len - 1] << 8);
    if (crc != crc16(body, len - 2)) { dropped++; return false; }
    out.type = body[0];
    out.seq = body[1];
    out.len = len - 4;
    memcpy(out.payload, body + 2, out.len);
    return true;
}

// ---------------------------------------------------------------------------
// fields

void Writer::str(const char *s)
{
    size_t len = s ? strlen(s) : 0;
    if (len > 255) len = 255;
    u8((uint8_t)len);
    bytes((const uint8_t *)s, len);
}

bool validUtf8Text(const char *s)
{
    const uint8_t *p = (const uint8_t *)s;
    while (*p) {
        uint8_t c = *p++;
        if (c < 0x20 || c == 0x7F) return false;
        if (c < 0x80) continue;
        int extra;
        uint8_t lo = 0x80, hi = 0xBF;
        if (c >= 0xC2 && c <= 0xDF) extra = 1;
        else if (c == 0xE0) { extra = 2; lo = 0xA0; }
        else if (c == 0xED) { extra = 2; hi = 0x9F; }
        else if (c >= 0xE1 && c <= 0xEF) extra = 2;
        else if (c == 0xF0) { extra = 3; lo = 0x90; }
        else if (c == 0xF4) { extra = 3; hi = 0x8F; }
        else if (c >= 0xF1 && c <= 0xF3) extra = 3;
        else return false;
        for (int k = 0; k < extra; k++) {
            uint8_t d = *p++;
            if (d < lo || d > hi) return false;
            lo = 0x80;
            hi = 0xBF;
        }
    }
    return true;
}

bool Reader::str(char *out, size_t maxLen)
{
    uint8_t len = u8();
    if (!ok) return false;
    if (len > maxLen || len > left()) { ok = false; return false; }
    memcpy(out, p + i, len);
    out[len] = 0;
    i += len;
    if (!validUtf8Text(out)) { badText = true; return false; }
    return true;
}

Status readWaypoint(Reader &r, Waypoint &w)
{
    w.id = r.u32();
    w.lat = r.i32();
    w.lon = r.i32();
    w.alt = r.i16();
    w.radius = r.u16();
    w.symbol = r.u8();
    w.flags = r.u8();
    r.str(w.name, 24);
    if (!r.ok) return S_MALFORMED;
    if (r.badText || !w.name[0]) return S_BAD_PARAM;
    if (w.lat < -900000000 || w.lat > 900000000 || w.lon < -1800000000 || w.lon > 1800000000) return S_BAD_PARAM;
    return S_OK;
}

void writeWaypoint(Writer &w, const Waypoint &wp)
{
    w.u32(wp.id);
    w.i32(wp.lat);
    w.i32(wp.lon);
    w.i16(wp.alt);
    w.u16(wp.radius);
    w.u8(wp.symbol);
    w.u8(wp.flags);
    w.str(wp.name);
}

Status readWaypoint2(Reader &r, Waypoint &w)
{
    uint8_t len = r.u8();
    if (!r.ok || len > r.left()) { r.ok = false; return S_MALFORMED; }
    Reader b(r.p + r.i, len);
    r.i += len; // whatever the body holds beyond the known fields is skipped
    Status st = readWaypoint(b, w);
    w.time = b.u32();
    if (!b.ok) return S_MALFORMED;
    return st;
}

void writeWaypoint2Body(Writer &w, const Waypoint &wp)
{
    writeWaypoint(w, wp);
    w.u32(wp.time);
}

void writeWaypoint2(Writer &w, const Waypoint &wp)
{
    uint8_t body[kWp2MaxBytes];
    Writer b(body, sizeof body);
    writeWaypoint2Body(b, wp);
    w.u8((uint8_t)b.n);
    w.bytes(body, b.n);
    if (!b.ok) w.ok = false;
}

// ---------------------------------------------------------------------------
// store

const Waypoint *WaypointStore::find(uint32_t id) const
{
    for (size_t i = 0; i < n_; i++)
        if (wp_[i].id == id) return &wp_[i];
    return nullptr;
}

const Waypoint *WaypointStore::findByName(const char *name) const
{
    for (size_t i = 0; i < n_; i++)
        if (strcmp(wp_[i].name, name) == 0) return &wp_[i];
    return nullptr;
}

Status WaypointStore::put(const Waypoint &w, bool keepTime)
{
    size_t i = 0;
    while (i < n_ && wp_[i].id != w.id) i++;
    if (i == n_) {
        if (n_ >= NAVLINK_MAX_WP) return S_FULL;
        n_++;
        wp_[i] = w;
        if (keepTime) wp_[i].time = 0;
    } else {
        uint32_t old = wp_[i].time;
        wp_[i] = w;
        if (keepTime) wp_[i].time = old;
    }
    rev_++;
    if ((w.id & 0x80000000u) && (w.id & kMarkSeqMax) > markSeq_) markSeq_ = w.id & kMarkSeqMax;
    return S_OK;
}

uint32_t waypointDigest(const WaypointStore &s)
{
    uint32_t sum = 0;
    for (size_t i = 0; i < s.count(); i++) {
        uint8_t body[kWp2MaxBytes];
        Writer w(body, sizeof body);
        writeWaypoint2Body(w, *s.at(i));
        sum += crc32(body, w.n);
    }
    return sum;
}

static char lowerAscii(char c) { return c >= 'A' && c <= 'Z' ? (char)(c + 32) : c; }

static int cmpName(const char *a, const char *b)
{
    while (*a && lowerAscii(*a) == lowerAscii(*b)) { a++; b++; }
    return (int)(uint8_t)lowerAscii(*a) - (int)(uint8_t)lowerAscii(*b);
}

size_t pickOrder(const WaypointStore &s, bool haveFix, double lat, double lon, uint16_t *order, size_t cap)
{
    double dist[NAVLINK_MAX_WP];
    size_t n = 0;
    for (size_t i = 0; i < s.count() && n < cap; i++) {
        const Waypoint *w = s.at(i);
        if (w->flags & 1) continue; // hidden
        dist[i] = haveFix ? nav::distanceM(lat, lon, w->lat / 1e7, w->lon / 1e7) : 0;
        order[n++] = (uint16_t)i;
    }
    // insertion sort: a few hundred comparisons at most
    for (size_t i = 1; i < n; i++) {
        uint16_t cur = order[i];
        const Waypoint *c = s.at(cur);
        size_t j = i;
        while (j > 0) {
            uint16_t prev = order[j - 1];
            const Waypoint *p = s.at(prev);
            bool cm = (c->id & 0x80000000u) != 0, pm = (p->id & 0x80000000u) != 0;
            bool before;
            if (cm != pm) before = cm;
            else if (cm) before = (c->id & 0x7FFFFFFFu) > (p->id & 0x7FFFFFFFu);
            else if (haveFix && dist[cur] != dist[prev]) before = dist[cur] < dist[prev];
            else before = cmpName(c->name, p->name) < 0;
            if (!before) break;
            order[j] = prev;
            j--;
        }
        order[j] = cur;
    }
    return n;
}

bool Server::deleteWaypoint(uint32_t id)
{
    if (!store_.del(id)) return false;
    dirty_ = true;
    storeChanged();
    return true;
}

static uint32_t nmeaId(const char *prefix, const char *name)
{
    uint32_t c = crc32((const uint8_t *)prefix, strlen(prefix));
    return crc32((const uint8_t *)name, strlen(name), c) & 0x7FFFFFFFu;
}

Status Server::importWaypoint(const char *name, int32_t lat, int32_t lon, bool *changed)
{
    if (changed) *changed = false;
    if (!name[0] || strlen(name) > 24 || !validUtf8Text(name)) return S_BAD_PARAM;
    Waypoint w;
    const Waypoint *old = store_.findByName(name);
    if (old) {
        w = *old;
        if (w.lat == lat && w.lon == lon) return S_OK; // nothing to save
    } else {
        w.id = nmeaId("nmea:", name);
        if (store_.find(w.id)) return S_EXISTS; // a 31 bit id clash with another name
        if (store_.count() >= NAVLINK_MAX_WP) return S_FULL;
        strncpy(w.name, name, sizeof w.name - 1);
        w.name[sizeof w.name - 1] = 0;
    }
    w.lat = lat;
    w.lon = lon;
    Status st = store_.put(w);
    if (st != S_OK) return st;
    if (changed) *changed = true;
    localStoreChange();
    return S_OK;
}

Status Server::importRoute(const char *routeName, const char (*names)[25], size_t n)
{
    if (routes_.staging()) return S_BUSY;
    if (n < 2) return S_BAD_PARAM;
    RouteInfo h;
    strncpy(h.name, routeName[0] ? routeName : "NMEA route", sizeof h.name - 1);
    h.name[sizeof h.name - 1] = 0;
    h.id = nmeaId("nmea:rte:", h.name);
    uint8_t recs[kMaxPointsPerImport * kPointBytes];
    if (n > kMaxPointsPerImport) return S_FULL;
    uint16_t count = 0;
    int32_t pla = 0, plo = 0;
    for (size_t i = 0; i < n; i++) {
        const Waypoint *w = store_.findByName(names[i]);
        if (!w) return S_NOT_FOUND;
        if (count && w->lat == pla && w->lon == plo) continue; // the same point twice in a row
        nav::RoutePoint p;
        p.lat = pla = w->lat;
        p.lon = plo = w->lon;
        strncpy(p.label, w->name, kMaxLabel);
        p.label[kMaxLabel] = 0;
        packPoint(p, recs + (size_t)count * kPointBytes);
        count++;
    }
    if (count < 2) return S_BAD_PARAM;
    h.npoints = count;
    Status st = routeFits(h);
    if (st != S_OK) return st;
    routes_.begin(0, h);
    routes_.append(recs, count);
    uint32_t len = 0;
    st = commitStagedRoute(len);
    if (st != S_OK) return st;
    storeChanged();
    return S_OK;
}

bool Server::gotoWaypoint(uint32_t id, uint32_t nowMs)
{
    const Waypoint *w = store_.find(id);
    if (!w) return false;
    eng_.startGoto(w->lat / 1e7, w->lon / 1e7, w->name, w->radius, nowMs);
    dirty_ = true;
    return true;
}

Status markWaypoint(WaypointStore &s, double lat, double lon, int altM, Waypoint *out, uint32_t timeUtc)
{
    if (s.count() >= NAVLINK_MAX_WP) return S_FULL;
    // the next number after the sequence; a live id above it cannot exist (puts raise the sequence), the loop is a safety net
    uint32_t n = s.markSeq();
    do {
        if (n >= kMarkSeqMax) return S_FULL; // used up: never wrap around to a number handed out before
        n++;
    } while (s.find(0x80000000u | n));
    Waypoint w;
    w.id = 0x80000000u | n;
    w.lat = (int32_t)(lat * 1e7 + (lat < 0 ? -0.5 : 0.5));
    w.lon = (int32_t)(lon * 1e7 + (lon < 0 ? -0.5 : 0.5));
    w.alt = altM < -32767 ? (int16_t)-32768 : altM > 32767 ? (int16_t)32767 : (int16_t)altM;
    w.time = timeUtc >= kMinMarkTime ? timeUtc : 0;
    snprintf(w.name, sizeof w.name, "Mark %u", (unsigned)n);
    Status st = s.put(w); // raises the sequence to n
    if (st == S_OK && out) *out = w;
    return st;
}

Status markAndSave(WaypointStore &s, double lat, double lon, int altM, uint32_t timeUtc, bool (*save)(void *), void *ctx, Waypoint *out)
{
    uint32_t seq = s.markSeq(), rev = s.rev();
    Waypoint w;
    Status st = markWaypoint(s, lat, lon, altM, &w, timeUtc);
    if (st != S_OK) return st;
    if (save && !save(ctx)) {
        s.del(w.id);
        s.setRev(rev);
        s.setMarkSeq(seq);
        return S_INTERNAL;
    }
    if (out) *out = w;
    return S_OK;
}

size_t WaypointStore::del(uint32_t id)
{
    for (size_t i = 0; i < n_; i++) {
        if (wp_[i].id == id) {
            for (size_t k = i + 1; k < n_; k++) wp_[k - 1] = wp_[k];
            n_--;
            rev_++;
            return 1;
        }
    }
    return 0;
}

void WaypointStore::clear()
{
    if (n_) rev_++;
    n_ = 0;
}

// ---------------------------------------------------------------------------
// route points and the route store

Status readRoutePoint(Reader &r, nav::RoutePoint &p)
{
    p.lat = r.i32();
    p.lon = r.i32();
    p.flags = r.u8();
    char label[kMaxLabel + 1] = "";
    r.str(label, kMaxLabel);
    if (!r.ok) return S_MALFORMED;
    if (r.badText || p.lat < -900000000 || p.lat > 900000000 || p.lon < -1800000000 || p.lon > 1800000000) return S_BAD_PARAM;
    strncpy(p.label, label, kMaxLabel);
    p.label[kMaxLabel] = 0;
    return S_OK;
}

void writeRoutePoint(Writer &w, const nav::RoutePoint &p)
{
    w.i32(p.lat);
    w.i32(p.lon);
    w.u8(p.flags);
    w.str(p.label);
}

void packPoint(const nav::RoutePoint &p, uint8_t *rec)
{
    Writer w(rec, kPointBytes);
    w.i32(p.lat);
    w.i32(p.lon);
    w.u8(p.flags);
    bool end = false;
    for (size_t i = 0; i < kMaxLabel; i++) {
        uint8_t c = end ? 0 : (uint8_t)p.label[i];
        if (!c) end = true;
        w.u8(c);
    }
}

bool unpackPoint(const uint8_t *rec, nav::RoutePoint &p)
{
    Reader r(rec, kPointBytes);
    p.lat = r.i32();
    p.lon = r.i32();
    p.flags = r.u8();
    for (size_t i = 0; i < kMaxLabel; i++) p.label[i] = (char)r.u8();
    p.label[kMaxLabel] = 0;
    if (p.lat < -900000000 || p.lat > 900000000 || p.lon < -1800000000 || p.lon > 1800000000) return false;
    return validUtf8Text(p.label);
}

const RouteInfo *RouteStore::find(uint32_t id) const
{
    for (size_t i = 0; i < n_; i++)
        if (rt_[i].id == id) return &rt_[i];
    return nullptr;
}

size_t RouteStore::del(uint32_t id)
{
    for (size_t i = 0; i < n_; i++) {
        if (rt_[i].id != id) continue;
        for (size_t k = i + 1; k < n_; k++) rt_[k - 1] = rt_[k];
        n_--;
        return 1;
    }
    return 0;
}

void RouteStore::clear()
{
    n_ = 0;
}

void RouteStore::begin(uint8_t owner, const RouteInfo &hdr)
{
    stage_ = hdr;
    stage_.pts = stagedBuf_;
    staging_ = true;
    owner_ = owner;
    next_ = 0;
    crc_ = 0;
}

bool RouteStore::append(const uint8_t *recs, uint16_t count)
{
    if (!staging_ || next_ + count > stage_.npoints) return false;
    memcpy(stagedBuf_ + (size_t)next_ * kPointBytes, recs, (size_t)count * kPointBytes);
    next_ = (uint16_t)(next_ + count);
    return true;
}

bool RouteStore::commitStaged(uint32_t lengthM)
{
    if (!staging_ || next_ != stage_.npoints) return false;
    haveReplaced_ = false;
    size_t at = n_;
    for (size_t i = 0; i < n_; i++)
        if (rt_[i].id == stage_.id) { replaced_ = rt_[i]; replacedAt_ = i; haveReplaced_ = true; at = i; break; }
    if (at == n_) {
        if (n_ >= NAVLINK_MAX_RT) return false;
        n_++;
    }
    rt_[at] = stage_;
    rt_[at].lengthM = lengthM;
    staging_ = false;
    return true;
}

void RouteStore::rollbackStaged()
{
    if (haveReplaced_) {
        rt_[replacedAt_] = replaced_;
    } else {
        del(stage_.id);
    }
    haveReplaced_ = false;
}

bool RouteStore::attach(const uint8_t *section, size_t len)
{
    return parseState(section, len, nullptr, this, nullptr);
}

// ---------------------------------------------------------------------------
// persistence: 'N' 'L' version, rev, waypoints, config, navigation target, routes
// version 1 ended after the target (goto only); version 2 adds the route fields and the routes.

static const uint8_t kMagic0 = 'N', kMagic1 = 'L', kStateVersion = 2;

static bool put(Sink &s, Writer &w) { return s.write(w.p, w.n) && w.ok; }

bool saveState(Sink &out, const WaypointStore &s, const RouteStore &rs, const nav::Engine &e)
{
    uint8_t tmp[96];
    {
        Writer w(tmp, sizeof tmp);
        w.u8(kMagic0);
        w.u8(kMagic1);
        w.u8(kStateVersion);
        w.u32(s.rev());
        w.u8((uint8_t)s.count());
        if (!put(out, w)) return false;
    }
    for (size_t i = 0; i < s.count(); i++) {
        Writer w(tmp, sizeof tmp);
        writeWaypoint(w, *s.at(i));
        if (!put(out, w)) return false;
    }
    const nav::State &st = e.state();
    {
        Writer w(tmp, sizeof tmp);
        const nav::Config &c = e.config();
        w.u16(c.radiusM);
        w.u16(c.corridorM);
        for (int i = 0; i < 3; i++) w.u16(c.alertM[i]);
        w.u8(c.autoAdvance);
        w.u16(c.minHeadingKmh10);
        w.u8(st.active ? (uint8_t)st.mode : 0);
        w.u8(st.paused ? 1 : 0);
        w.i32((int32_t)(st.targetLat * 1e7 + (st.targetLat < 0 ? -0.5 : 0.5)));
        w.i32((int32_t)(st.targetLon * 1e7 + (st.targetLon < 0 ? -0.5 : 0.5)));
        w.u16(st.radiusM);
        w.str(st.name);
        w.u32(st.routeId);
        w.u16(st.leg);
        w.u8(st.reversed ? 1 : 0);
        w.u8((uint8_t)rs.count());
        if (!put(out, w)) return false;
    }
    for (size_t i = 0; i < rs.count(); i++) {
        const RouteInfo &ri = *rs.at(i);
        Writer w(tmp, sizeof tmp);
        w.u32(ri.id);
        w.u8(ri.flags);
        w.u16(ri.corridor);
        w.u16(ri.npoints);
        w.u32(ri.lengthM);
        w.str(ri.name);
        if (!put(out, w)) return false;
        if (!out.write(ri.pts, (size_t)ri.npoints * kPointBytes)) return false; // straight from where it lives
    }
    // 0.11 sections after the routes (older firmware never reads this far)
    bool anyTime = false;
    for (size_t i = 0; i < s.count(); i++) anyTime |= s.at(i)->time != 0;
    if (anyTime) {
        Writer w(tmp, sizeof tmp);
        w.u8('T');
        w.u16((uint16_t)(1 + 4 * s.count()));
        w.u8((uint8_t)s.count());
        if (!put(out, w)) return false;
        for (size_t i = 0; i < s.count(); i++) {
            Writer t(tmp, sizeof tmp);
            t.u32(s.at(i)->time);
            if (!put(out, t)) return false;
        }
    }
    if (s.markSeq()) {
        Writer w(tmp, sizeof tmp);
        w.u8('M');
        w.u16(4);
        w.u32(s.markSeq());
        if (!put(out, w)) return false;
    }
    return true;
}

// Sections after the routes. Lenient on purpose: a section that does not fit or does not match is ignored, the rest stays loaded.
static void readSections(Reader &r, WaypointStore &s)
{
    while (r.left() >= 3) {
        uint8_t tag = r.u8();
        uint16_t len = r.u16();
        if (len > r.left()) return; // damaged tail
        Reader b(r.p + r.i, len);
        r.i += len;
        if (tag == 'T') {
            uint8_t cnt = b.u8();
            if (b.ok && cnt == s.count() && b.left() >= 4u * cnt)
                for (uint8_t i = 0; i < cnt; i++) s.setTime(i, b.u32());
        } else if (tag == 'M') {
            uint32_t m = b.u32();
            if (b.ok && m <= kMarkSeqMax && m > s.markSeq()) s.setMarkSeq(m); // never below the highest live mark
        }
        // other tags: written by a later firmware, skipped
    }
}

struct CountSink : Sink {
    size_t n = 0;
    bool write(const uint8_t *, size_t len) override { n += len; return true; }
};

size_t stateSize(const WaypointStore &s, const RouteStore &r, const nav::Engine &e)
{
    CountSink c;
    saveState(c, s, r, e);
    return c.n;
}

// Pass 0 validates the whole image, pass 1 applies it; nothing is touched if pass 0 fails.
bool parseState(const uint8_t *in, size_t n, WaypointStore *s, RouteStore *rs, nav::Engine *e)
{
    for (int pass = 0; pass < 2; pass++) {
        bool apply = pass == 1;
        Reader r(in, n);
        if (r.u8() != kMagic0 || r.u8() != kMagic1) return false;
        uint8_t ver = r.u8();
        if (ver != 1 && ver != 2) return false;
        uint32_t rev = r.u32();
        uint8_t cnt = r.u8();
        if (cnt > NAVLINK_MAX_WP) return false;
        if (apply && s) s->clear();
        for (uint8_t i = 0; i < cnt; i++) {
            Waypoint w;
            if (readWaypoint(r, w) != S_OK) return false;
            if (apply && s) s->put(w);
        }
        nav::Config c;
        c.radiusM = r.u16();
        c.corridorM = r.u16();
        for (int i = 0; i < 3; i++) c.alertM[i] = r.u16();
        c.autoAdvance = r.u8();
        c.minHeadingKmh10 = r.u16();
        uint8_t mode = r.u8(), paused = r.u8();
        int32_t lat = r.i32(), lon = r.i32();
        uint16_t radius = r.u16();
        char name[25];
        r.str(name, 24);
        uint32_t routeId = 0;
        uint16_t leg = 0;
        uint8_t reversed = 0, rcount = 0;
        if (ver >= 2) {
            routeId = r.u32();
            leg = r.u16();
            reversed = r.u8();
            rcount = r.u8();
        }
        if (!r.ok || r.badText || mode > 2 || paused > 1 || reversed > 1 || lat < -900000000 || lat > 900000000 || lon < -1800000000 || lon > 1800000000) return false;
        if (rcount > NAVLINK_MAX_RT) return false;
        if (apply && rs) rs->n_ = 0;
        for (uint8_t i = 0; i < rcount; i++) {
            RouteInfo ri;
            ri.id = r.u32();
            ri.flags = r.u8();
            ri.corridor = r.u16();
            ri.npoints = r.u16();
            ri.lengthM = r.u32();
            r.str(ri.name, 24);
            if (!r.ok || r.badText || ri.npoints < 1 || ri.npoints > NAV_MAX_ROUTE_PTS) return false;
            size_t bytes = (size_t)ri.npoints * kPointBytes;
            if (r.left() < bytes) return false;
            ri.pts = in + r.i;
            if (!apply) {
                for (uint16_t k = 0; k < ri.npoints; k++) {
                    nav::RoutePoint p;
                    if (!unpackPoint(ri.pts + (size_t)k * kPointBytes, p)) return false;
                }
            } else if (rs) {
                rs->rt_[rs->n_++] = ri;
            }
            r.i += bytes;
        }
        if (apply) {
            if (s) {
                s->setRev(rev);
                readSections(r, *s);
            }
            if (e) {
                e->setConfig(c);
                // after a reboot navigation always comes back paused: one press continues
                if (mode == nav::MODE_GOTO) e->restoreGoto(lat / 1e7, lon / 1e7, name, radius, true);
                else if (mode == nav::MODE_ROUTE && rs) {
                    const RouteInfo *ri = rs->find(routeId);
                    if (ri) e->restoreRoute(ri->id, ri->name, ri->corridor, (ri->flags & 1) != 0, StoredPoints(*ri), reversed != 0, leg);
                }
            }
        }
    }
    return true;
}

bool loadState(WaypointStore &s, RouteStore &r, nav::Engine &e, const uint8_t *in, size_t n)
{
    return parseState(in, n, &s, &r, &e);
}

bool reattachRoutes(RouteStore &r, const uint8_t *in, size_t n)
{
    return parseState(in, n, nullptr, &r, nullptr);
}

// ---------------------------------------------------------------------------
// nav state record

size_t encodeNavState(const nav::State &st, uint8_t *out, size_t cap)
{
    Writer w(out, cap);
    w.u8((st.active ? 1 : 0) | (st.paused ? 2 : 0) | (st.gpsOk ? 4 : 0) | (st.arrived ? 8 : 0) | (st.offRoute ? 16 : 0));
    w.u8(st.mode);
    w.u32(st.routeId);
    w.u16(st.leg);
    w.u16(st.legs);
    w.i32((int32_t)(st.targetLat * 1e7 + (st.targetLat < 0 ? -0.5 : 0.5)));
    w.i32((int32_t)(st.targetLon * 1e7 + (st.targetLon < 0 ? -0.5 : 0.5)));
    w.u16(st.haveFix ? (uint16_t)(st.bearingDeg * 100.0f + 0.5f) % 36000 : 0);
    w.u16(st.headingFresh ? (uint16_t)(st.headingDeg * 100.0f + 0.5f) % 36000 : 0xFFFF);
    w.u32(st.distanceDm);
    w.i32(st.xteCm);
    w.u32(st.remainingM);
    w.u32(st.etaS);
    float cm = st.speedMs * 100.0f;
    w.u16(cm < 0 ? 0 : cm > 65535 ? 65535 : (uint16_t)(cm + 0.5f));
    return w.ok ? w.n : 0;
}

// ---------------------------------------------------------------------------
// server

void Server::send(uint8_t channel, uint8_t type, const uint8_t *payload, size_t len)
{
    uint8_t buf[kMaxEncoded];
    size_t n = encodeFrame(type, seq_++, payload, len, buf, sizeof buf);
    if (n && emit_) emit_(ctx_, channel, buf, n);
}

void Server::reply(uint8_t channel, uint8_t type, uint8_t seq, uint8_t status, const uint8_t *body, size_t blen)
{
    uint8_t pl[kMaxPayload];
    if (blen > kMaxPayload - 1) { status = S_INTERNAL; blen = 0; }
    pl[0] = status;
    if (blen) memcpy(pl + 1, body, blen);
    uint8_t buf[kMaxEncoded];
    size_t n = encodeFrame(type | 0x80, seq, pl, 1 + blen, buf, sizeof buf);
    if (n && emit_) emit_(ctx_, channel, buf, n);
}

void Server::hello(uint8_t ch, const Frame &f)
{
    Reader r(f.payload, f.len);
    uint8_t ver = r.u8();
    if (!r.ok) { reply(ch, f.type, f.seq, S_MALFORMED); return; }
    mask_[ch] = 0;
    uint8_t b[kMaxPayload];
    Writer w(b, sizeof b);
    w.u8(kProtoVersion);
    w.u16(kMaxBody);
    w.u32(caps_.features);
    w.u16(caps_.maxWp);
    w.u16(caps_.maxRt);
    w.u16(caps_.maxPts);
    w.u16((uint16_t)store_.count());
    w.u16((uint16_t)routes_.count());
    w.u32(store_.rev());
    w.u32(caps_.freeBytes ? caps_.freeBytes() : 0);
    w.bytes(caps_.deviceId, 8);
    w.str(caps_.model);
    w.str(caps_.fw);
    reply(ch, f.type, f.seq, ver == kProtoVersion ? S_OK : S_BAD_PARAM, b, w.n);
}

// WP_PUT (v1 records: a replaced waypoint keeps its time, a new one gets 0) and WP_PUT2 (wp2 records: the host's time is
// stored, 0 included). Same validation and statuses for both.
void Server::wpPut(uint8_t ch, const Frame &f, bool v2)
{
    if (v2 && !(caps_.features & F_WP_EXT)) { reply(ch, f.type, f.seq, S_UNKNOWN_TYPE); return; }
    uint8_t count = 0;
    size_t added = 0;
    for (int pass = 0; pass < 2; pass++) { // pass 0 validates everything, pass 1 stores
        Reader r(f.payload, f.len);
        count = r.u8();
        if (!r.ok || count == 0) { reply(ch, f.type, f.seq, S_MALFORMED); return; }
        for (uint8_t i = 0; i < count; i++) {
            Waypoint w;
            Status st = v2 ? readWaypoint2(r, w) : readWaypoint(r, w);
            if (st != S_OK) { reply(ch, f.type, f.seq, st); return; }
            if (pass == 0) {
                if (!store_.find(w.id)) added++;
            } else if (store_.put(w, !v2) != S_OK) {
                reply(ch, f.type, f.seq, S_FULL);
                return;
            }
        }
        if (pass == 0 && store_.count() + added > NAVLINK_MAX_WP) { reply(ch, f.type, f.seq, S_FULL); return; }
    }
    dirty_ = true;
    uint8_t body[1] = {count};
    reply(ch, f.type, f.seq, S_OK, body, 1);
    storeChanged();
}

void Server::wpDel(uint8_t ch, const Frame &f)
{
    Reader r(f.payload, f.len);
    uint8_t mode = r.u8(), count = r.u8();
    if (!r.ok || mode > 1) { reply(ch, f.type, f.seq, r.ok ? S_BAD_PARAM : S_MALFORMED); return; }
    size_t deleted = 0;
    if (mode == 1) {
        deleted = store_.count();
        store_.clear();
    } else {
        if (r.left() < (size_t)count * 4) { reply(ch, f.type, f.seq, S_MALFORMED); return; }
        for (uint8_t i = 0; i < count; i++) deleted += store_.del(r.u32());
    }
    uint8_t body[2] = {(uint8_t)(deleted & 0xFF), (uint8_t)(deleted >> 8)};
    reply(ch, f.type, f.seq, S_OK, body, 2);
    if (deleted) {
        dirty_ = true;
        storeChanged();
    }
}

void Server::storeChanged()
{
    nav::Event ev;
    ev.code = nav::EV_STORE_CHANGED;
    ev.value = (int32_t)store_.rev();
    onEvent(ev);
}

void Server::wpList(uint8_t ch, const Frame &f, bool v2)
{
    if (v2 && !(caps_.features & F_WP_EXT)) { reply(ch, f.type, f.seq, S_UNKNOWN_TYPE); return; }
    Reader r(f.payload, f.len);
    uint16_t start = r.u16();
    uint8_t maxN = r.u8();
    if (!r.ok) { reply(ch, f.type, f.seq, S_MALFORMED); return; }
    if (!maxN) maxN = 255;
    uint8_t b[kMaxPayload - 1];
    Writer w(b, sizeof b);
    w.u16((uint16_t)store_.count());
    w.u8(0); // count, patched below
    uint8_t cnt = 0;
    for (size_t i = start; i < store_.count() && cnt < maxN; i++) {
        uint8_t tmp[kWp2MaxBytes];
        Writer rec(tmp, sizeof tmp);
        if (v2) writeWaypoint2(rec, *store_.at(i));
        else writeWaypoint(rec, *store_.at(i));
        if (w.n + rec.n > sizeof b) break;
        w.bytes(tmp, rec.n);
        cnt++;
    }
    b[2] = cnt;
    reply(ch, f.type, f.seq, S_OK, b, w.n);
}

// STORE_DIGEST: request empty (both) or which:u8 (bit 0 waypoints, bit 1 routes); a part not asked for answers digest 0.
void Server::storeDigest(uint8_t ch, const Frame &f)
{
    if (!(caps_.features & F_STORE_DIGEST)) { reply(ch, f.type, f.seq, S_UNKNOWN_TYPE); return; }
    uint8_t which = f.len ? f.payload[0] : 3;
    if (which & ~3) { reply(ch, f.type, f.seq, S_BAD_PARAM); return; }
    uint8_t b[16];
    Writer w(b, sizeof b);
    w.u32(store_.rev());
    w.u16((uint16_t)store_.count());
    w.u16((uint16_t)routes_.count());
    w.u32((which & 1) ? waypointDigest(store_) : 0);
    w.u32((which & 2) ? routeDigest(routes_) : 0);
    reply(ch, f.type, f.seq, S_OK, b, w.n);
}

void Server::navGoto(uint8_t ch, const Frame &f, uint32_t now)
{
    Reader r(f.payload, f.len);
    uint8_t kind = r.u8();
    if (!r.ok) { reply(ch, f.type, f.seq, S_MALFORMED); return; }
    if (kind == 0) {
        uint32_t id = r.u32();
        if (!r.ok) { reply(ch, f.type, f.seq, S_MALFORMED); return; }
        if (!gotoWaypoint(id, now)) { reply(ch, f.type, f.seq, S_NOT_FOUND); return; }
    } else if (kind == 1) {
        int32_t lat = r.i32(), lon = r.i32();
        char name[25] = "";
        if (r.ok && r.left()) r.str(name, 24);
        if (!r.ok) { reply(ch, f.type, f.seq, S_MALFORMED); return; }
        if (r.badText || lat < -900000000 || lat > 900000000 || lon < -1800000000 || lon > 1800000000) { reply(ch, f.type, f.seq, S_BAD_PARAM); return; }
        eng_.startGoto(lat / 1e7, lon / 1e7, name[0] ? name : "target", 0, now);
    } else {
        reply(ch, f.type, f.seq, S_BAD_PARAM);
        return;
    }
    dirty_ = true;
    reply(ch, f.type, f.seq, S_OK);
}

void Server::navCtrl(uint8_t ch, const Frame &f, uint32_t now)
{
    Reader r(f.payload, f.len);
    uint8_t op = r.u8();
    if (!r.ok) { reply(ch, f.type, f.seq, S_MALFORMED); return; }
    Status st = S_OK;
    switch (op) {
    case 0: eng_.stop(now); dirty_ = true; break;
    case 1: if (eng_.pause()) dirty_ = true; else st = S_BAD_STATE; break;
    case 2: if (eng_.resume(now)) dirty_ = true; else st = S_BAD_STATE; break;
    case 3: if (eng_.next(now)) dirty_ = true; else st = S_BAD_STATE; break;     // next / previous / restart / reverse: routes only
    case 4: if (eng_.previous(now)) dirty_ = true; else st = S_BAD_STATE; break;
    case 5: if (eng_.restart(now)) dirty_ = true; else st = S_BAD_STATE; break;
    case 6: if (eng_.reverseRoute(now)) dirty_ = true; else st = S_BAD_STATE; break;
    default: st = S_BAD_PARAM; break;
    }
    reply(ch, f.type, f.seq, st);
}

// ---------------------------------------------------------------------------
// routes

static constexpr uint32_t kRouteOverheadBytes = 40; // header of a route in the persisted state, worst case

static uint32_t routeLength(const uint8_t *pts, uint16_t n, bool loop, bool &legTooLong)
{
    double total = 0;
    legTooLong = false;
    nav::RoutePoint a, b, first;
    for (uint16_t i = 0; i < n; i++) {
        unpackPoint(pts + (size_t)i * kPointBytes, b);
        if (i == 0) first = b;
        else {
            double d = nav::distanceM(a.lat / 1e7, a.lon / 1e7, b.lat / 1e7, b.lon / 1e7);
            if (d > 200000.0) legTooLong = true;
            total += d;
        }
        a = b;
    }
    if (loop && n > 1) total += nav::distanceM(a.lat / 1e7, a.lon / 1e7, first.lat / 1e7, first.lon / 1e7);
    return total > 4e9 ? 0xFFFFFFFFu : (uint32_t)(total + 0.5);
}

Status Server::routeFits(const RouteInfo &h)
{
    if (h.npoints > caps_.maxPts) return S_FULL;
    const RouteInfo *old = routes_.find(h.id);
    if (!old && routes_.count() >= caps_.maxRt) return S_FULL;
    if (caps_.storeCapacity) {
        size_t now = stateSize(store_, routes_, eng_);
        size_t gain = (size_t)h.npoints * kPointBytes + kRouteOverheadBytes;
        size_t loss = old ? (size_t)old->npoints * kPointBytes + kRouteOverheadBytes : 0;
        if (now + gain - loss > caps_.storeCapacity) return S_FULL;
    }
    return S_OK;
}

void Server::rtBegin(uint8_t ch, const Frame &f)
{
    if (routes_.staging() && routes_.owner() != ch) { reply(ch, f.type, f.seq, S_BUSY); return; }
    Reader r(f.payload, f.len);
    RouteInfo h;
    h.id = r.u32();
    h.flags = r.u8();
    h.corridor = r.u16();
    h.npoints = r.u16();
    uint32_t hostLength = r.u32();
    (void)hostLength; // the device computes it
    r.str(h.name, 24);
    if (!r.ok) { reply(ch, f.type, f.seq, S_MALFORMED); return; }
    if (r.badText || !h.name[0] || (h.flags & ~1) || (h.corridor && (h.corridor < 5 || h.corridor > 5000)) || h.npoints < 2) {
        reply(ch, f.type, f.seq, S_BAD_PARAM);
        return;
    }
    Status fit = routeFits(h);
    if (fit != S_OK) { reply(ch, f.type, f.seq, fit); return; }
    routes_.begin(ch, h);
    reply(ch, f.type, f.seq, S_OK);
}

void Server::rtPoints(uint8_t ch, const Frame &f)
{
    if (!routes_.staging()) { reply(ch, f.type, f.seq, S_BAD_STATE); return; }
    if (routes_.owner() != ch) { reply(ch, f.type, f.seq, S_BUSY); return; }
    Reader r(f.payload, f.len);
    uint16_t start = r.u16();
    uint8_t count = r.u8();
    if (!r.ok || count == 0 || count > 24) { reply(ch, f.type, f.seq, S_MALFORMED); return; }
    uint8_t recs[24 * kPointBytes];
    uint16_t wireOff[25];
    for (uint8_t i = 0; i < count; i++) {
        wireOff[i] = (uint16_t)r.i;
        nav::RoutePoint p;
        Status st = readRoutePoint(r, p);
        if (st != S_OK) { reply(ch, f.type, f.seq, st); return; }
        packPoint(p, recs + (size_t)i * kPointBytes);
    }
    wireOff[count] = (uint16_t)r.i;
    uint16_t next = routes_.nextExpected();
    uint8_t body[2] = {(uint8_t)(next & 0xFF), (uint8_t)(next >> 8)};
    if ((uint32_t)start + count > routes_.stagedInfo().npoints) { reply(ch, f.type, f.seq, S_BAD_PARAM, body, 2); return; }
    if (start > next) { reply(ch, f.type, f.seq, S_BAD_STATE, body, 2); return; }
    uint16_t skip = (uint16_t)(next - start); // points of this chunk that are already held
    if (skip < count) {
        routes_.crcRef() = crc32(f.payload + wireOff[skip], wireOff[count] - wireOff[skip], routes_.crcRef());
        routes_.append(recs + (size_t)skip * kPointBytes, (uint16_t)(count - skip));
        next = routes_.nextExpected();
        body[0] = (uint8_t)(next & 0xFF);
        body[1] = (uint8_t)(next >> 8);
    }
    reply(ch, f.type, f.seq, S_OK, body, 2);
}

// Finishes the staged route: length check, commit, capacity check, save. Leaves nothing staged on failure.
Status Server::commitStagedRoute(uint32_t &len)
{
    bool tooLong;
    const RouteInfo &h = routes_.stagedInfo();
    len = routeLength(h.pts, h.npoints, (h.flags & 1) != 0, tooLong);
    if (tooLong) { routes_.abort(); return S_BAD_PARAM; }
    if (!routes_.commitStaged(len)) { routes_.abort(); return S_FULL; }
    if (caps_.storeCapacity && stateSize(store_, routes_, eng_) > caps_.storeCapacity) {
        routes_.rollbackStaged();
        return S_FULL;
    }
    store_.setRev(store_.rev() + 1);
    if (persist_ && !persist_(persistCtx_)) { // the old copy stays valid; the staged one is dropped
        routes_.rollbackStaged();
        store_.setRev(store_.rev() - 1);
        return S_INTERNAL;
    }
    return S_OK;
}

void Server::rtEnd(uint8_t ch, const Frame &f)
{
    if (!routes_.staging()) { reply(ch, f.type, f.seq, S_BAD_STATE); return; }
    if (routes_.owner() != ch) { reply(ch, f.type, f.seq, S_BUSY); return; }
    Reader r(f.payload, f.len);
    uint32_t crc = r.u32();
    if (!r.ok) { reply(ch, f.type, f.seq, S_MALFORMED); return; }
    if (routes_.nextExpected() != routes_.stagedInfo().npoints) { reply(ch, f.type, f.seq, S_BAD_STATE); return; }
    if (crc != routes_.stagedCrc()) { routes_.abort(); reply(ch, f.type, f.seq, S_CRC_MISMATCH); return; }
    uint32_t len = 0;
    Status st = commitStagedRoute(len);
    if (st != S_OK) { reply(ch, f.type, f.seq, st); return; }
    uint8_t b[8];
    Writer w(b, sizeof b);
    w.u32(len);
    w.u32(store_.rev());
    reply(ch, f.type, f.seq, S_OK, b, w.n);
    storeChanged();
}

void Server::rtDel(uint8_t ch, const Frame &f)
{
    Reader r(f.payload, f.len);
    uint8_t mode = r.u8(), count = r.u8();
    if (!r.ok || mode > 1) { reply(ch, f.type, f.seq, r.ok ? S_BAD_PARAM : S_MALFORMED); return; }
    if (mode == 0 && r.left() < (size_t)count * 4) { reply(ch, f.type, f.seq, S_MALFORMED); return; }
    RouteStore::IndexBackup undo; // a failed save puts the index back
    routes_.backup(undo);
    size_t before = routes_.count(), deleted = 0;
    if (mode == 1) {
        deleted = before;
        routes_.clear();
    } else {
        for (uint8_t i = 0; i < count; i++) deleted += routes_.del(r.u32());
    }
    if (deleted) {
        store_.setRev(store_.rev() + 1);
        if (persist_ && !persist_(persistCtx_)) {
            routes_.restore(undo);
            store_.setRev(store_.rev() - 1);
            reply(ch, f.type, f.seq, S_INTERNAL);
            return;
        }
        // the route being followed goes with it
        const nav::State &st = eng_.state();
        if (st.active && st.mode == nav::MODE_ROUTE && !routes_.find(st.routeId)) {
            eng_.stop(0);
            nav::Event e;
            while (eng_.popEvent(e)) onEvent(e);
        }
        dirty_ = true;
    }
    uint8_t body[2] = {(uint8_t)(deleted & 0xFF), (uint8_t)(deleted >> 8)};
    reply(ch, f.type, f.seq, S_OK, body, 2);
    if (deleted) storeChanged();
}

static void writeRouteEntry(Writer &w, const RouteInfo &ri)
{
    w.u32(ri.id);
    w.u8(ri.flags);
    w.u16(ri.corridor);
    w.u16(ri.npoints);
    w.u32(ri.lengthM);
    w.str(ri.name);
}

uint32_t routeDigest(const RouteStore &rs)
{
    uint32_t sum = 0;
    for (size_t i = 0; i < rs.count(); i++) {
        const RouteInfo &ri = *rs.at(i);
        uint8_t tmp[48];
        Writer h(tmp, sizeof tmp);
        h.u32(ri.id);
        h.u8(ri.flags);
        h.u16(ri.corridor);
        h.u16(ri.npoints);
        h.str(ri.name);
        uint32_t c = crc32(tmp, h.n);
        for (uint16_t k = 0; k < ri.npoints; k++) {
            nav::RoutePoint p;
            unpackPoint(ri.pts + (size_t)k * kPointBytes, p); // the points were validated when the route was stored or loaded
            Writer pw(tmp, sizeof tmp);
            writeRoutePoint(pw, p);
            c = crc32(tmp, pw.n, c);
        }
        sum += c;
    }
    return sum;
}

void Server::rtList(uint8_t ch, const Frame &f)
{
    Reader r(f.payload, f.len);
    uint16_t start = r.u16();
    uint8_t maxN = r.u8();
    if (!r.ok) { reply(ch, f.type, f.seq, S_MALFORMED); return; }
    if (!maxN) maxN = 255;
    uint8_t b[kMaxPayload - 1];
    Writer w(b, sizeof b);
    w.u16((uint16_t)routes_.count());
    w.u8(0);
    uint8_t cnt = 0;
    for (size_t i = start; i < routes_.count() && cnt < maxN; i++) {
        uint8_t tmp[48];
        Writer rec(tmp, sizeof tmp);
        writeRouteEntry(rec, *routes_.at(i));
        if (w.n + rec.n > sizeof b) break;
        w.bytes(tmp, rec.n);
        cnt++;
    }
    b[2] = cnt;
    reply(ch, f.type, f.seq, S_OK, b, w.n);
}

void Server::rtGet(uint8_t ch, const Frame &f)
{
    Reader r(f.payload, f.len);
    uint32_t id = r.u32();
    uint16_t start = r.u16();
    uint8_t maxN = r.u8();
    if (!r.ok) { reply(ch, f.type, f.seq, S_MALFORMED); return; }
    const RouteInfo *ri = routes_.find(id);
    if (!ri) { reply(ch, f.type, f.seq, S_NOT_FOUND); return; }
    if (!maxN) maxN = 255;
    uint8_t b[kMaxPayload - 1];
    Writer w(b, sizeof b);
    w.u16(ri->npoints);
    w.u16(start);
    w.u8(0);
    uint8_t cnt = 0;
    for (size_t i = start; i < ri->npoints && cnt < maxN; i++) {
        nav::RoutePoint p;
        if (!unpackPoint(ri->pts + i * kPointBytes, p)) break;
        uint8_t tmp[32];
        Writer rec(tmp, sizeof tmp);
        writeRoutePoint(rec, p);
        if (w.n + rec.n > sizeof b) break;
        w.bytes(tmp, rec.n);
        cnt++;
    }
    b[4] = cnt;
    reply(ch, f.type, f.seq, S_OK, b, w.n);
}

void Server::navRoute(uint8_t ch, const Frame &f, uint32_t now)
{
    Reader r(f.payload, f.len);
    uint32_t id = r.u32();
    uint8_t reverse = r.u8(), mode = r.u8();
    uint16_t idx = r.u16();
    if (!r.ok) { reply(ch, f.type, f.seq, S_MALFORMED); return; }
    const RouteInfo *ri = routes_.find(id);
    if (!ri) { reply(ch, f.type, f.seq, S_NOT_FOUND); return; }
    uint16_t legs = (uint16_t)(ri->npoints + ((ri->flags & 1) ? 1 : 0));
    if (reverse > 1 || mode > 2 || (mode == 2 && idx >= legs)) { reply(ch, f.type, f.seq, S_BAD_PARAM); return; }
    if (!eng_.startRoute(ri->id, ri->name, ri->corridor, (ri->flags & 1) != 0, StoredPoints(*ri), reverse != 0, mode, idx, now)) {
        reply(ch, f.type, f.seq, S_INTERNAL);
        return;
    }
    dirty_ = true;
    uint8_t b[2] = {(uint8_t)(eng_.state().leg & 0xFF), (uint8_t)(eng_.state().leg >> 8)};
    reply(ch, f.type, f.seq, S_OK, b, 2);
}

static bool cfgValue(uint16_t key, int32_t v, nav::Config &c)
{
    switch (key) {
    case 1: if (v < 1 || v > 1000) return false; c.radiusM = (uint16_t)v; return true;
    case 2: if (v < 5 || v > 5000) return false; c.corridorM = (uint16_t)v; return true;
    case 3: case 4: case 5: if (v < 0 || v > 50000) return false; c.alertM[key - 3] = (uint16_t)v; return true;
    case 6: if (v < 0 || v > 1) return false; c.autoAdvance = (uint8_t)v; return true;
    case 7: if (v < 0 || v > 200) return false; c.minHeadingKmh10 = (uint16_t)v; return true;
    default: return false;
    }
}

static bool cfgRead(uint16_t key, const nav::Config &c, int32_t &v)
{
    switch (key) {
    case 1: v = c.radiusM; return true;
    case 2: v = c.corridorM; return true;
    case 3: case 4: case 5: v = c.alertM[key - 3]; return true;
    case 6: v = c.autoAdvance; return true;
    case 7: v = c.minHeadingKmh10; return true;
    default: return false;
    }
}

void Server::cfgSet(uint8_t ch, const Frame &f)
{
    Reader r(f.payload, f.len);
    uint8_t count = r.u8();
    if (!r.ok || count == 0 || r.left() < (size_t)count * 6) { reply(ch, f.type, f.seq, S_MALFORMED); return; }
    nav::Config c = eng_.config();
    for (uint8_t i = 0; i < count; i++) {
        uint16_t key = r.u16();
        int32_t v = r.i32();
        if (!cfgValue(key, v, c)) { reply(ch, f.type, f.seq, S_BAD_PARAM); return; }
    }
    eng_.setConfig(c);
    dirty_ = true;
    reply(ch, f.type, f.seq, S_OK);
}

// Track log: INFO -> count u32, capacity u32, flags u8 (bit 0 enabled), first time u32, last time u32.
// READ(start u32, max u8) -> start u32, n u8, n x 15 bytes (lat i32, lon i32, time u32, alt i16, flags u8).
// CLEAR, SET(enabled u8).
void Server::trk(uint8_t ch, const Frame &f)
{
    if (!track_) { reply(ch, f.type, f.seq, S_UNKNOWN_TYPE); return; }
    Reader r(f.payload, f.len);
    uint8_t b[kMaxPayload - 1];
    Writer w(b, sizeof b);
    switch (f.type) {
    case T_TRK_INFO: {
        TrackInfo i;
        track_->info(i);
        w.u32(i.count);
        w.u32(i.capacity);
        w.u8(i.enabled ? 1 : 0);
        w.u32(i.firstTime);
        w.u32(i.lastTime);
        reply(ch, f.type, f.seq, S_OK, b, w.n);
        return;
    }
    case T_TRK_READ: {
        uint32_t start = r.u32();
        uint8_t maxN = r.u8();
        if (!r.ok) { reply(ch, f.type, f.seq, S_MALFORMED); return; }
        const uint8_t perFrame = (uint8_t)((sizeof b - 5) / 15); // 14
        if (!maxN || maxN > perFrame) maxN = perFrame;
        w.u32(start);
        size_t nAt = w.n;
        w.u8(0);
        uint8_t n = 0;
        TrackPoint15 p;
        while (n < maxN && track_->read(start + n, p)) {
            w.u32((uint32_t)p.lat);
            w.u32((uint32_t)p.lon);
            w.u32(p.time);
            w.u16((uint16_t)p.alt);
            w.u8(p.flags);
            n++;
        }
        b[nAt] = n;
        reply(ch, f.type, f.seq, S_OK, b, w.n);
        return;
    }
    case T_TRK_CLEAR:
        reply(ch, f.type, f.seq, track_->clear() ? S_OK : S_INTERNAL);
        return;
    case T_TRK_SET: {
        uint8_t on = r.u8();
        if (!r.ok) { reply(ch, f.type, f.seq, S_MALFORMED); return; }
        if (on > 1) { reply(ch, f.type, f.seq, S_BAD_PARAM); return; }
        reply(ch, f.type, f.seq, track_->setEnabled(on != 0) ? S_OK : S_INTERNAL);
        return;
    }
    default: reply(ch, f.type, f.seq, S_UNKNOWN_TYPE); return;
    }
}

void Server::cfgGet(uint8_t ch, const Frame &f)
{
    Reader r(f.payload, f.len);
    uint8_t count = r.u8();
    if (!r.ok || (count && r.left() < (size_t)count * 2)) { reply(ch, f.type, f.seq, S_MALFORMED); return; }
    uint8_t b[1 + 7 * 6];
    Writer w(b, sizeof b);
    w.u8(0);
    uint8_t out = 0;
    const nav::Config &c = eng_.config();
    for (uint16_t k = 1; k <= (count ? count : 7); k++) {
        uint16_t key = count ? r.u16() : k;
        int32_t v;
        if (!cfgRead(key, c, v)) { reply(ch, f.type, f.seq, S_BAD_PARAM); return; }
        w.u16(key);
        w.i32(v);
        out++;
    }
    b[0] = out;
    reply(ch, f.type, f.seq, S_OK, b, w.n);
}

void Server::handle(uint8_t ch, const Frame &f, uint32_t now)
{
    if (ch >= kChannels || f.type >= 0x80) return;
    switch (f.type) {
    case T_HELLO: hello(ch, f); break;
    case T_PING: reply(ch, f.type, f.seq, S_OK, f.payload, f.len < kMaxPayload - 1 ? f.len : kMaxPayload - 1); break;
    case T_STREAM_SET:
        if (f.len < 1) { reply(ch, f.type, f.seq, S_MALFORMED); break; }
        mask_[ch] = f.payload[0] & 7;
        reply(ch, f.type, f.seq, S_OK);
        break;
    case T_WP_PUT: wpPut(ch, f, false); break;
    case T_WP_DEL: wpDel(ch, f); break;
    case T_WP_LIST: wpList(ch, f, false); break;
    case T_WP_PUT2: wpPut(ch, f, true); break;
    case T_WP_LIST2: wpList(ch, f, true); break;
    case T_STORE_DIGEST: storeDigest(ch, f); break;
    case T_NAV_GOTO: navGoto(ch, f, now); break;
    case T_NAV_CTRL: navCtrl(ch, f, now); break;
    case T_NAV_ROUTE: navRoute(ch, f, now); break;
    case T_RT_BEGIN: rtBegin(ch, f); break;
    case T_RT_POINTS: rtPoints(ch, f); break;
    case T_RT_END: rtEnd(ch, f); break;
    case T_RT_ABORT:
        if (routes_.staging() && routes_.owner() != ch) { reply(ch, f.type, f.seq, S_BUSY); break; }
        routes_.abort();
        reply(ch, f.type, f.seq, S_OK);
        break;
    case T_RT_DEL: rtDel(ch, f); break;
    case T_RT_LIST: rtList(ch, f); break;
    case T_RT_GET: rtGet(ch, f); break;
    case T_NAV_STATE_GET: {
        uint8_t b[kNavStateLen];
        size_t n = encodeNavState(eng_.state(), b, sizeof b);
        reply(ch, f.type, f.seq, n ? S_OK : S_INTERNAL, b, n);
        break;
    }
    case T_CFG_SET: cfgSet(ch, f); break;
    case T_CFG_GET: cfgGet(ch, f); break;
    case T_TRK_INFO: case T_TRK_READ: case T_TRK_CLEAR: case T_TRK_SET: trk(ch, f); break;
    default: reply(ch, f.type, f.seq, S_UNKNOWN_TYPE); break; // track log, device-to-host types
    }
}

void Server::tick(uint32_t now)
{
    if (now - lastTick_ < 1000) return;
    lastTick_ = now;
    uint8_t b[kNavStateLen];
    size_t n = 0;
    for (uint8_t ch = 0; ch < kChannels; ch++) {
        bool want = (mask_[ch] & 1 && eng_.state().active) || (mask_[ch] & 4);
        if (!want) continue;
        if (!n) n = encodeNavState(eng_.state(), b, sizeof b);
        if (n) send(ch, T_NAV_STATE, b, n);
    }
}

void Server::onEvent(const nav::Event &e)
{
    uint8_t b[40];
    Writer w(b, sizeof b);
    w.u8(e.code);
    w.u16(e.leg);
    w.i32(e.value);
    w.str(e.name);
    for (uint8_t ch = 0; ch < kChannels; ch++)
        if (mask_[ch] & 2) send(ch, T_EVENT, b, w.n);
}

} // namespace navlink
