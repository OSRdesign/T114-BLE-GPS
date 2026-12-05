#include "navlink.h"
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

// ---------------------------------------------------------------------------
// store

const Waypoint *WaypointStore::find(uint32_t id) const
{
    for (size_t i = 0; i < n_; i++)
        if (wp_[i].id == id) return &wp_[i];
    return nullptr;
}

Status WaypointStore::put(const Waypoint &w)
{
    for (size_t i = 0; i < n_; i++) {
        if (wp_[i].id == w.id) {
            wp_[i] = w;
            rev_++;
            return S_OK;
        }
    }
    if (n_ >= NAVLINK_MAX_WP) return S_FULL;
    wp_[n_++] = w;
    rev_++;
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
// persistence: 'N' 'L' 1, rev, waypoints, config, navigation target

static const uint8_t kMagic0 = 'N', kMagic1 = 'L', kStateVersion = 1;

size_t saveState(const WaypointStore &s, const nav::Engine &e, uint8_t *out, size_t cap)
{
    Writer w(out, cap);
    w.u8(kMagic0);
    w.u8(kMagic1);
    w.u8(kStateVersion);
    w.u32(s.rev());
    w.u8((uint8_t)s.count());
    for (size_t i = 0; i < s.count(); i++) writeWaypoint(w, *s.at(i));
    const nav::Config &c = e.config();
    w.u16(c.radiusM);
    w.u16(c.corridorM);
    for (int i = 0; i < 3; i++) w.u16(c.alertM[i]);
    w.u8(c.autoAdvance);
    w.u16(c.minHeadingKmh10);
    const nav::State &st = e.state();
    bool goto_ = st.active && st.mode == nav::MODE_GOTO;
    w.u8(goto_ ? 1 : 0);
    w.u8(st.paused ? 1 : 0);
    w.i32((int32_t)(st.targetLat * 1e7 + (st.targetLat < 0 ? -0.5 : 0.5)));
    w.i32((int32_t)(st.targetLon * 1e7 + (st.targetLon < 0 ? -0.5 : 0.5)));
    w.u16(st.radiusM);
    w.str(st.name);
    return w.ok ? w.n : 0;
}

bool loadState(WaypointStore &s, nav::Engine &e, const uint8_t *in, size_t n)
{
    for (int pass = 0; pass < 2; pass++) { // pass 0 validates, pass 1 applies
        bool apply = pass == 1;
        Reader r(in, n);
        if (r.u8() != kMagic0 || r.u8() != kMagic1 || r.u8() != kStateVersion) return false;
        uint32_t rev = r.u32();
        uint8_t cnt = r.u8();
        if (cnt > NAVLINK_MAX_WP) return false;
        if (apply) s.clear();
        for (uint8_t i = 0; i < cnt; i++) {
            Waypoint w;
            if (readWaypoint(r, w) != S_OK) return false;
            if (apply) s.put(w);
        }
        nav::Config c;
        c.radiusM = r.u16();
        c.corridorM = r.u16();
        for (int i = 0; i < 3; i++) c.alertM[i] = r.u16();
        c.autoAdvance = r.u8();
        c.minHeadingKmh10 = r.u16();
        uint8_t active = r.u8(), paused = r.u8();
        int32_t lat = r.i32(), lon = r.i32();
        uint16_t radius = r.u16();
        char name[25];
        r.str(name, 24);
        if (!r.ok || r.badText || active > 1 || paused > 1 || lat < -900000000 || lat > 900000000 || lon < -1800000000 || lon > 1800000000) return false;
        if (apply) {
            s.setRev(rev);
            e.setConfig(c);
            if (active) e.restoreGoto(lat / 1e7, lon / 1e7, name, radius, paused != 0);
        }
    }
    return true;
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
    w.u16(0);
    w.u32(store_.rev());
    w.u32(caps_.freeBytes ? caps_.freeBytes() : 0);
    w.bytes(caps_.deviceId, 8);
    w.str(caps_.model);
    w.str(caps_.fw);
    reply(ch, f.type, f.seq, ver == kProtoVersion ? S_OK : S_BAD_PARAM, b, w.n);
}

void Server::wpPut(uint8_t ch, const Frame &f)
{
    uint8_t count = 0;
    size_t added = 0;
    for (int pass = 0; pass < 2; pass++) { // pass 0 validates everything, pass 1 stores
        Reader r(f.payload, f.len);
        count = r.u8();
        if (!r.ok || count == 0) { reply(ch, f.type, f.seq, S_MALFORMED); return; }
        for (uint8_t i = 0; i < count; i++) {
            Waypoint w;
            Status st = readWaypoint(r, w);
            if (st != S_OK) { reply(ch, f.type, f.seq, st); return; }
            if (pass == 0) {
                if (!store_.find(w.id)) added++;
            } else if (store_.put(w) != S_OK) {
                reply(ch, f.type, f.seq, S_FULL);
                return;
            }
        }
        if (pass == 0 && store_.count() + added > NAVLINK_MAX_WP) { reply(ch, f.type, f.seq, S_FULL); return; }
    }
    dirty_ = true;
    uint8_t body[1] = {count};
    reply(ch, f.type, f.seq, S_OK, body, 1);
    nav::Event ev;
    ev.code = nav::EV_STORE_CHANGED;
    ev.value = (int32_t)store_.rev();
    onEvent(ev);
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
    if (deleted) {
        dirty_ = true;
        nav::Event ev;
        ev.code = nav::EV_STORE_CHANGED;
        ev.value = (int32_t)store_.rev();
        onEvent(ev);
    }
    uint8_t body[2] = {(uint8_t)(deleted & 0xFF), (uint8_t)(deleted >> 8)};
    reply(ch, f.type, f.seq, S_OK, body, 2);
}

void Server::wpList(uint8_t ch, const Frame &f)
{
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
        uint8_t tmp[48];
        Writer rec(tmp, sizeof tmp);
        writeWaypoint(rec, *store_.at(i));
        if (w.n + rec.n > sizeof b) break;
        w.bytes(tmp, rec.n);
        cnt++;
    }
    b[2] = cnt;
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
        const Waypoint *w = store_.find(id);
        if (!w) { reply(ch, f.type, f.seq, S_NOT_FOUND); return; }
        eng_.startGoto(w->lat / 1e7, w->lon / 1e7, w->name, w->radius, now);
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
    case 3: case 4: case 5: st = S_BAD_STATE; break; // next / previous / restart: routes only
    default: st = S_BAD_PARAM; break;
    }
    reply(ch, f.type, f.seq, st);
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
    case T_WP_PUT: wpPut(ch, f); break;
    case T_WP_DEL: wpDel(ch, f); break;
    case T_WP_LIST: wpList(ch, f); break;
    case T_NAV_GOTO: navGoto(ch, f, now); break;
    case T_NAV_CTRL: navCtrl(ch, f, now); break;
    case T_NAV_STATE_GET: {
        uint8_t b[kNavStateLen];
        size_t n = encodeNavState(eng_.state(), b, sizeof b);
        reply(ch, f.type, f.seq, n ? S_OK : S_INTERNAL, b, n);
        break;
    }
    case T_CFG_SET: cfgSet(ch, f); break;
    case T_CFG_GET: cfgGet(ch, f); break;
    default: reply(ch, f.type, f.seq, S_UNKNOWN_TYPE); break; // routes (0.5), track log, device-to-host types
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
