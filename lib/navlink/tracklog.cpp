#include "tracklog.h"
#include <string.h>
#include "nav.h"

namespace navlink {

static const uint32_t kMagic = 0x31474C54; // "TLG1"

static uint32_t rd32(const uint8_t *p) { return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static void wr32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }

static bool allFF(const uint8_t *p, size_t n)
{
    for (size_t i = 0; i < n; i++)
        if (p[i] != 0xFF) return false;
    return true;
}

void TrackLog::encode(const TrackPoint &p, uint8_t rec[kTrkRecBytes])
{
    wr32(rec, (uint32_t)p.lat);
    wr32(rec + 4, (uint32_t)p.lon);
    wr32(rec + 8, p.time);
    rec[12] = (uint8_t)((uint16_t)p.alt & 0xFF);
    rec[13] = (uint8_t)((uint16_t)p.alt >> 8);
    rec[14] = p.flags & 0x7F;
    uint8_t c = 0x5A;
    for (int i = 0; i < 15; i++) c ^= rec[i];
    rec[15] = c; // never 0xFF with the rest 0xFF, so an erased slot cannot pass for a record
}

bool TrackLog::decode(const uint8_t rec[kTrkRecBytes], TrackPoint &p)
{
    if (allFF(rec, kTrkRecBytes)) return false;
    uint8_t c = 0x5A;
    for (int i = 0; i < 15; i++) c ^= rec[i];
    if (c != rec[15]) return false;
    p.lat = (int32_t)rd32(rec);
    p.lon = (int32_t)rd32(rec + 4);
    p.time = rd32(rec + 8);
    p.alt = (int16_t)(rec[12] | rec[13] << 8);
    p.flags = rec[14] & 0x7F;
    return true;
}

bool TrackLog::startPage(uint8_t page, uint32_t seq)
{
    if (!io_->erase(pageOffset(page))) return false;
    uint8_t h[kTrkHeaderBytes];
    memset(h, 0xFF, sizeof h);
    wr32(h, kMagic);
    wr32(h + 4, seq);
    wr32(h + 8, kMagic ^ seq); // check
    if (!io_->write(pageOffset(page), h, sizeof h)) return false;
    cur_ = page;
    curSeq_ = seq;
    curFill_ = 0;
    return true;
}

bool TrackLog::begin(FlashIO &io, uint8_t pages)
{
    io_ = &io;
    if (pages < 2 || pages > kTrkMaxPages) return false;
    pages_ = pages;
    any_ = false;
    used_ = 0;
    bool have = false;
    uint32_t best = 0;
    uint8_t bestPage = 0;
    for (uint8_t i = 0; i < pages_; i++) {
        const uint8_t *h = io_->mem(pageOffset(i));
        if (rd32(h) != kMagic || rd32(h + 8) != (kMagic ^ rd32(h + 4))) continue;
        uint32_t seq = rd32(h + 4);
        used_++;
        if (!have || (int32_t)(seq - best) > 0) { best = seq; bestPage = i; have = true; }
    }
    if (!have) { // nothing there: start the first page (erased first, whatever it holds)
        used_ = 0;
        if (!startPage(0, 1)) return false;
        used_ = 1;
        any_ = true;
        return true;
    }
    cur_ = bestPage;
    curSeq_ = best;
    const uint8_t *pg = io_->mem(pageOffset(cur_));
    uint16_t fill = 0;
    while (fill < kTrkPerPage && !allFF(pg + kTrkHeaderBytes + (uint32_t)fill * kTrkRecBytes, kTrkRecBytes)) fill++;
    curFill_ = fill;
    // a power cut inside the last record write leaves bytes after the first empty-looking slot: skip to a clean slot
    // is not needed, records are written strictly in order and a torn one is non-FF so it counts as damaged
    any_ = true;
    return true;
}

uint32_t TrackLog::count() const
{
    if (!any_) return 0;
    return (uint32_t)(used_ - 1) * kTrkPerPage + curFill_;
}

bool TrackLog::read(uint32_t index, TrackPoint &p) const
{
    if (index >= count()) return false;
    // pages in sequence order: the newest is cur_, older ones are the pages before it (ring order)
    uint32_t fromNewest = (count() - 1 - index); // 0 = newest point
    uint32_t inCur = curFill_;
    uint8_t page;
    uint32_t slot;
    if (fromNewest < inCur) {
        page = cur_;
        slot = inCur - 1 - fromNewest;
    } else {
        uint32_t rest = fromNewest - inCur;
        uint32_t back = 1 + rest / kTrkPerPage;
        page = (uint8_t)((cur_ + pages_ - back) % pages_);
        slot = kTrkPerPage - 1 - rest % kTrkPerPage;
    }
    const uint8_t *rec = io_->mem(pageOffset(page) + kTrkHeaderBytes + slot * kTrkRecBytes);
    if (!decode(rec, p)) {
        p = TrackPoint();
        p.flags = TRK_DAMAGED;
    }
    return true;
}

bool TrackLog::append(const TrackPoint &p)
{
    if (!any_) return false;
    if (curFill_ >= kTrkPerPage) {
        uint8_t next = (uint8_t)((cur_ + 1) % pages_);
        uint8_t keepCur = cur_;
        uint32_t keepSeq = curSeq_;
        uint16_t keepFill = curFill_;
        if (!startPage(next, curSeq_ + 1)) { // flash error: the log stays as it was (the page erased may be lost)
            cur_ = keepCur; curSeq_ = keepSeq; curFill_ = keepFill;
            return false;
        }
        if (used_ < pages_) used_++;
    }
    uint8_t rec[kTrkRecBytes];
    encode(p, rec);
    if (!io_->write(pageOffset(cur_) + kTrkHeaderBytes + (uint32_t)curFill_ * kTrkRecBytes, rec, sizeof rec)) return false;
    curFill_++;
    return true;
}

bool TrackLog::clear()
{
    if (!io_) return false;
    for (uint8_t i = 0; i < pages_; i++) {
        const uint8_t *pg = io_->mem(pageOffset(i));
        if (allFF(pg, kTrkPage)) continue; // blank already: no erase cycle spent
        if (!io_->erase(pageOffset(i))) return false;
    }
    return begin(*io_, pages_);
}

static uint32_t timeAt(const TrackLog &t, uint32_t n, bool fromStart)
{
    TrackPoint p;
    for (uint32_t i = 0; i < n; i++) {
        if (t.read(fromStart ? i : n - 1 - i, p) && !(p.flags & TRK_DAMAGED) && p.time) return p.time;
        if (i > 400) break; // do not scan a whole log for a point with a time
    }
    return 0;
}

uint32_t TrackLog::firstTime() const { return timeAt(*this, count(), true); }
uint32_t TrackLog::lastTime() const { return timeAt(*this, count(), false); }

// ---- recorder ----

bool TrackRecorder::feed(bool valid, double lat, double lon, float speedMs, bool courseValid, float courseDeg, float hdop, int altM,
                         uint32_t unixT, uint32_t nowMs, TrackPoint &out)
{
    if (!valid || (hdop > 0 && hdop > cfg_.maxHdop)) {
        if (seenValid_ && nowMs - lastValidMs_ > cfg_.gapMs) have_ = false;
        return false;
    }
    bool newSegment = !have_ || (seenValid_ && nowMs - lastValidMs_ > cfg_.gapMs);
    seenValid_ = true;
    lastValidMs_ = nowMs;
    bool take = newSegment;
    if (!take) {
        double d = nav::distanceM(lat_, lon_, lat, lon);
        take = d >= cfg_.minDistM;
        if (!take && d >= cfg_.minTurnDistM && speedMs >= cfg_.minTurnSpeedMs && courseValid && courseValid_) {
            float dc = courseDeg - course_;
            while (dc > 180) dc -= 360;
            while (dc < -180) dc += 360;
            take = (dc < 0 ? -dc : dc) >= cfg_.turnDeg;
        }
    }
    if (!take) return false;
    out = TrackPoint();
    out.lat = (int32_t)(lat * 1e7 + (lat < 0 ? -0.5 : 0.5));
    out.lon = (int32_t)(lon * 1e7 + (lon < 0 ? -0.5 : 0.5));
    out.time = unixT;
    out.alt = altM < -32767 ? (int16_t)-32768 : altM > 32767 ? (int16_t)32767 : (int16_t)altM;
    out.flags = newSegment ? TRK_SEGMENT_START : 0;
    have_ = true;
    lat_ = lat;
    lon_ = lon;
    courseValid_ = courseValid;
    course_ = courseDeg;
    return true;
}

static int64_t daysFromCivil(int64_t y, unsigned m, unsigned d)
{
    y -= m <= 2;
    int64_t era = (y >= 0 ? y : y - 399) / 400;
    unsigned yoe = (unsigned)(y - era * 400);
    unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + (int64_t)doe - 719468;
}

uint32_t unixTime(uint16_t year, uint8_t month, uint8_t day, uint8_t hour, uint8_t minute, uint8_t second)
{
    if (year < 2001 || month < 1 || month > 12 || day < 1 || day > 31) return 0;
    int64_t t = daysFromCivil(year, month, day) * 86400 + hour * 3600 + minute * 60 + second;
    return t > 0 && t < 0xFFFFFFFFLL ? (uint32_t)t : 0;
}

} // namespace navlink
