// Track log: points recorded while moving, kept in a ring of flash pages, exported to the host as GPX.
// Portable C++ (no Arduino): the flash is reached through FlashIO, so the PC tests use an array.
//
// Layout: `pages` pages of 4096 bytes. A page starts with a 16 byte header (magic, sequence number), followed by
// 255 records of 16 bytes. A record is written once into erased (0xFF) flash, so a power cut leaves either an
// empty slot, a complete record, or a torn one that fails its check byte (reported as damaged, never fatal).
// When the newest page is full the oldest page is erased and becomes the newest: the log keeps the last
// 255 x pages points.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace navlink {

constexpr uint32_t kTrkPage = 4096;
constexpr uint32_t kTrkRecBytes = 16;
constexpr uint32_t kTrkHeaderBytes = 16;
constexpr uint32_t kTrkPerPage = (kTrkPage - kTrkHeaderBytes) / kTrkRecBytes; // 255
constexpr uint8_t kTrkMaxPages = 64;
constexpr size_t kTrkWireBytes = 15; // lat, lon, time, alt, flags

enum : uint8_t { TRK_SEGMENT_START = 1, TRK_DAMAGED = 0x80 };

struct TrackPoint {
    int32_t lat = 0, lon = 0; // degrees x 1e7
    uint32_t time = 0;        // UTC, seconds since 1970; 0 = unknown
    int16_t alt = -32768;     // metres, -32768 unknown
    uint8_t flags = 0;
};

class FlashIO {
public:
    virtual ~FlashIO() {}
    virtual const uint8_t *mem(uint32_t offset) = 0;                        // readable view of the region
    virtual bool erase(uint32_t pageOffset) = 0;                            // one page, to 0xFF
    virtual bool write(uint32_t offset, const void *data, size_t len) = 0;  // into erased flash, len multiple of 4
};

class TrackLog {
public:
    // Scans the region. pages is the size of the ring (2..kTrkMaxPages).
    bool begin(FlashIO &io, uint8_t pages);
    uint32_t capacity() const { return (uint32_t)pages_ * kTrkPerPage; }
    uint32_t count() const; // points available, damaged ones included
    bool read(uint32_t index, TrackPoint &p) const; // 0 = oldest; false: out of range. p.flags has TRK_DAMAGED for a torn record
    bool append(const TrackPoint &p);                // false: flash error (nothing is lost that was already stored)
    bool clear();                                    // erases the pages in use
    uint32_t firstTime() const;                      // time of the first / last point that has one, 0 = none
    uint32_t lastTime() const;

    static void encode(const TrackPoint &p, uint8_t rec[kTrkRecBytes]);
    static bool decode(const uint8_t rec[kTrkRecBytes], TrackPoint &p); // false: empty or damaged

private:
    bool startPage(uint8_t page, uint32_t seq);
    uint32_t pageOffset(uint8_t page) const { return (uint32_t)page * kTrkPage; }
    FlashIO *io_ = nullptr;
    uint8_t pages_ = 0;
    bool any_ = false;
    uint8_t cur_ = 0;          // page being filled
    uint32_t curSeq_ = 0;
    uint16_t curFill_ = 0;     // records in it
    uint8_t used_ = 0;         // pages holding data (1..pages_)
};

// Decides which GPS fixes become points: the first fix of a segment, then every `minDistM` metres, or sooner
// (minTurnDistM) when the direction changes by `turnDeg`. Standing still logs nothing.
struct RecorderConfig {
    float minDistM = 10.0f;
    float minTurnDistM = 3.0f;
    float turnDeg = 25.0f;
    float minTurnSpeedMs = 1.0f;
    float maxHdop = 5.0f;
    uint32_t gapMs = 60000; // no valid fix for this long: the next point starts a new segment
};

class TrackRecorder {
public:
    TrackRecorder() {}
    explicit TrackRecorder(const RecorderConfig &c) : cfg_(c) {}
    // Returns true when `out` is a point to store.
    bool feed(bool valid, double lat, double lon, float speedMs, bool courseValid, float courseDeg, float hdop, int altM,
              uint32_t unixTime, uint32_t nowMs, TrackPoint &out);
    void breakSegment() { have_ = false; }

private:
    RecorderConfig cfg_;
    bool have_ = false;
    double lat_ = 0, lon_ = 0;
    float course_ = 0;
    bool courseValid_ = false;
    uint32_t lastValidMs_ = 0;
    bool seenValid_ = false;
};

// Seconds since 1970 for a UTC date and time (0 when the date is before 2001).
uint32_t unixTime(uint16_t year, uint8_t month, uint8_t day, uint8_t hour, uint8_t minute, uint8_t second);

} // namespace navlink
