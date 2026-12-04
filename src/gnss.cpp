#include "gnss.h"
#include "config.h"
#include "settings.h"

uint8_t nmeaChecksum(const char *body, size_t n)
{
    uint8_t c = 0;
    for (size_t i = 0; i < n; i++) c ^= (uint8_t)body[i];
    return c;
}

// Returns the pointer to field number `idx` (0 = talker+type) or nullptr.
static const char *nmeaField(const char *line, size_t len, int idx)
{
    const char *p = line + 1; // skip '$'
    const char *end = line + len;
    for (int i = 0; i < idx; i++) {
        while (p < end && *p != ',' && *p != '*') p++;
        if (p >= end || *p == '*') return nullptr;
        p++;
    }
    return p;
}

void Gnss::begin()
{
    pinMode(PIN_GPS_VEXT, OUTPUT);
    digitalWrite(PIN_GPS_VEXT, HIGH);
    pinMode(PIN_GPS_WAKE, OUTPUT);
    digitalWrite(PIN_GPS_WAKE, HIGH);
    delay(100);
    openUart(false, GPS_BAUD);
}

void Gnss::openUart(bool swapped, uint32_t baud)
{
    _baud = baud;
    _swapped = swapped;
    _rx = swapped ? PIN_GPS_B : PIN_GPS_A;
    _tx = swapped ? PIN_GPS_A : PIN_GPS_B;
    if (_uartOpen) Serial1.end();
    _uartOpen = true;
    Serial1.setPins(_rx, _tx);
    Serial1.begin(baud);
    _stateMs = millis();
    _len = 0;
    _inLine = false;
}

bool Gnss::linkAlive() const { return _everValid && (millis() - _lastValidMs) < 3000; }

bool Gnss::fix() const
{
    return gps.location.isValid() && gps.location.age() < 5000;
}

void Gnss::poll(LineHandler onLine)
{
    while (Serial1.available()) {
        char c = (char)Serial1.read();
        if (c == '$') {
            _len = 0;
            _inLine = true;
        }
        if (!_inLine) continue;
        if (_len < sizeof(_buf) - 1) {
            _buf[_len++] = c;
        } else {
            _inLine = false;
            _len = 0;
            continue;
        }
        if (c == '\n') {
            _buf[_len] = 0;
            handleLine(_buf, _len, onLine);
            _inLine = false;
            _len = 0;
        }
    }

    uint32_t now = millis();
    // Wrong orientation or nothing there yet: flip every 2.5 s until a valid line shows up.
    if (!_everValid && now - _stateMs > 2500) {
        _combo = (_combo + 1) & 3;
        openUart(_combo & 1, _combo < 2 ? 9600 : 115200);
    }
    // Receiver went quiet for a long time: try the other orientation too.
    if (_everValid && now - _lastValidMs > 30000) {
        _everValid = false;
        _configured = false;
        _combo = (_combo + 1) & 3;
        openUart(_combo & 1, _combo < 2 ? 9600 : 115200);
    }
    if (now - _rateMs >= 1000) {
        _rate = (uint16_t)(_good - _rateBase);
        _rateBase = _good;
        _rateMs = now;
    }
    // Forget constellations that stopped reporting.
    if (now - _gpMs > 10000) _gp = 0;
    if (now - _glMs > 10000) _gl = 0;
    if (now - _gbMs > 10000) _gb = 0;
    if (now - _gaMs > 10000) _ga = 0;
}

void Gnss::handleLine(const char *line, size_t len, LineHandler onLine)
{
    // Expect "$....*HH\r\n"
    if (len < 9) return;
    const char *star = nullptr;
    for (size_t i = len; i-- > 1;) {
        if (line[i] == '*') { star = line + i; break; }
    }
    if (!star || (size_t)(star - line) + 3 > len) { _bad++; return; }
    auto hex = [](char h) -> int {
        if (h >= '0' && h <= '9') return h - '0';
        if (h >= 'A' && h <= 'F') return h - 'A' + 10;
        if (h >= 'a' && h <= 'f') return h - 'a' + 10;
        return -1;
    };
    int hi = hex(star[1]), lo = hex(star[2]);
    if (hi < 0 || lo < 0 || nmeaChecksum(line + 1, star - line - 1) != (hi << 4 | lo)) { _bad++; return; }

    _good++;
    _lastValidMs = millis();
    if (!_everValid) {
        _everValid = true;
        if (GPS_CONFIGURE && !_configured) configureReceiver();
    }
    for (size_t i = 0; i < len; i++) gps.encode(line[i]);
    parseSentenceInfo(line, len);
    if (onLine) onLine(line, len);
}

void Gnss::parseSentenceInfo(const char *line, size_t len)
{
    if (len < 12 || line[3] != 'G' || line[4] != 'S') return;
    char t0 = line[1], t1 = line[2];
    if (line[5] == 'V') { // xxGSV,total,msg,satsInView,...
        const char *f = nmeaField(line, len, 3);
        if (!f) return;
        uint8_t n = (uint8_t)atoi(f);
        uint32_t now = millis();
        if (t0 == 'G' && t1 == 'P') { _gp = n; _gpMs = now; }
        else if (t0 == 'G' && t1 == 'L') { _gl = n; _glMs = now; }
        else if (t0 == 'G' && t1 == 'A') { _ga = n; _gaMs = now; }
        else if ((t0 == 'G' && t1 == 'B') || (t0 == 'B' && t1 == 'D')) { _gb = n; _gbMs = now; }
    } else if (line[5] == 'A') { // xxGSA,mode,fixType,...
        const char *f = nmeaField(line, len, 2);
        if (f && *f >= '1' && *f <= '3') _fixMode = *f - '0';
    }
}

// Quectel L76K uses CASIC "PCAS" commands. Unknown commands are ignored by the
// receiver, so a wrong guess here only costs a few bytes.
static void sendPcas(const char *body)
{
    char out[96];
    uint8_t cs = nmeaChecksum(body, strlen(body));
    snprintf(out, sizeof(out), "$%s*%02X\r\n", body, cs);
    Serial1.print(out);
    delay(60);
}

void Gnss::configureReceiver()
{
    _configured = true;
    char b[48];
    snprintf(b, sizeof(b), "PCAS04,%d", GPS_SYSTEMS);
    sendPcas(b);
    applyRate();
}

void Gnss::powerOff()
{
    if (_uartOpen) Serial1.end();
    _uartOpen = false;
    digitalWrite(PIN_GPS_WAKE, LOW);
    digitalWrite(PIN_GPS_VEXT, LOW);
}

// Update rate 1 / 5 / 10 Hz. GGA and RMC come at every fix; GSA, GSV and VTG only once a second
// (PCAS03 gives "every n fixes"). Above 1 Hz the receiver is moved to 115200 baud, because
// 9600 baud cannot carry 10 fixes a second. The receiver forgets the speed when it loses power,
// which is why the start-up search tries both speeds.
void Gnss::applyRate()
{
    uint8_t r = g_settings.rateIdx < 3 ? g_settings.rateIdx : 0;
    int hz = kRateHz[r];
    char b[64];
    snprintf(b, sizeof(b), "PCAS03,1,0,%d,%d,1,%d,0,0,0,0,,,0,0,,,,0", hz, hz, hz);
    sendPcas(b);
    snprintf(b, sizeof(b), "PCAS02,%d", 1000 / hz);
    sendPcas(b);
    uint32_t want = r == 0 ? 9600 : 115200;
    if (want != _baud) {
        sendPcas(want == 9600 ? "PCAS01,1" : "PCAS01,5");
        delay(150);
        openUart(_swapped, want);
    }
}

void Gnss::coldStart()
{
    sendPcas("PCAS10,2");
    _configured = false;
    _lastValidMs = millis();
}
