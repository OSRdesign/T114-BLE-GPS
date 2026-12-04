#include "links.h"
#include "config.h"
#include <bluefruit.h>
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>

using namespace Adafruit_LittleFS_Namespace;

static BLEUart bleuart;
static BLEBas bas;
static BLEDis dis;

// Location and Navigation Service (0x1819)
static BLEService lns(0x1819);
static BLECharacteristic lnFeature(0x2A6A);   // LN Feature, read
static BLECharacteristic lnLocSpeed(0x2A67);  // Location and Speed, notify
static BLECharacteristic lnPosQuality(0x2A69); // Position Quality, read + notify

// LN Feature bits: 0 speed, 2 location, 3 elevation, 4 heading, 6 UTC time,
// 10 beacons in solution, 11 beacons in view, 15 HDOP, 20 position status.
static const uint32_t LN_FEATURES = (1u << 0) | (1u << 2) | (1u << 3) | (1u << 4) | (1u << 6) | (1u << 10) | (1u << 11) |
                                    (1u << 15) | (1u << 20);

static const char *MODE_FILE = "/blemode";

void Links::loadMode()
{
    File f(InternalFS);
    if (f.open(MODE_FILE, FILE_O_READ)) {
        uint8_t m = 0;
        if (f.read(&m, 1) == 1 && m <= BLE_LNS) _mode = (BleMode)m;
        f.close();
    }
}

void Links::saveMode()
{
    InternalFS.remove(MODE_FILE);
    File f(InternalFS);
    if (f.open(MODE_FILE, FILE_O_WRITE)) {
        uint8_t m = _mode;
        f.write(&m, 1);
        f.close();
    }
}

void Links::startAdvertising()
{
    Bluefruit.Advertising.stop();
    Bluefruit.Advertising.clearData();
    Bluefruit.ScanResponse.clearData();
    Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
    Bluefruit.Advertising.addTxPower();
    if (_mode == BLE_LNS) Bluefruit.Advertising.addService(lns);
    else Bluefruit.Advertising.addService(bleuart);
    Bluefruit.ScanResponse.addName();
    Bluefruit.Advertising.restartOnDisconnect(true);
    Bluefruit.Advertising.setInterval(160, 800); // 100 ms fast, 500 ms slow (0.625 ms units)
    Bluefruit.Advertising.setFastTimeout(20);
    Bluefruit.Advertising.start(0);
}

void Links::begin()
{
    Serial.begin(115200); // USB CDC, does not wait for a host

    Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);
    Bluefruit.begin(); // also mounts InternalFS
    Bluefruit.autoConnLed(false);
    Bluefruit.setTxPower(4);
    Bluefruit.setName(BLE_NAME);
    // No connect-time PHY / data length / MTU requests: the central drives those.
    // (They made Windows drop the link during service discovery.)

    loadMode();

    // One BLE address per mode: the two modes expose different GATT tables, and clients
    // (Windows, BlueZ, phones) cache the table per address. Mode LNS = base address
    // with the lowest bit flipped (still a valid static random address).
    {
        ble_gap_addr_t a = Bluefruit.getAddr();
        if (_mode == BLE_LNS) a.addr[0] ^= 0x01;
        Bluefruit.setAddr(&a);
    }

    dis.setManufacturer("Heltec");
    dis.setModel("T114 GPS");
    dis.setSoftwareRev(FW_VERSION);
    dis.begin();

    bas.begin();
    bas.write(100);

    if (_mode == BLE_NUS) {
        bleuart.begin();
    } else {
        beginLns();
    }
    startAdvertising();
}

// Only the selected service is registered (a mode switch reboots the board), so a
// client never sees the other one in the GATT table.
void Links::beginLns()
{
    lns.begin();

    lnFeature.setProperties(CHR_PROPS_READ);
    lnFeature.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
    lnFeature.setFixedLen(4);
    lnFeature.begin();
    lnFeature.write32(LN_FEATURES);

    lnLocSpeed.setProperties(CHR_PROPS_NOTIFY);
    lnLocSpeed.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
    lnLocSpeed.setMaxLen(28);
    lnLocSpeed.begin();

    lnPosQuality.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
    lnPosQuality.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
    lnPosQuality.setMaxLen(8);
    lnPosQuality.begin();
    uint8_t q0[5] = {0x00, 0x00, 0, 0, 0}; // flags = 0: nothing present yet
    lnPosQuality.write(q0, 2);
}

void Links::toggleBleMode()
{
    _mode = (_mode == BLE_NUS) ? BLE_LNS : BLE_NUS;
    saveMode();
    if (Bluefruit.connected()) {
        BLEConnection *c = Bluefruit.Connection(Bluefruit.connHandle());
        if (c) c->disconnect();
        delay(200);
    }
    NVIC_SystemReset(); // comes back up with only the new service registered
}

void Links::shutdown()
{
    Bluefruit.Advertising.restartOnDisconnect(false);
    Bluefruit.Advertising.stop();
    if (Bluefruit.connected()) {
        BLEConnection *c = Bluefruit.Connection(Bluefruit.connHandle());
        if (c) c->disconnect();
        delay(200);
    }
}

bool Links::usbOpen() const { return (bool)Serial; }
bool Links::bleConnected() const { return Bluefruit.connected(); }
bool Links::bleStreaming() const
{
    if (!Bluefruit.connected()) return false;
    return _mode == BLE_LNS ? lnLocSpeed.notifyEnabled() : bleuart.notifyEnabled();
}

void Links::setBattery(uint8_t pct)
{
    if (Bluefruit.connected()) bas.notify(pct);
    else bas.write(pct);
}

void Links::service()
{
    // The beacon is output only: whatever a host sends us is discarded.
    while (Serial.available()) Serial.read();
    if (_mode == BLE_NUS)
        while (bleuart.available()) bleuart.read();
}

void Links::sendNmea(const char *line, size_t len)
{
    if (Serial && (size_t)Serial.availableForWrite() >= len) {
        Serial.write((const uint8_t *)line, len);
        usbBytes += len;
    }
    if (_mode == BLE_NUS && Bluefruit.connected() && bleuart.notifyEnabled()) {
        bleuart.write((const uint8_t *)line, len);
        bleBytes += len;
    }
}

static void put16(uint8_t *&p, uint16_t v) { *p++ = v & 0xFF; *p++ = v >> 8; }
static void put24(uint8_t *&p, int32_t v) { *p++ = v & 0xFF; *p++ = (v >> 8) & 0xFF; *p++ = (v >> 16) & 0xFF; }
static void put32(uint8_t *&p, int32_t v) { put24(p, v); *p++ = (v >> 24) & 0xFF; }

// Location and Speed (0x2A67) and Position Quality (0x2A69), once a second.
void Links::updateLns(Gnss &g)
{
    if (_mode != BLE_LNS || !Bluefruit.connected() || !lnLocSpeed.notifyEnabled()) return;
    uint32_t now = millis();
    if (now - _lnsMs < 1000) return;
    _lnsMs = now;

    TinyGPSPlus &t = g.gps;
    bool fix = g.fix();
    bool known = t.location.isValid();
    uint16_t status = fix ? 1 : (known ? 3 : 0); // 0 none, 1 ok, 3 last known
    uint16_t flags = status << 7;
    if (g.fixMode() == 3) flags |= 1 << 9; // 3D speed/distance

    uint8_t buf[28];
    uint8_t *p = buf + 2;
    if (fix && t.speed.isValid()) {
        double v = t.speed.mps() * 100.0; // 1/100 m/s
        put16(p, (uint16_t)(v > 65535 ? 65535 : v));
        flags |= 1 << 0;
    }
    if (known) {
        put32(p, (int32_t)(t.location.lat() * 1e7)); // 1e-7 degree
        put32(p, (int32_t)(t.location.lng() * 1e7));
        flags |= 1 << 2;
    }
    if (fix && t.altitude.isValid()) {
        put24(p, (int32_t)(t.altitude.meters() * 100.0)); // 0.01 m
        flags |= 1 << 3;
    }
    if (fix && t.course.isValid() && t.speed.kmph() >= LNS_HEADING_MIN_KMH) {
        put16(p, (uint16_t)(t.course.deg() * 100.0)); // 0.01 degree
        flags |= 1 << 4;
    }
    if (t.date.isValid() && t.time.isValid() && t.date.year() > 2000) {
        put16(p, t.date.year());
        *p++ = t.date.month();
        *p++ = t.date.day();
        *p++ = t.time.hour();
        *p++ = t.time.minute();
        *p++ = t.time.second();
        flags |= 1 << 6;
    }
    buf[0] = flags & 0xFF;
    buf[1] = flags >> 8;
    lnLocSpeed.notify(buf, p - buf);

    // Position Quality: beacons in solution, in view, HDOP (0.2 units), position status.
    uint8_t q[8];
    uint8_t *qp = q + 2;
    uint16_t qf = status << 7;
    *qp++ = t.satellites.isValid() ? (uint8_t)t.satellites.value() : 0;
    qf |= 1 << 0;
    *qp++ = g.satsInView();
    qf |= 1 << 1;
    if (t.hdop.isValid()) {
        double h = t.hdop.hdop() * 5.0;
        *qp++ = (uint8_t)(h > 255 ? 255 : h);
        qf |= 1 << 5;
    }
    q[0] = qf & 0xFF;
    q[1] = qf >> 8;
    lnPosQuality.write(q, qp - q);
    lnPosQuality.notify(q, qp - q);
}
