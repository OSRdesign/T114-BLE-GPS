#include "battery.h"
#include "config.h"
#include "nrf.h"

void Battery::begin()
{
    pinMode(PIN_BAT_ADC_EN, OUTPUT);
    digitalWrite(PIN_BAT_ADC_EN, LOW);
    analogReference(AR_INTERNAL_3_0);
    analogReadResolution(12);
    _v = read();
    _ms = millis();
    update();
}

float Battery::read()
{
    digitalWrite(PIN_BAT_ADC_EN, HIGH);
    delay(3);
    uint32_t sum = 0;
    for (int i = 0; i < 8; i++) sum += analogRead(PIN_BAT_ADC);
    digitalWrite(PIN_BAT_ADC_EN, LOW);
    return (sum / 8.0f) / 4096.0f * 3.0f * BAT_MULTIPLIER;
}

// Typical single-cell LiPo discharge curve (resting voltage -> percent).
static uint8_t lipoPercent(float v)
{
    static const float tv[] = {3.30f, 3.50f, 3.60f, 3.70f, 3.75f, 3.80f, 3.87f, 3.95f, 4.05f, 4.15f};
    static const uint8_t tp[] = {0, 5, 12, 25, 40, 55, 70, 83, 93, 100};
    if (v <= tv[0]) return 0;
    if (v >= tv[9]) return 100;
    for (int i = 1; i < 10; i++) {
        if (v <= tv[i]) return tp[i - 1] + (uint8_t)((v - tv[i - 1]) / (tv[i] - tv[i - 1]) * (tp[i] - tp[i - 1]));
    }
    return 100;
}

void Battery::update()
{
    uint32_t now = millis();
    if (_ms != 0 && now - _ms < 5000) return;
    _ms = now ? now : 1;
    float v = read();
    _v = _v * 0.7f + v * 0.3f; // light smoothing
    _pct = lipoPercent(_v);
}

bool Battery::usbPower() const
{
    return (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0;
}
