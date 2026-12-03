#include "Electromagnet.h"

void Electromagnet::begin() {
    pinMode(pin_, OUTPUT);
    off();  // make sure the coil is not energised at boot
}

void Electromagnet::write(uint8_t percent) {
    if (percent > 100) percent = 100;
    if (percent > 0 && power_ == 0) onSince_ = millis();
    power_ = percent;

    // analogWrite(pin, 0/255) already becomes a plain digitalWrite.
    analogWrite(pin_, map(percent, 0, 100, 0, 255));
}

void Electromagnet::setPower(uint8_t percent) {
    pullingIn_ = false;
    write(percent);
}

void Electromagnet::grab(uint16_t pullInMs, uint8_t holdPercent) {
    holdPower_ = holdPercent > 100 ? 100 : holdPercent;
    pullInMs_ = pullInMs;
    power_ = 0;          // restart the on-timer for this grab
    write(100);
    pullingIn_ = true;
}

void Electromagnet::update() {
    if (!isOn()) return;
    const uint32_t elapsed = millis() - onSince_;

    if (maxOnMs_ > 0 && elapsed >= maxOnMs_) {
        off();
        return;
    }
    if (pullingIn_ && elapsed >= pullInMs_) {
        pullingIn_ = false;
        write(holdPower_);
    }
}
