#include "UltrasonicSensor.h"

bool UltrasonicSensor::begin() {
    if (!Sensor::begin()) return false;
    ledsOff();
    return true;
}

bool UltrasonicSensor::update() {
    uint8_t buf[2];
    lastReadOk_ = readRegisters(REG_DISTANCE, buf, 2) == 2;
    if (!lastReadOk_) return false;

    raw_ = (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);

    history_[historyIdx_] = raw_;
    historyIdx_ = (historyIdx_ + 1) % FILTER_N;
    if (historyCount_ < FILTER_N) ++historyCount_;

    uint32_t sum = 0;
    for (uint8_t i = 0; i < historyCount_; ++i) sum += history_[i];
    filtered_ = sum / historyCount_;
    return true;
}

bool UltrasonicSensor::writeLeds(uint8_t mode, uint8_t startReg, const uint8_t rgb[6]) {
    return writeRegister(REG_RGB_MODE, mode) && writeRegisters(startReg, rgb, 6);
}

bool UltrasonicSensor::setColors(uint8_t r1, uint8_t g1, uint8_t b1,
                                 uint8_t r2, uint8_t g2, uint8_t b2) {
    const uint8_t rgb[6] = {r1, g1, b1, r2, g2, b2};
    return writeLeds(MODE_SIMPLE, REG_RGB1_R, rgb);
}

bool UltrasonicSensor::setBreathing(uint8_t r1, uint8_t g1, uint8_t b1,
                                    uint8_t r2, uint8_t g2, uint8_t b2) {
    const uint8_t rgb[6] = {r1, g1, b1, r2, g2, b2};
    return writeLeds(MODE_BREATHING, REG_RGB1_R_BREATH, rgb);
}
