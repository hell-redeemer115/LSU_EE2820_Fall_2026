#include "LineSensor.h"

bool LineSensor::update() {
    uint8_t value;
    lastReadOk_ = readRegisters(REG_STATE, &value, 1) == 1;
    if (lastReadOk_) bits_ = value & 0x0F;
    return lastReadOk_;
}

int8_t LineSensor::position() const {
    // Channel weights: -3, -1, +1, +3
    static const int8_t weights[NUM_CHANNELS] = {-3, -1, 1, 3};
    int8_t sum = 0;
    uint8_t count = 0;
    for (uint8_t ch = 0; ch < NUM_CHANNELS; ++ch) {
        if (onLine(ch)) {
            sum += weights[ch];
            ++count;
        }
    }
    return count ? sum / (int8_t)count : 0;
}
