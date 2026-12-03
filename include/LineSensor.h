#pragma once
#include "Sensor.h"
#include "MiniAutoConfig.h"

// Hiwonder 4-channel IR line follower (I2C, default address 0x78).
//
// Register 1 holds one bit per probe: bit0 = channel 0 ... bit3 = channel 3.
// A set bit means that probe sees a BLACK line (weak IR reflection).
// Looking down from above with the robot facing forward, channel 0 is on one
// edge and channel 3 on the other; channels 1 and 2 are the centre pair the
// Hiwonder line-following lesson steers on.
class LineSensor : public Sensor {
public:
    static constexpr uint8_t NUM_CHANNELS = 4;

    explicit LineSensor(uint8_t address = MiniAuto::LINE_FOLLOWER_ADDR) : Sensor(address) {}

    bool update() override;

    // Raw 4-bit mask from the last update().
    uint8_t raw() const { return bits_; }

    // True if channel `ch` (0..3) saw the line on the last update().
    bool onLine(uint8_t ch) const { return ch < NUM_CHANNELS && (bits_ >> ch) & 0x01; }

    bool anyOnLine() const { return bits_ != 0; }
    bool centreOnLine() const { return onLine(1) && onLine(2); }

    // Both outer probes on black, used by Hiwonder as the intersection test.
    bool atIntersection() const { return onLine(0) && onLine(3); }

    // Line position from -3 (far channel-0 side) to +3 (far channel-3 side),
    // 0 = centred. Weighted average of active channels; returns 0 if no line.
    int8_t position() const;

private:
    static constexpr uint8_t REG_STATE = 1;
    uint8_t bits_ = 0;
};
