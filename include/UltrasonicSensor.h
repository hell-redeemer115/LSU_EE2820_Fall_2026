#pragma once
#include "Sensor.h"
#include "MiniAutoConfig.h"

// Hiwonder "glowy" I2C ultrasonic sensor (CS100 chip, two RGB LEDs).
//
// Range 2 cm - 400 cm. Distance is a little-endian uint16 in millimetres at
// register 0. The two RGB "eyes" can be set to a fixed colour or breathing.
// Register map follows Hiwonder's Ultrasound.h library (the wiki shows the
// calls but not the header): addr 0x77, mode reg 2, RGB1 at 3..5, RGB2 at
// 6..8, breathing periods at 9..14.
class UltrasonicSensor : public Sensor {
public:
    explicit UltrasonicSensor(uint8_t address = MiniAuto::ULTRASOUND_ADDR) : Sensor(address) {}

    bool begin() override;

    // Take a reading and push it through the moving-average filter.
    bool update() override;

    // Filtered distance (mean of the last FILTER_N readings), mm.
    uint16_t distanceMm() const { return filtered_; }
    // Most recent unfiltered reading, mm.
    uint16_t rawDistanceMm() const { return raw_; }

    // Set both LEDs to the same colour, or each one separately.
    bool setColor(uint8_t r, uint8_t g, uint8_t b) { return setColors(r, g, b, r, g, b); }
    bool setColors(uint8_t r1, uint8_t g1, uint8_t b1, uint8_t r2, uint8_t g2, uint8_t b2);

    // Breathing mode. Each value is that channel's period in 100 ms steps
    // (0 = channel off). Example: setBreathing(10,0,0) = red, 1 s period.
    bool setBreathing(uint8_t r, uint8_t g, uint8_t b) { return setBreathing(r, g, b, r, g, b); }
    bool setBreathing(uint8_t r1, uint8_t g1, uint8_t b1, uint8_t r2, uint8_t g2, uint8_t b2);

    bool ledsOff() { return setColor(0, 0, 0); }

private:
    static constexpr uint8_t REG_DISTANCE = 0;
    static constexpr uint8_t REG_RGB_MODE = 2;
    static constexpr uint8_t REG_RGB1_R = 3;
    static constexpr uint8_t REG_RGB1_R_BREATH = 9;
    static constexpr uint8_t MODE_SIMPLE = 0;
    static constexpr uint8_t MODE_BREATHING = 1;

    static constexpr uint8_t FILTER_N = 3;

    bool writeLeds(uint8_t mode, uint8_t startReg, const uint8_t rgb[6]);

    uint16_t history_[FILTER_N] = {0};
    uint8_t historyIdx_ = 0;
    uint8_t historyCount_ = 0;
    uint16_t raw_ = 0;
    uint16_t filtered_ = 0;
};
