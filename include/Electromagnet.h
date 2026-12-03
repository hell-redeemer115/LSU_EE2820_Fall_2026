#pragma once
#include <Arduino.h>
#include "MiniAutoConfig.h"

// Driver for the custom electromagnet PCB on the front of the miniAuto.
//
// The Uno only provides a logic-level PWM signal on ELECTROMAGNET_PIN. The PCB
// is expected to switch the coil itself (e.g. a logic-level N-MOSFET with a
// flyback diode across the coil). Never drive the coil straight from the pin.
//
// Power is 0..100 %, mapped to analogWrite 0..255.
//
// Optional pull-in/hold: grab() applies full power for `pullInMs`, then drops
// to `holdPower` to cut coil heating and battery draw. A hold needs much less
// current than the first pull. This needs update() to be called every loop().
//
// Optional safety timeout: if maxOnMs > 0, update() switches the magnet off
// after it has been on that long.
class Electromagnet {
public:
    explicit Electromagnet(uint8_t pin = MiniAuto::ELECTROMAGNET_PIN) : pin_(pin) {}

    void begin();

    // Constant power, 0..100 %. 0 turns it off.
    void setPower(uint8_t percent);
    void on() { setPower(100); }
    void off() { setPower(0); }

    // Full power for pullInMs, then holdPercent until off() (needs update()).
    void grab(uint16_t pullInMs = 200, uint8_t holdPercent = 60);

    // Auto-off after this many ms of being on (0 = no limit).
    void setMaxOnTime(uint32_t ms) { maxOnMs_ = ms; }
    uint32_t maxOnTime() const { return maxOnMs_; }

    // Handles the pull-in to hold change and the safety timeout.
    void update();

    bool isOn() const { return power_ > 0; }
    uint8_t power() const { return power_; }

private:
    void write(uint8_t percent);

    uint8_t pin_;
    uint8_t power_ = 0;
    uint8_t holdPower_ = 0;
    bool pullingIn_ = false;
    uint16_t pullInMs_ = 0;
    uint32_t onSince_ = 0;
    uint32_t maxOnMs_ = 0;
};
