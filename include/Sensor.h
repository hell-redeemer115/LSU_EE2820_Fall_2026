#pragma once
#include <Arduino.h>

// Base class for every miniAuto sensor.
//
// All of the miniAuto's sensors (line follower, ultrasonic, ESP32-S3 camera)
// are I2C slaves, so the shared register read/write helpers live here.
// Derived classes implement begin() and update(); update() should be called
// once per loop() to refresh cached readings.
class Sensor {
public:
    explicit Sensor(uint8_t i2cAddress) : address_(i2cAddress) {}
    virtual ~Sensor() = default;

    // Initialise the device. Returns true if it answered on the bus.
    virtual bool begin();

    // Refresh cached readings. Returns true if the read succeeded.
    virtual bool update() = 0;

    // True if the device ACKs its address right now.
    bool isConnected() const;

    uint8_t address() const { return address_; }

    // Result of the last update(): false means the last read failed.
    bool lastReadOk() const { return lastReadOk_; }

protected:
    // Write `len` bytes starting at register `reg`.
    bool writeRegisters(uint8_t reg, const uint8_t* data, uint8_t len) const;
    bool writeRegister(uint8_t reg, uint8_t value) const;

    // Read `len` bytes starting at register `reg`. Returns bytes read, or -1.
    int readRegisters(uint8_t reg, uint8_t* buf, uint8_t len) const;

    uint8_t address_;
    bool lastReadOk_ = false;
};
