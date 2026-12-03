#include "Sensor.h"
#include <Wire.h>

bool Sensor::begin() {
    Wire.begin();  // safe to call more than once
    // Without a timeout, a device that holds the bus (e.g. the camera unplugged
    // mid-transfer) would freeze the UNO forever. 25 ms, then reset the bus.
    Wire.setWireTimeout(25000, true);
    return isConnected();
}

bool Sensor::isConnected() const {
    Wire.beginTransmission(address_);
    return Wire.endTransmission() == 0;
}

bool Sensor::writeRegisters(uint8_t reg, const uint8_t* data, uint8_t len) const {
    Wire.beginTransmission(address_);
    Wire.write(reg);
    Wire.write(data, len);
    return Wire.endTransmission() == 0;
}

bool Sensor::writeRegister(uint8_t reg, uint8_t value) const {
    return writeRegisters(reg, &value, 1);
}

int Sensor::readRegisters(uint8_t reg, uint8_t* buf, uint8_t len) const {
    Wire.beginTransmission(address_);
    Wire.write(reg);
    if (Wire.endTransmission() != 0) return -1;

    uint8_t got = Wire.requestFrom(address_, len);
    for (uint8_t i = 0; i < got; ++i) buf[i] = Wire.read();
    return got == len ? got : -1;
}
