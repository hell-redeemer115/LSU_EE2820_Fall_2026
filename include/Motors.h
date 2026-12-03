#pragma once
#include <Arduino.h>
#include "MiniAutoConfig.h"

// Four-motor mecanum drive for the miniAuto.
//
// Each motor has a PWM pin (speed) and a direction pin. Speeds are -100..100
// and map to PWM MOTOR_PWM_MIN..255 (0 = off), as in Hiwonder's Motors_Set().
//
// drive() uses Hiwonder's mecanum kinematics:
//   angle  heading in degrees, 0 = forward, 90 = left, 180 = back, 270 = right
//   speed  0..100
//   rot    -100..100, positive = counter-clockwise (left), negative = clockwise
//   drift  if true, the front wheels don't rotate; the rear wheels swing the tail
//
// Note: the Servo library takes over Timer1, which disables PWM on pins 9 and
// 10 (motors M1 and M0). Don't use Servo.h together with this class as written.
class Motors {
public:
    static constexpr uint8_t NUM_MOTORS = 4;

    void begin();

    void drive(int16_t angle, uint8_t speed, int8_t rot = 0, bool drift = false);

    // Set the four wheels directly, each -100..100.
    void setWheels(int8_t m0, int8_t m1, int8_t m2, int8_t m3);

    void stop() { setWheels(0, 0, 0, 0); }

    // Convenience wrappers
    void forward(uint8_t speed)  { drive(0, speed); }
    void backward(uint8_t speed) { drive(180, speed); }
    void strafeLeft(uint8_t speed)  { drive(90, speed); }
    void strafeRight(uint8_t speed) { drive(270, speed); }
    void rotateLeft(uint8_t speed)  { drive(0, 0, (int8_t)(speed > 100 ? 100 : speed)); }
    void rotateRight(uint8_t speed) { drive(0, 0, (int8_t)-(speed > 100 ? 100 : speed)); }

private:
    void setMotor(uint8_t i, int8_t speed);
    static int8_t clamp100(float v);
};
