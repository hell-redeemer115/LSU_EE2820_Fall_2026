#include "Motors.h"

using namespace MiniAuto;

// Direction pin level that makes each wheel drive the robot forward.
static const bool FORWARD_LEVEL[Motors::NUM_MOTORS] = {HIGH, LOW, LOW, HIGH};

void Motors::begin() {
    for (uint8_t i = 0; i < NUM_MOTORS; ++i) {
        pinMode(MOTOR_DIR_PINS[i], OUTPUT);
        pinMode(MOTOR_PWM_PINS[i], OUTPUT);
    }
    stop();
}

int8_t Motors::clamp100(float v) {
    if (v > 100) return 100;
    if (v < -100) return -100;
    return (int8_t)v;
}

void Motors::setMotor(uint8_t i, int8_t speed) {
    bool dir = FORWARD_LEVEL[i];
    if (speed < 0) dir = !dir;

    uint8_t mag = (uint8_t)abs(speed);
    if (mag > 100) mag = 100;
    uint8_t pwm = mag == 0 ? 0 : map(mag, 0, 100, MOTOR_PWM_MIN, 255);

    digitalWrite(MOTOR_DIR_PINS[i], dir);
    analogWrite(MOTOR_PWM_PINS[i], pwm);
}

void Motors::setWheels(int8_t m0, int8_t m1, int8_t m2, int8_t m3) {
    setMotor(0, m0);
    setMotor(1, m1);
    setMotor(2, m2);
    setMotor(3, m3);
}

void Motors::drive(int16_t angle, uint8_t speed, int8_t rot, bool drift) {
    if (speed > 100) speed = 100;

    // Same maths as Hiwonder's Velocity_Controller(), but done in float
    // so the intermediate values can't overflow int8_t.
    const float rad = (angle + 90) * DEG_TO_RAD;
    const float v = speed / sqrt(2.0f);
    const float k = rot == 0 ? 1.0f : 0.5f;   // halve translation while turning
    const float a = (v * sin(rad) - v * cos(rad)) * k;
    const float b = (v * sin(rad) + v * cos(rad)) * k;
    const float r = rot * k;

    if (drift) {
        setWheels(clamp100(a), clamp100(b), clamp100(a - 2 * r), clamp100(b + 2 * r));
    } else {
        setWheels(clamp100(a + r), clamp100(b - r), clamp100(a - r), clamp100(b + r));
    }
}
