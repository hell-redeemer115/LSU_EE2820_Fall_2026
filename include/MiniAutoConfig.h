#pragma once
// Pin map and I2C addresses for the Hiwonder miniAuto (UNO R3 + expansion board).
// Source: https://wiki.hiwonder.com/projects/miniAuto/en/latest/ (lessons 5, 6, 7)

#include <Arduino.h>

namespace MiniAuto {

// ---- Motors (index order M0..M3 matches Hiwonder's Motors_Set) ----
constexpr uint8_t MOTOR_PWM_PINS[4] = {10, 9, 6, 11};
constexpr uint8_t MOTOR_DIR_PINS[4] = {12, 8, 7, 13};
constexpr uint8_t MOTOR_PWM_MIN = 50;  // below this the motors stall

// ---- Onboard peripherals ----
constexpr uint8_t RGB_LED_PIN = 2;     // single WS2812 on the expansion board
constexpr uint8_t BUZZER_PIN = 3;      // shared with the onboard key in some lessons
constexpr uint8_t SERVO_PIN = 5;       // gripper (advanced kit) - reused by the electromagnet

// ---- Electromagnet PCB (custom mod, front of the car) ----
// The Uno's PWM pins are 3, 5, 6, 9, 10, 11. Motors use 6/9/10/11 and the
// buzzer uses 3, so the magnet takes pin 5 (the old gripper servo header).
// Pin 5 is on Timer0, so PWM is ~980 Hz and does not disturb millis().
constexpr uint8_t ELECTROMAGNET_PIN = SERVO_PIN;
constexpr uint8_t BATTERY_PIN = A3;    // volts = analogRead(A3) * 0.02989

// ---- I2C devices ----
constexpr uint8_t LINE_FOLLOWER_ADDR = 0x78;
constexpr uint8_t ULTRASOUND_ADDR = 0x77;
constexpr uint8_t ESP32S3_CAM_ADDR = 0x53;

}  // namespace MiniAuto
