#pragma once
#include <Arduino.h>
#include "Electromagnet.h"
#include "Esp32Cam.h"
#include "LineSensor.h"
#include "Motors.h"
#include "UltrasonicSensor.h"

// Camera-guided payload pickup. Drives off the line to a grey metal block,
// grabs it with the electromagnet, and finds its way back to the line.
//
// Non-blocking state machine. The caller must update() the sensors (cam,
// sonar, line) and the magnet every loop, then call PayloadApproach::update().
// While busy() it owns the motors, so don't run line following at the same time.
//
//   SEARCH     rotate in place looking for a payload
//   APPROACH   steer toward the payload's box: turn to centre it, drive forward,
//              slow down as the box gets bigger
//   YIELD      another miniAuto is close in view, so stop and wait for it to clear
//   FINAL      magnet on, creep forward to make contact, then drop to hold power
//   BACKOUT    reverse roughly as far as it drove out
//   FIND_LINE  rotate to undo the outbound turning until the line sensor sees
//              the line
//   DONE       back on the line, payload (hopefully) held. Resume line following
//   FAILED     target lost or line not found; motors stopped
//
// There are no wheel encoders or IMU, so the return trip is dead reckoning
// from motor commands × time. It is rough, and FIND_LINE's search is what
// actually reacquires the line. There is also no sensor confirming the block
// was picked up.
//
// Note: Electromagnet::setMaxOnTime() still applies while carrying and will
// drop the payload when it expires.
class PayloadApproach {
public:
    enum State : uint8_t { IDLE, SEARCH, APPROACH, YIELD, FINAL, BACKOUT, FIND_LINE, DONE, FAILED };

    // Tune these on the real robot. Box sizes are 0..255 = fraction of image.
    struct Config {
        uint8_t approachSpeed = 35;     // forward speed while far away (0..100)
        uint8_t creepSpeed = 15;        // speed near the block / final contact
        float steerGain = 0.5f;         // rot per unit of x error (error is -128..127)
        uint8_t maxRot = 40;            // steering limit
        uint8_t turnInPlaceError = 60;  // |x error| above this: turn without driving
        uint8_t closeHeight = 120;      // box height meaning "block right at the magnet"
        uint16_t closeDistanceMm = 60;  // or ultrasonic reading at/below this
        uint16_t finalCreepMs = 400;    // forward creep with magnet on
        uint8_t holdPercent = 60;       // magnet power while carrying
        uint16_t lostTimeoutMs = 800;   // target missing this long -> SEARCH
        uint16_t searchTimeoutMs = 6000;
        uint8_t searchRot = 25;
        uint8_t yieldHeight = 90;       // miniAuto box this tall = too close
        uint16_t yieldClearMs = 500;    // must stay clear this long before resuming
        uint16_t maxBackoutMs = 4000;
        uint16_t findLineTimeoutMs = 8000;
    };

    PayloadApproach(Motors& motors, Esp32Cam& cam, UltrasonicSensor& sonar,
                    LineSensor& line, Electromagnet& magnet)
        : motors_(motors), cam_(cam), sonar_(sonar), line_(line), magnet_(magnet) {}

    void start();   // begin searching for a payload
    void abort();   // stop motors, go IDLE (magnet left as-is)
    void update();

    State state() const { return state_; }
    bool busy() const { return state_ != IDLE && state_ != DONE && state_ != FAILED; }
    static const __FlashStringHelper* stateName(State s);

    Config config;

private:
    void enter(State s);
    void command(int16_t angle, uint8_t speed, int8_t rot);
    void stopMotors() { command(0, 0, 0); }

    Motors& motors_;
    Esp32Cam& cam_;
    UltrasonicSensor& sonar_;
    LineSensor& line_;
    Electromagnet& magnet_;

    State state_ = IDLE;
    uint32_t stateStartMs_ = 0;
    uint32_t lastUpdateMs_ = 0;
    uint32_t lastSeenMs_ = 0;
    uint32_t yieldClearSinceMs_ = 0;

    // Dead-reckoning: integral of (command × ms) on the way out.
    uint8_t lastSpeed_ = 0;
    int8_t lastRot_ = 0;
    int32_t fwdUnits_ = 0;
    int32_t rotUnits_ = 0;
    int8_t findDir_ = 1;
};
