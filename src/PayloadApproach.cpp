#include "PayloadApproach.h"

using namespace ObjProto;

void PayloadApproach::start() {
    fwdUnits_ = 0;
    rotUnits_ = 0;
    lastUpdateMs_ = millis();
    lastSeenMs_ = 0;
    enter(SEARCH);
}

void PayloadApproach::abort() {
    stopMotors();
    enter(IDLE);
}

void PayloadApproach::enter(State s) {
    state_ = s;
    stateStartMs_ = millis();
    if (s == YIELD) yieldClearSinceMs_ = 0;
    if (s == FINAL) magnet_.on();
    if (s == FIND_LINE) findDir_ = rotUnits_ > 0 ? -1 : 1;  // undo the net turn
    if (s == IDLE || s == DONE || s == FAILED) stopMotors();
}

void PayloadApproach::command(int16_t angle, uint8_t speed, int8_t rot) {
    lastSpeed_ = speed;
    lastRot_ = rot;
    motors_.drive(angle, speed, rot);
}

void PayloadApproach::update() {
    const uint32_t now = millis();
    const uint32_t dt = now - lastUpdateMs_;
    lastUpdateMs_ = now;
    const uint32_t elapsed = now - stateStartMs_;

    // Integrate the command that was active during the last dt.
    switch (state_) {
        case SEARCH: case APPROACH: case FINAL:
            fwdUnits_ += (int32_t)lastSpeed_ * dt;
            rotUnits_ += (int32_t)lastRot_ * dt;
            break;
        case BACKOUT:
            fwdUnits_ -= (int32_t)lastSpeed_ * dt;
            break;
        case FIND_LINE:
            rotUnits_ += (int32_t)lastRot_ * dt;
            break;
        default:
            break;
    }

    const Detection* target = cam_.find(OBJ_PAYLOAD);
    if (target) lastSeenMs_ = now;
    const Detection* bot = cam_.find(OBJ_MINIAUTO);
    const bool botTooClose = bot && bot->h >= config.yieldHeight;

    switch (state_) {
        case IDLE:
        case DONE:
        case FAILED:
            return;

        case SEARCH:
            if (target) { enter(APPROACH); break; }
            if (elapsed >= config.searchTimeoutMs) { enter(FAILED); break; }
            command(0, 0, (int8_t)config.searchRot);
            break;

        case APPROACH: {
            if (botTooClose) { stopMotors(); enter(YIELD); break; }
            if (!target) {
                if (now - lastSeenMs_ >= config.lostTimeoutMs) enter(SEARCH);
                else stopMotors();  // brief dropout: wait for the next frame
                break;
            }

            const bool sonarClose = sonar_.lastReadOk() && sonar_.distanceMm() > 0 &&
                                    sonar_.distanceMm() <= config.closeDistanceMm;
            if (target->h >= config.closeHeight || sonarClose) { enter(FINAL); break; }

            // Positive error = block is right of centre -> turn clockwise (negative rot).
            const int16_t err = (int16_t)target->cx - IMAGE_CENTER;
            float rotF = -err * config.steerGain;
            if (rotF > config.maxRot) rotF = config.maxRot;
            if (rotF < -config.maxRot) rotF = -config.maxRot;
            const int8_t rot = (int8_t)rotF;

            uint8_t speed = 0;
            if (abs(err) <= config.turnInPlaceError) {
                // Slow down linearly as the box grows toward closeHeight.
                const uint8_t h = target->h < config.closeHeight ? target->h : config.closeHeight;
                speed = config.creepSpeed +
                        (uint16_t)(config.approachSpeed - config.creepSpeed) *
                            (config.closeHeight - h) / config.closeHeight;
            }
            command(0, speed, rot);
            break;
        }

        case YIELD:
            stopMotors();
            if (botTooClose) {
                yieldClearSinceMs_ = 0;
            } else {
                if (yieldClearSinceMs_ == 0) yieldClearSinceMs_ = now;
                if (now - yieldClearSinceMs_ >= config.yieldClearMs) enter(target ? APPROACH : SEARCH);
            }
            break;

        case FINAL:
            if (elapsed < config.finalCreepMs) {
                command(0, config.creepSpeed, 0);
            } else {
                magnet_.setPower(config.holdPercent);
                stopMotors();
                enter(BACKOUT);
            }
            break;

        case BACKOUT:
            if (fwdUnits_ <= 0 || elapsed >= config.maxBackoutMs) { stopMotors(); enter(FIND_LINE); break; }
            command(180, config.approachSpeed, 0);
            break;

        case FIND_LINE:
            if (line_.anyOnLine()) { enter(DONE); break; }
            if (elapsed >= config.findLineTimeoutMs) { enter(FAILED); break; }
            command(0, 0, (int8_t)(findDir_ * config.searchRot));
            break;
    }
}

const __FlashStringHelper* PayloadApproach::stateName(State s) {
    switch (s) {
        case IDLE:      return F("IDLE");
        case SEARCH:    return F("SEARCH");
        case APPROACH:  return F("APPROACH");
        case YIELD:     return F("YIELD");
        case FINAL:     return F("FINAL");
        case BACKOUT:   return F("BACKOUT");
        case FIND_LINE: return F("FIND_LINE");
        case DONE:      return F("DONE");
        case FAILED:    return F("FAILED");
    }
    return F("?");
}
