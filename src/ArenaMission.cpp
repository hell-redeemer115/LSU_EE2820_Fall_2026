#include "ArenaMission.h"

using namespace ObjProto;

void ArenaMission::start() {
    // Different random hub turns on every run: mix floating-pin noise with the
    // time the start key was pressed.
    randomSeed(((uint32_t)analogRead(A0) << 16) ^ ((uint32_t)analogRead(A1) << 8) ^ micros());
    cam_.enableColors(true);
    // PayloadApproach's own SEARCH spins in place; keep it short so the hub
    // scan (discrete random turns) does the looking instead.
    payload_.config.searchTimeoutMs = config.pickupSearchMs;
    // The magnet's own auto-off would drop a block mid-delivery. The mission
    // enforces its own carry limit (carryMaxMs) instead; stop() restores it.
    if (state_ == IDLE) savedMagnetMaxOn_ = magnet_.maxOnTime();
    magnet_.setMaxOnTime(0);
    carrying_ = false;
    pickupFails_ = 0;
    hubLooks_ = 0;
    hubVisited_ = 0;
    hubHeading_ = 0;
    graceUntilMs_ = 0;
    lastLineMs_ = millis();
    if (payload_.busy()) payload_.abort();
    enter(LOCATE);
}

void ArenaMission::stop() {
    if (payload_.busy()) payload_.abort();
    halt();
    if (state_ != IDLE) magnet_.setMaxOnTime(savedMagnetMaxOn_);
    enter(IDLE);
}

void ArenaMission::reposition(int16_t angle, State next) {
    reposAngle_ = angle;
    reposNext_ = next;
    enter(REPOSITION);
}

// Restart the cycle from wherever we are, without ever giving up. Holding a
// block with the camera: go and deliver it. Otherwise: find the tape and head
// for the hub (blind delivery starts from there).
void ArenaMission::recover() {
    if (payload_.busy()) payload_.abort();
    halt();
    enter(carrying_ && !blind() ? FIND_ZONE : LOCATE);
}

void ArenaMission::setTargetColor(uint8_t colorId) {
    if (colorId <= COLOR_NONE || colorId >= COLOR_COUNT) return;
    target_ = colorId;
    // Already heading to a zone: re-aim at the new one.
    if (state_ == GO_TO_ZONE || state_ == ARRIVE) enter(FIND_ZONE);
}

void ArenaMission::enter(State s) {
    state_ = s;
    stateStartMs_ = millis();
    alignedSinceMs_ = 0;
    darkSinceMs_ = 0;
    clearSinceMs_ = 0;
    switch (s) {
        case PICKUP:   grabbed_ = false; payload_.start(); break;
        case DROP:     halt(); magnet_.off(); carrying_ = false; ++deliveries_; break;
        case FIND_ZONE:
        case GO_TO_ZONE: lastColourMs_ = millis(); break;
        case FOLLOW_IN: lastLineMs_ = millis(); break;
        case HUB_CREEP:
            // Arrived at the hub along a spoke: that direction is heading 0.
            hubHeading_ = 0;
            hubVisited_ = 0;
            hubLooks_ = 0;
            aimed_ = false;
            break;
        case BLIND_GRAB:
            aimed_ = false;
            magnet_.grab(200, payload_.config.holdPercent);  // pull-in, then hold
            break;
        case HUB_TURN:
            tapeUnder_ = line_.onLine(1) || line_.onLine(2);
            armed_ = !tapeUnder_;   // starting on a line: leave it before counting
            offSinceMs_ = 0;
            lastCrossMs_ = millis();
            break;
        case IDLE:     halt(); break;
        default: break;
    }
}

void ArenaMission::waitFor(State resume) {
    halt();
    resume_ = resume;
    enter(WAIT);
}

// ---------------------------------------------------------------------------
// Hub scan
// ---------------------------------------------------------------------------

void ArenaMission::planHubTurn(uint8_t avoidMask) {
    // Pick a random spoke direction not looked down yet and not in avoidMask
    // (none left: start a fresh round, still excluding where we are now).
    const uint8_t here = 1 << hubHeading_;
    if ((hubVisited_ | here | avoidMask) == 0xFF) hubVisited_ = 0;
    hubVisited_ |= here;
    uint8_t candidates[8];
    uint8_t n = 0;
    for (uint8_t h = 0; h < 8; ++h)
        if (!((hubVisited_ | avoidMask) & (1 << h))) candidates[n++] = h;
    const uint8_t target = candidates[random(n)];

    // Either direction, at random; count the crossings needed that way.
    hubDir_ = random(2) ? 1 : -1;
    crossingsLeft_ = hubDir_ > 0 ? (uint8_t)((target - hubHeading_ + 8) % 8)
                                 : (uint8_t)((hubHeading_ - target + 8) % 8);
    enter(HUB_TURN);
}

void ArenaMission::turnToHeading(uint8_t target) {
    const uint8_t ccw = (uint8_t)((target - hubHeading_ + 8) % 8);
    const uint8_t cw = (uint8_t)((hubHeading_ - target + 8) % 8);
    if (ccw == 0) { enter(HUB_LOOK); return; }
    hubDir_ = ccw < cw ? 1 : (cw < ccw ? -1 : (random(2) ? 1 : -1));  // tie: either way
    crossingsLeft_ = hubDir_ > 0 ? ccw : cw;
    enter(HUB_TURN);
}

void ArenaMission::countHubCrossing(uint32_t now) {
    lastCrossMs_ = now;
    hubHeading_ = (uint8_t)((hubHeading_ + 8 + hubDir_) % 8);
    if (crossingsLeft_ > 0) --crossingsLeft_;
    if (crossingsLeft_ == 0) {
        halt();
        enter(HUB_LOOK);
    }
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

void ArenaMission::followLine(uint8_t speed) {
    // position(): -3 (channel-0 side) .. +3 (channel-3 side). Assuming channel 3
    // is on the right, a positive position means the tape is to the right, so
    // turn clockwise (negative rot). Flip config.lineSign if it is the other way.
    const int8_t pos = line_.position();
    int16_t rot = -(int16_t)config.lineSign * pos * config.lineGain;
    if (rot > config.maxRot) rot = config.maxRot;
    if (rot < -config.maxRot) rot = -config.maxRot;
    drive(0, speed, (int8_t)rot);
}

void ArenaMission::steerToward(int16_t err, uint8_t speed) {
    // Positive error = target right of centre -> clockwise (negative rot).
    float rotF = -err * config.colourGain;
    if (rotF > config.maxRot) rotF = config.maxRot;
    if (rotF < -config.maxRot) rotF = -config.maxRot;
    drive(0, abs(err) > config.turnInPlaceErr ? 0 : speed, (int8_t)rotF);
}

uint8_t ArenaMission::biggestZoneCoverage() const {
    // The camera sends blobs biggest first.
    return cam_.colorBlobCount() ? cam_.colorBlob(0).confidence : 0;
}

bool ArenaMission::obstacleAhead(bool ignoreSonar) const {
    if (millis() < graceUntilMs_) return false;
    const Esp32Cam::Detection* bot = cam_.find(OBJ_MINIAUTO);
    if (bot && bot->h >= config.yieldHeight) return true;
    if (ignoreSonar) return false;
    return sonar_.lastReadOk() && sonar_.distanceMm() > 0 && sonar_.distanceMm() <= config.obstacleMm;
}

// ---------------------------------------------------------------------------
// State machine
// ---------------------------------------------------------------------------

void ArenaMission::update() {
    const uint32_t now = millis();
    const uint32_t elapsed = now - stateStartMs_;
    if (state_ == IDLE) return;
    if (line_.anyOnLine()) lastLineMs_ = now;

    // Watchdog: no state may last forever (e.g. a pickup that never gets close,
    // or line-following round and round). WAIT has its own limit.
    if (state_ != WAIT && elapsed >= config.stateTimeoutMs) { recover(); return; }

    // Magnet heat limit while carrying: drop the block and start over.
    if (carrying_ && now - carryStartMs_ >= config.carryMaxMs) {
        magnet_.off();
        carrying_ = false;
        recover();
        return;
    }

    // Camera vanished in a state that needs it: switch to the blind path.
    if (blind()) {
        if (state_ == FIND_ZONE || state_ == GO_TO_ZONE) { halt(); enter(LOCATE); return; }
        if (state_ == PICKUP && !grabbed_) { payload_.abort(); halt(); enter(HUB_LOOK); return; }
    }

    switch (state_) {
        case IDLE:
            return;

        case LOCATE: {
            halt();
            if (carrying_ && !blind()) { enter(FIND_ZONE); break; }  // still holding a block: deliver it
            if (!blind() && !cam_.hasFreshData() && elapsed < config.camWaitMs) break;
            const bool payloadAhead = cam_.find(OBJ_PAYLOAD) != nullptr;
            if (allDark() && !payloadAhead) enter(HUB_CREEP);  // started on the hub
            else if (!payloadAhead && biggestZoneCoverage() >= config.facingOutCoverage) enter(TURN_AROUND);
            else if (lineLike()) enter(FOLLOW_IN);
            else enter(FIND_LINE_AHEAD);
            break;
        }

        case FIND_LINE_AHEAD:
            if (lineLike()) { enter(FOLLOW_IN); break; }
            // Out of time, or something is in the way: look around instead.
            if (elapsed >= config.findAheadMs || obstacleAhead(false)) { enter(SWEEP); break; }
            drive(0, config.findAheadSpeed, 0);
            break;

        case SWEEP:
            if (lineLike()) { enter(FOLLOW_IN); break; }
            if (elapsed >= config.sweepMs) {
                // No tape within reach: strafe sideways (random side) to cross
                // new ground, creep forward again, and sweep the other way next.
                sweepDir_ = -sweepDir_;
                reposition(random(2) ? 90 : 270, FIND_LINE_AHEAD);
                break;
            }
            drive(0, 0, (int8_t)(sweepDir_ * config.turnRot));
            break;

        case TURN_AROUND:
            // Ignore the tape for the first part of the turn (we start on it),
            // then stop as soon as it is centred again.
            if (elapsed >= (uint32_t)config.turn180Ms * 6 / 10 && lineLike() && line_.centreOnLine()) {
                enter(FOLLOW_IN);
                break;
            }
            if (elapsed >= config.turn180Ms) {
                enter(lineLike() ? FOLLOW_IN : FIND_LINE_AHEAD);
                break;
            }
            drive(0, 0, (int8_t)config.turnRot);
            break;

        case FOLLOW_IN:
            if (obstacleAhead(false)) { waitFor(FOLLOW_IN); break; }
            {
                // Leave the tape only for a confirmed payload that is reasonably
                // close, so it doesn't cut across the arena for a distant block.
                const Esp32Cam::Detection* p = cam_.find(OBJ_PAYLOAD);
                if (cam_.objectPresent(OBJ_PAYLOAD) && p && p->h >= config.pickupStartHeight) {
                    enter(PICKUP);
                    break;
                }
            }
            if (!cam_.find(OBJ_PAYLOAD) && biggestZoneCoverage() >= config.facingOutCoverage) {
                enter(TURN_AROUND);  // following the spoke outward by mistake
                break;
            }
            // Hub crossing, or the tape vanished under the pile: scan from here.
            if (allDark() || now - lastLineMs_ >= config.lineLostMs) { enter(HUB_CREEP); break; }
            followLine(config.followSpeed);
            break;

        case HUB_CREEP:
            if (cam_.objectPresent(OBJ_PAYLOAD)) { enter(PICKUP); break; }
            if (elapsed >= config.hubCreepMs) { halt(); enter(HUB_LOOK); break; }
            drive(0, config.slowSpeed, 0);
            break;

        case HUB_LOOK:
            halt();
            if (blind()) {
                // No camera: scoop blind down a random spoke (not home), then
                // turn back to the home spoke to deliver.
                if (carrying_) {
                    if (hubHeading_ == config.blindHomeSpoke) enter(BLIND_OUT);
                    else turnToHeading(config.blindHomeSpoke);
                } else if (aimed_) {
                    enter(BLIND_GRAB);
                } else {
                    aimed_ = true;
                    planHubTurn(1 << config.blindHomeSpoke);
                }
                break;
            }
            if (carrying_) { enter(FIND_ZONE); break; }  // camera back while carrying
            if (obstacleAhead(true)) { waitFor(HUB_LOOK); break; }
            if (cam_.objectPresent(OBJ_PAYLOAD)) { enter(PICKUP); break; }
            if (elapsed < config.hubLookMs) break;  // let a few camera frames arrive
            if (++hubLooks_ > config.maxHubLooks) {
                // Nothing visible from the hub: go out along this spoke for a
                // look from further away, then come back and scan again.
                hubLooks_ = 0;
                enter(EXPLORE);
                break;
            }
            planHubTurn();
            break;

        case EXPLORE:
            if (obstacleAhead(false)) { waitFor(EXPLORE); break; }
            if (cam_.objectPresent(OBJ_PAYLOAD)) { enter(PICKUP); break; }
            if (elapsed >= config.exploreMs) { halt(); enter(TURN_AROUND); break; }  // back to the hub
            if (lineLike()) followLine(config.slowSpeed);
            else drive(0, config.slowSpeed, 0);
            break;

        case HUB_TURN: {
            if (cam_.objectPresent(OBJ_PAYLOAD)) { halt(); enter(PICKUP); break; }
            // Debounced tape edge on the centre probes. Each new piece of tape
            // after leaving the previous one is one spoke (45 degrees).
            const bool centre = line_.onLine(1) || line_.onLine(2);
            if (centre) {
                offSinceMs_ = 0;
                if (!tapeUnder_) {
                    tapeUnder_ = true;
                    if (armed_) { countHubCrossing(now); if (state_ != HUB_TURN) break; }
                }
            } else if (tapeUnder_) {
                if (offSinceMs_ == 0) offSinceMs_ = now;
                if (now - offSinceMs_ >= config.hubOffMs) { tapeUnder_ = false; armed_ = true; }
            } else {
                armed_ = true;
            }
            // Missed a line (worn tape, sensor too close to the centre where
            // lines merge)? Count it by time so it never spins forever.
            if (now - lastCrossMs_ >= (uint32_t)config.hub45Ms * 18 / 10) {
                countHubCrossing(now);
                armed_ = !centre;
                if (state_ != HUB_TURN) break;
            }
            drive(0, 0, (int8_t)(hubDir_ * config.hubTurnRot));
            break;
        }

        case PICKUP: {
            // payload_.update() runs from loop(); just watch the outcome.
            const PayloadApproach::State ps = payload_.state();
            if ((ps == PayloadApproach::BACKOUT || ps == PayloadApproach::FIND_LINE ||
                 ps == PayloadApproach::DONE) && !grabbed_) {
                grabbed_ = true;
                carrying_ = true;      // from here on, any recovery goes to deliver it
                carryStartMs_ = now;
                ++pickups_;
            }
            if (ps == PayloadApproach::DONE || (grabbed_ && ps == PayloadApproach::FAILED)) {
                // Holding a block. If it couldn't find the tape again, that's
                // fine: FIND_ZONE aims by colour and picks up the spoke on the way.
                pickupFails_ = 0;
                enter(FIND_ZONE);
            } else if (ps == PayloadApproach::FAILED || ps == PayloadApproach::IDLE) {
                // Lost the block before grabbing it. We're at the pile, so look
                // again from here (discrete turns) instead of spinning. After
                // several misses in a row, find the tape and come back in fresh.
                if (++pickupFails_ >= config.maxPickupFails) { pickupFails_ = 0; enter(LOCATE); }
                else enter(HUB_LOOK);
            }
            break;
        }

        case FIND_ZONE: {
            const Esp32Cam::Detection* z = cam_.findColor(target_);
            if (!z) {
                if (elapsed >= config.zoneSearchMs) {
                    // Not seen in ~1.5 turns (too close to a wall or robot?):
                    // back up a little and search the other way.
                    zoneDir_ = -zoneDir_;
                    reposition(180, FIND_ZONE);
                    break;
                }
                drive(0, 0, (int8_t)(zoneDir_ * config.zoneSearchRot));
                break;
            }
            const int16_t err = (int16_t)z->cx - IMAGE_CENTER;
            if (abs(err) <= config.alignTol) {
                halt();
                if (alignedSinceMs_ == 0) alignedSinceMs_ = now;
                if (now - alignedSinceMs_ >= config.alignHoldMs) enter(GO_TO_ZONE);
            } else {
                alignedSinceMs_ = 0;
                steerToward(err, 0);
            }
            break;
        }

        case GO_TO_ZONE: {
            const Esp32Cam::Detection* z = cam_.findColor(target_);
            const uint8_t cover = z ? z->confidence : 0;
            const bool near = cover >= config.nearCoverage;
            if (obstacleAhead(near)) { waitFor(GO_TO_ZONE); break; }  // zone edge may be a wall

            // Arrival: zone fills the view, or reaches the image bottom, or the
            // IR sensor has been all-dark on the zone floor for a moment.
            if (allDark() && near) {
                if (darkSinceMs_ == 0) darkSinceMs_ = now;
            } else {
                darkSinceMs_ = 0;
            }
            if (z && (cover >= config.arriveCoverage ||
                      (near && (uint16_t)z->cy + z->h / 2 >= config.arriveBottom) ||
                      (darkSinceMs_ && now - darkSinceMs_ >= config.darkZoneMs))) {
                enter(ARRIVE);
                break;
            }

            if (!z) {
                if (now - lastColourMs_ >= config.colourLostMs) { enter(FIND_ZONE); break; }
                if (lineLike()) followLine(config.slowSpeed);  // brief dropout: keep on the tape
                else halt();
                break;
            }
            lastColourMs_ = now;
            const int16_t err = (int16_t)z->cx - IMAGE_CENTER;
            const uint8_t speed = near ? config.slowSpeed : config.followSpeed;
            if (lineLike() && abs(err) <= config.lineTrustErr) followLine(speed);
            else steerToward(err, speed);
            break;
        }

        case ARRIVE:
            if (elapsed >= config.arriveCreepMs) { enter(DROP); break; }
            drive(0, config.slowSpeed, 0);
            break;

        case DROP:
            halt();
            if (elapsed >= config.dropMs) enter(BACK_OUT);
            break;

        case BACK_OUT:
            if (elapsed >= config.backoutMs) { halt(); enter(TURN_AROUND); break; }
            drive(180, config.backoutSpeed, 0);
            break;

        case BLIND_GRAB: {
            // Magnet on, creep out. The ultrasonic reading close means we hit
            // something (hopefully a block): stop there.
            const bool close = sonar_.lastReadOk() && sonar_.distanceMm() > 0 &&
                               sonar_.distanceMm() <= payload_.config.closeDistanceMm;
            if (elapsed >= config.blindReachMs || close) {
                halt();
                blindFwdMs_ = (uint16_t)elapsed;
                enter(BLIND_RETURN);
                break;
            }
            drive(0, config.slowSpeed, 0);
            break;
        }

        case BLIND_RETURN:
            // Reverse the same time, back onto the hub (no encoders: rough).
            if (elapsed >= blindFwdMs_) {
                halt();
                carrying_ = true;  // assumed: nothing can confirm the catch
                carryStartMs_ = now;
                ++pickups_;
                enter(HUB_LOOK);   // -> turn to the home spoke
                break;
            }
            drive(180, config.slowSpeed, 0);
            break;

        case BLIND_OUT:
            // Follow the home spoke out until the tape ends in the zone.
            // The ultrasonic is the only obstacle sensor without the camera.
            if (obstacleAhead(false)) { waitFor(BLIND_OUT); break; }
            if (elapsed >= config.blindOutMinMs) {
                if (allDark()) {
                    if (darkSinceMs_ == 0) darkSinceMs_ = now;
                } else {
                    darkSinceMs_ = 0;
                }
                if ((darkSinceMs_ && now - darkSinceMs_ >= config.darkZoneMs) ||
                    now - lastLineMs_ >= config.lineLostMs) {
                    enter(ARRIVE);
                    break;
                }
            }
            if (lineLike()) followLine(config.followSpeed);
            else drive(0, config.slowSpeed, 0);
            break;

        case REPOSITION:
            // Short nudge (strafe or back up) before retrying a search.
            if (elapsed >= config.reposMs || (reposAngle_ == 0 && obstacleAhead(false))) {
                halt();
                enter(reposNext_);
                break;
            }
            drive(reposAngle_, config.reposSpeed, 0);
            break;

        case WAIT: {
            halt();
            const bool blocked = obstacleAhead(resume_ == GO_TO_ZONE &&
                                               biggestZoneCoverage() >= config.nearCoverage);
            if (blocked) {
                clearSinceMs_ = 0;
            } else {
                if (clearSinceMs_ == 0) clearSinceMs_ = now;
                if (now - clearSinceMs_ >= config.clearMs) { enter(resume_); break; }
            }
            if (elapsed >= config.waitMaxMs) {
                // Probably two robots waiting on each other: carry on carefully.
                graceUntilMs_ = now + config.graceMs;
                enter(resume_);
            }
            break;
        }
    }
}

const __FlashStringHelper* ArenaMission::stateName(State s) {
    switch (s) {
        case IDLE:            return F("IDLE");
        case LOCATE:          return F("LOCATE");
        case FIND_LINE_AHEAD: return F("FIND_LINE_AHEAD");
        case SWEEP:           return F("SWEEP");
        case TURN_AROUND:     return F("TURN_AROUND");
        case FOLLOW_IN:       return F("FOLLOW_IN");
        case HUB_CREEP:       return F("HUB_CREEP");
        case HUB_LOOK:        return F("HUB_LOOK");
        case HUB_TURN:        return F("HUB_TURN");
        case PICKUP:          return F("PICKUP");
        case FIND_ZONE:       return F("FIND_ZONE");
        case GO_TO_ZONE:      return F("GO_TO_ZONE");
        case ARRIVE:          return F("ARRIVE");
        case DROP:            return F("DROP");
        case BACK_OUT:        return F("BACK_OUT");
        case WAIT:            return F("WAIT");
        case EXPLORE:         return F("EXPLORE");
        case REPOSITION:      return F("REPOSITION");
        case BLIND_GRAB:      return F("BLIND_GRAB");
        case BLIND_RETURN:    return F("BLIND_RETURN");
        case BLIND_OUT:       return F("BLIND_OUT");
    }
    return F("?");
}
