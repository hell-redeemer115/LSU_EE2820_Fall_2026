#pragma once
#include <Arduino.h>
#include "Electromagnet.h"
#include "Esp32Cam.h"
#include "LineSensor.h"
#include "Motors.h"
#include "PayloadApproach.h"
#include "UltrasonicSensor.h"

// Full arena run: collect payloads from the centre and deliver them to the
// assigned colour zone, over and over.
//
// Arena (hexagon): six tape spokes run from the payload pile in the centre out
// to six coloured zones at the edges (purple, light blue, green, yellow,
// orange, pink, clockwise from the top). The tape runs into each zone.
//
// Cycle:
//   LOCATE -> (TURN_AROUND) -> FOLLOW_IN -> [HUB_CREEP -> HUB_LOOK <-> HUB_TURN]
//          -> PICKUP -> FIND_ZONE -> GO_TO_ZONE -> ARRIVE -> DROP -> BACK_OUT
//          -> TURN_AROUND -> FOLLOW_IN -> ...
//
//   LOCATE       Wait for the camera, then work out where we are. The robot may
//                start on a spoke or inside a colour zone, facing either way:
//                - a big zone colour fills the view and no payload is seen
//                  -> facing outward, TURN_AROUND
//                - line under the sensor -> FOLLOW_IN
//                - no line (e.g. inside a zone) -> FIND_LINE_AHEAD
//   FIND_LINE_AHEAD  Creep forward until the line sensor sees tape, then
//                SWEEP (rotate in place) if that times out.
//   FOLLOW_IN    Line-follow toward the centre. Hands over to PICKUP when a
//                payload is confirmed by the camera. At the hub crossing, or
//                when the tape disappears under the pile, goes to HUB_CREEP.
//                If a zone colour grows large instead, it was heading
//                outward: TURN_AROUND.
//   HUB_CREEP    Creep a little further so the robot turns about the hub
//                centre instead of beside it.
//   HUB_LOOK     Stop and look. Payload in sight -> PICKUP. Otherwise pick a
//                random spoke direction not looked down yet and HUB_TURN to it.
//   HUB_TURN     The hub has 8 tape lines 45 degrees apart, so "rotate until
//                the tape is seen" would stop on the first line every time.
//                Instead, rotate (either direction, chosen at random) and
//                COUNT tape crossings until the chosen spoke is reached. A
//                timed fallback counts a crossing the sensor missed. If a
//                payload appears mid-turn, it goes straight to PICKUP.
//                No spinning in circles: each look-and-turn is one discrete
//                step, and it gives up after maxHubLooks.
//   PICKUP       PayloadApproach drives off the line, grabs a block and comes
//                back to *a* line (not necessarily the same spoke). Its own
//                search spin is capped at pickupSearchMs; if it loses the
//                block, the mission goes back to HUB_LOOK instead of spinning.
//   FIND_ZONE    Rotate in place until the assigned colour is centred in the
//                camera image. That points the robot down the right spoke.
//   GO_TO_ZONE   Drive toward the colour. Steers on the tape when the tape
//                agrees with the colour's direction, otherwise on the colour
//                itself (so crossing other spokes near the hub doesn't lead
//                it astray).
//   ARRIVE       Zone fills the view (or the IR sensor goes all-dark on the
//                zone): creep in a little further.
//   DROP         Magnet off, pause for the block to fall.
//   BACK_OUT     Reverse out of the zone.
//   TURN_AROUND  Rotate ~180 degrees, stopping early when the tape is centred.
//   WAIT         A miniAuto is close in the camera, or the ultrasonic sees an
//                obstacle: stop until it clears (resume anyway after a while).
//   EXPLORE      12 hub looks found nothing: drive out along the current spoke
//                for a look from further away, then TURN_AROUND back to the hub.
//   REPOSITION   Short strafe or back-up before retrying a search that came
//                up empty (line SWEEP, zone FIND_ZONE).
//
// NEVER ENDS: once start()ed, the mission has no finished or failed state.
// The robot can't be touched during a match, so every dead end is a recovery:
//   - line not found       -> strafe to a random side, creep, sweep the other way
//   - hub shows nothing    -> EXPLORE a spoke, come back, scan again
//   - repeated lost blocks -> LOCATE (find the tape, come back to the hub)
//   - zone colour not seen -> back up, search the other direction
//   - any state > stateTimeoutMs (watchdog) -> recover(): deliver if carrying,
//     else LOCATE
//   - carrying > carryMaxMs (magnet heat) -> drop the block, recover()
// Only stop() (serial 'x' or a manual drive key) idles it.
//
// CAMERA OPTIONAL: the mission checks cam.connected() every loop.
// With the camera: everything above. Without it (BLIND mode):
//   - LOCATE doesn't wait for camera data and assumes the robot faces the hub
//   - FOLLOW_IN -> hub as normal; HUB_LOOK turns (random direction) to a
//     random spoke other than the home spoke, then
//   - BLIND_GRAB    magnet on, creep out blindReachMs (stop early if the
//                   ultrasonic is close), then
//   - BLIND_RETURN  reverse the same time back to the hub; assume a block
//                   was caught (there is no sensor to confirm it)
//   - HUB_TURN back to the home spoke (blindHomeSpoke = the spoke it arrived
//     along), then BLIND_OUT follows that tape out until the tape ends in the
//     zone (line lost or IR all-dark), and DROP/BACK_OUT/TURN_AROUND as usual.
//   Blind delivery goes to whichever zone the robot came in from, so START
//   THE ROBOT ON ITS ASSIGNED ZONE'S SPOKE (or in that zone) facing the hub.
//   If the camera appears or vanishes mid-run, the mission switches over at
//   the next safe point (hub look, zone search) without stopping.
//
// Call order every loop: sensors' update(), magnet.update(), payload.update(),
// then mission.update(). While running, the mission owns the motors and uses
// the PayloadApproach for pickups.
//
// No encoders or IMU: turns are timed, and every threshold below is UNTUNED.
class ArenaMission {
public:
    enum State : uint8_t {
        IDLE, LOCATE, FIND_LINE_AHEAD, SWEEP, TURN_AROUND, FOLLOW_IN,
        HUB_CREEP, HUB_LOOK, HUB_TURN, EXPLORE, PICKUP,
        FIND_ZONE, GO_TO_ZONE, ARRIVE, DROP, BACK_OUT, WAIT, REPOSITION,
        BLIND_GRAB, BLIND_RETURN, BLIND_OUT
    };

    struct Config {
        // Line following
        uint8_t followSpeed = 30;
        uint8_t slowSpeed = 18;
        int8_t lineGain = 8;            // rot per unit of LineSensor::position() (-3..3)
        int8_t lineSign = 1;            // flip to -1 if it steers away from the tape
        uint16_t lineLostMs = 400;      // no tape this long while FOLLOW_IN -> PICKUP
        uint8_t pickupStartHeight = 30; // payload box at least this tall before leaving the tape

        // Hub (centre): 8 tape lines, 45 degrees apart
        uint16_t hubCreepMs = 250;      // creep past the crossing so it turns about the centre
        uint16_t hubLookMs = 600;       // stand still this long to let the camera look
        uint8_t hubTurnRot = 22;        // slower than turnRot so crossings aren't missed
        uint16_t hub45Ms = 450;         // time for 45 degrees at hubTurnRot (TUNE)
        uint16_t hubOffMs = 40;         // tape must be gone this long between crossings
        uint8_t maxHubLooks = 12;       // looks without a payload, then EXPLORE a spoke
        uint16_t pickupSearchMs = 1500; // cap on PayloadApproach's search spin

        // Colour steering (cx error is -128..127)
        float colourGain = 0.35f;
        uint8_t maxRot = 35;
        uint8_t turnInPlaceErr = 60;    // |err| above this: turn without driving
        uint8_t alignTol = 18;          // |err| that counts as "centred"
        uint16_t alignHoldMs = 200;     // must stay centred this long
        uint8_t lineTrustErr = 45;      // only trust the tape if colour |err| is below this
        uint8_t zoneSearchRot = 22;
        uint16_t zoneSearchMs = 9000;   // ~1.5 turns, then back up and search the other way
        uint16_t colourLostMs = 800;

        // Zone detection (coverage = % of image)
        uint8_t facingOutCoverage = 35; // big zone ahead + no payload = facing outward
        uint8_t nearCoverage = 15;      // slow down; IR all-dark now means "in the zone"
        uint8_t arriveCoverage = 45;    // zone fills this much of the view = arrived
        uint8_t arriveBottom = 240;     // ...or blob reaches the image bottom (cy + h/2)
        uint16_t darkZoneMs = 150;      // all four IR channels dark this long
        uint16_t arriveCreepMs = 500;

        // Delivery and turning
        uint16_t dropMs = 600;
        uint8_t backoutSpeed = 30;
        uint16_t backoutMs = 900;
        uint8_t turnRot = 30;
        uint16_t turn180Ms = 1800;      // time for ~180 degrees at turnRot (TUNE FIRST)

        // Finding the line from a zone / unknown spot
        uint8_t findAheadSpeed = 18;
        uint16_t findAheadMs = 4000;
        uint16_t sweepMs = 4000;

        // Safety
        uint8_t yieldHeight = 90;       // miniAuto box this tall = too close
        uint16_t obstacleMm = 120;      // ultrasonic stop distance
        uint16_t clearMs = 500;
        uint16_t waitMaxMs = 4000;      // then resume anyway for graceMs
        uint16_t graceMs = 1500;
        uint16_t camWaitMs = 1500;      // LOCATE: wait this long for camera data
        uint8_t maxPickupFails = 3;     // in a row, then go find the tape again

        // Never-ending run: recovery instead of giving up
        uint16_t exploreMs = 2500;      // drive out along a spoke when the hub shows nothing
        uint8_t reposSpeed = 25;
        uint16_t reposMs = 700;         // strafe / back-up nudge before retrying a search
        uint16_t stateTimeoutMs = 30000;// watchdog: any state this long -> recover
        uint32_t carryMaxMs = 90000;    // magnet heat limit: drop the block after this long

        // Blind mode (no camera)
        uint16_t blindReachMs = 900;    // magnet-on creep out from the hub to scoop a block
        uint16_t blindOutMinMs = 1500;  // ignore "zone reached" this long (still on the hub)
        uint8_t blindHomeSpoke = 4;     // spoke behind the arrival direction = where it came from
    };

    ArenaMission(Motors& motors, Esp32Cam& cam, UltrasonicSensor& sonar, LineSensor& line,
                 Electromagnet& magnet, PayloadApproach& payload)
        : motors_(motors), cam_(cam), sonar_(sonar), line_(line), magnet_(magnet), payload_(payload) {}

    void start();
    void stop();     // motors off, pickup aborted, IDLE (magnet left as-is)
    void update();

    // Delivery zone, ObjProto::COLOR_PURPLE..COLOR_PINK. Can change mid-run.
    void setTargetColor(uint8_t colorId);
    uint8_t targetColor() const { return target_; }

    State state() const { return state_; }
    // Once started, the mission only stops when stop() is called: it has no
    // end or failure state.
    bool running() const { return state_ != IDLE; }
    bool carrying() const { return carrying_; }
    // True while the camera is missing and the mission runs blind.
    bool blind() const { return !cam_.connected(); }
    uint8_t pickups() const { return pickups_; }
    uint8_t deliveries() const { return deliveries_; }
    static const __FlashStringHelper* stateName(State s);

    Config config;

private:
    void enter(State s);
    void drive(int16_t angle, uint8_t speed, int8_t rot) { motors_.drive(angle, speed, rot); }
    void halt() { motors_.stop(); }
    void followLine(uint8_t speed);
    void steerToward(int16_t err, uint8_t speed);
    bool lineLike() const { return line_.raw() != 0 && line_.raw() != 0x0F; }
    bool allDark() const { return line_.raw() == 0x0F; }
    uint8_t biggestZoneCoverage() const;
    bool obstacleAhead(bool ignoreSonar) const;
    void waitFor(State resume);
    void planHubTurn(uint8_t avoidMask = 0);  // random unvisited spoke, random direction
    void turnToHeading(uint8_t target);        // shortest way to a given spoke
    void countHubCrossing(uint32_t now);
    void reposition(int16_t angle, State next);  // short nudge, then `next`
    void recover();                               // safe restart point for the cycle

    Motors& motors_;
    Esp32Cam& cam_;
    UltrasonicSensor& sonar_;
    LineSensor& line_;
    Electromagnet& magnet_;
    PayloadApproach& payload_;

    State state_ = IDLE;
    State resume_ = IDLE;
    uint8_t target_ = ObjProto::COLOR_GREEN;
    uint32_t stateStartMs_ = 0;
    uint32_t lastLineMs_ = 0;
    uint32_t lastColourMs_ = 0;
    uint32_t alignedSinceMs_ = 0;
    uint32_t darkSinceMs_ = 0;
    uint32_t clearSinceMs_ = 0;
    uint32_t graceUntilMs_ = 0;
    bool grabbed_ = false;          // PayloadApproach got as far as backing out with a block
    bool carrying_ = false;         // holding a block on the way to the zone
    uint32_t carryStartMs_ = 0;
    uint32_t savedMagnetMaxOn_ = 0; // magnet safety timeout to restore on stop()
    int8_t sweepDir_ = 1;           // alternates so searches go both ways
    int8_t zoneDir_ = 1;
    int16_t reposAngle_ = 0;
    State reposNext_ = LOCATE;
    bool aimed_ = false;            // blind: already turned to a random spoke to scoop
    uint16_t blindFwdMs_ = 0;       // blind: how long it drove out, to reverse the same

    // Hub scan. Headings are spoke indexes 0..7 relative to where the robot
    // arrived (+1 = one spoke counter-clockwise). No compass: dead reckoning
    // by counted crossings.
    uint8_t hubHeading_ = 0;
    uint8_t hubVisited_ = 0;        // bit i = already looked down spoke i
    uint8_t hubLooks_ = 0;
    int8_t hubDir_ = 1;             // +1 CCW, -1 CW
    uint8_t crossingsLeft_ = 0;
    bool tapeUnder_ = false;        // debounced: centre probes on tape
    bool armed_ = false;            // left the starting line, so the next tape counts
    uint32_t offSinceMs_ = 0;
    uint32_t lastCrossMs_ = 0;
    uint8_t pickupFails_ = 0;
    uint8_t pickups_ = 0;
    uint8_t deliveries_ = 0;
};
