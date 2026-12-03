// miniAuto arena firmware + bench test. Open the serial monitor at 9600 baud.
// Serial keys:
//   m        start the arena mission (collect payloads, deliver to target colour)
//   1..6     set the target colour: 1 purple, 2 light blue, 3 green, 4 yellow,
//            5 orange, 6 pink (clockwise from the top of the arena)
//   w/a/s/d  manual drive (forward / strafe left / back / strafe right)
//   x        stop everything (motors, mission, payload approach)
//   p        camera-guided payload pickup only
//   g/n/f    electromagnet grab / full on / off
// Object appear/disappear events from the camera are printed as they happen.

#include <Arduino.h>
#include "ArenaMission.h"
#include "Electromagnet.h"
#include "Esp32Cam.h"
#include "LineSensor.h"
#include "Motors.h"
#include "PayloadApproach.h"
#include "UltrasonicSensor.h"

// Delivery zone used until a 1..6 key changes it.
constexpr uint8_t DEFAULT_TARGET_COLOR = ObjProto::COLOR_GREEN;

LineSensor line;
UltrasonicSensor sonar;
Esp32Cam cam;
Motors motors;
Electromagnet magnet;
PayloadApproach payload(motors, cam, sonar, line, magnet);
ArenaMission mission(motors, cam, sonar, line, magnet, payload);

static void report(const __FlashStringHelper* name, bool ok) {
    Serial.print(name);
    Serial.println(ok ? F(": OK") : F(": NOT FOUND"));
}

// Called by cam.update() when a predefined object appears or disappears.
static void onObject(Esp32Cam::ObjectClass cls, bool appeared, const Esp32Cam::Detection& det) {
    Serial.print(F(">> "));
    Serial.print(Esp32Cam::className(cls));
    Serial.print(appeared ? F(" DETECTED at x=") : F(" LOST (last x="));
    Serial.print(det.cx);
    if (!appeared) Serial.print(')');
    Serial.println();
}

static void handleSerial() {
    while (Serial.available()) {
        const char c = Serial.read();
        // Manual drive keys take the motors back from the automatic controllers.
        if (c && strchr("wasdx", c)) {
            if (mission.running()) mission.stop();
            if (payload.busy()) payload.abort();
        }
        if (c >= '1' && c <= '6') {
            mission.setTargetColor(ObjProto::COLOR_PURPLE + (c - '1'));
            Serial.print(F("Target colour: "));
            Serial.println(Esp32Cam::colorName(mission.targetColor()));
            continue;
        }
        switch (c) {
            case 'm':
                Serial.print(F("Mission start, target "));
                Serial.println(Esp32Cam::colorName(mission.targetColor()));
                mission.start();
                break;
            case 'w': motors.forward(10); break;
            case 's': motors.backward(10); break;
            case 'a': motors.strafeLeft(10); break;
            case 'd': motors.strafeRight(10); break;
            case 'x': motors.stop(); break;
            case 'p':
                if (!cam.connected()) Serial.println(F("Pickup needs the camera (not connected)"));
                else if (!mission.running()) payload.start();
                break;
            case 'g': magnet.grab(); break;
            case 'n': magnet.on(); break;
            case 'f': magnet.off(); break;
        }
    }
}

static void printStatus() {
    Serial.print(F("line="));
    for (uint8_t ch = 0; ch < LineSensor::NUM_CHANNELS; ++ch) Serial.print(line.onLine(ch));
    Serial.print(F(" dist="));
    Serial.print(sonar.distanceMm());
    Serial.print(F("mm cam="));
    Serial.print(!cam.connected() ? F("none") : cam.hasFreshData() ? F("ok") : F("--"));
    Serial.print(F(" objs="));
    for (uint8_t i = 0; i < cam.detectionCount(); ++i) {
        const Esp32Cam::Detection& d = cam.detection(i);
        Serial.print(Esp32Cam::className((Esp32Cam::ObjectClass)d.cls));
        Serial.print('@');
        Serial.print(d.cx);
        Serial.print('/');
        Serial.print(d.h);
        Serial.print(' ');
    }
    Serial.print(F(" zones="));
    for (uint8_t i = 0; i < cam.colorBlobCount(); ++i) {
        const Esp32Cam::Detection& z = cam.colorBlob(i);
        Serial.print(Esp32Cam::colorName(z.cls));
        Serial.print('@');
        Serial.print(z.cx);
        Serial.print('/');
        Serial.print(z.confidence);
        Serial.print(F("% "));
    }
    Serial.print(F(" magnet="));
    Serial.print(magnet.power());
    Serial.print(F("% pick="));
    Serial.print(PayloadApproach::stateName(payload.state()));
    Serial.print(F(" mission="));
    Serial.print(ArenaMission::stateName(mission.state()));
    Serial.print(F(" ->"));
    Serial.print(Esp32Cam::colorName(mission.targetColor()));
    Serial.print(F(" got="));
    Serial.print(mission.pickups());
    Serial.print(F(" del="));
    Serial.println(mission.deliveries());
}

void setup() {
    Serial.begin(9600);
    motors.begin();
    magnet.begin();
    // Safety auto-off. Long enough to carry a block across the arena; it also
    // drops a carried payload when it expires.
    magnet.setMaxOnTime(60000);

    report(F("Line follower"), line.begin());
    report(F("Ultrasonic"), sonar.begin());
    // The camera is optional: without it the mission runs blind (see
    // ArenaMission.h) and the camera is picked up automatically if plugged in.
    report(F("ESP32-S3 cam"), cam.begin());
    if (!cam.connected()) Serial.println(F("No camera: mission will run BLIND"));
    cam.onObjectEvent(onObject);
    cam.enableColors(true);  // zone colours for the mission and the status line
    mission.setTargetColor(DEFAULT_TARGET_COLOR);
    Serial.println(F("Keys: m=mission 1-6=colour x=stop p=pickup wasd=drive g/n/f=magnet"));
}

void loop() {
    handleSerial();
    line.update();
    sonar.update();
    cam.update();      // fires onObject() events; skipped when no camera
    static bool camWas = cam.connected();
    if (cam.connected() != camWas) {
        camWas = cam.connected();
        Serial.println(camWas ? F(">> Camera connected: full mission")
                              : F(">> Camera lost: mission runs BLIND"));
    }
    magnet.update();
    payload.update();  // no-op unless started (by 'p' or by the mission)
    mission.update();  // no-op unless started with 'm'

    static uint32_t lastPrint = 0;
    if (millis() - lastPrint >= 250) {
        lastPrint = millis();
        printStatus();
        // Ultrasonic LEDs: red when close, green when clear.
        if (sonar.lastReadOk()) {
            if (sonar.distanceMm() < 150) sonar.setColor(255, 0, 0);
            else sonar.setColor(0, 255, 0);
        }
    }
    delay(10);
}
