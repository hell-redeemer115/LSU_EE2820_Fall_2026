#pragma once
#include "Sensor.h"
#include "MiniAutoConfig.h"
#include "ObjectProtocol.h"

// Hiwonder ESP32-S3 vision module, the miniAuto's "ESP32 CAM" (I2C slave 0x53).
//
// The camera does the image processing on the ESP32 and the UNO polls result
// registers over I2C at 100 kHz. I2C can't push data to the UNO, so
// "detected" events come from polling in update(). Call update() every loop.
//
// Two modes, matching whichever firmware is on the ESP32:
//
//   MODE_OBJECTS (default): custom firmware, protocol in ObjectProtocol.h.
//     Reports predefined objects (other miniAutos, payload blocks) with
//     bounding boxes. Each class is debounced: it must appear in
//     CONFIRM_FRAMES new frames to count as present, and be missing for
//     LOSE_FRAMES to count as gone. Register a callback with onObjectEvent()
//     to be told when an object appears or disappears.
//
//   MODE_COLOR_ID: stock Hiwonder color-recognition firmware. Register 0xC5,
//     7 bytes; bytes 0..4 = red, yellow, green, blue, black (255 = not seen).
class Esp32Cam : public Sensor {
public:
    using Detection = ObjProto::Detection;
    using ObjectClass = ObjProto::ObjectClass;

    enum Mode : uint8_t { MODE_OBJECTS, MODE_COLOR_ID };

    // appeared = true when the object becomes present, false when it is lost.
    // `det` is the current detection (on appear) or the last one seen (on lose).
    using ObjectEventCallback = void (*)(ObjectClass cls, bool appeared, const Detection& det);

    static constexpr uint8_t CONFIRM_FRAMES = 2;
    static constexpr uint8_t LOSE_FRAMES = 3;
    static constexpr uint16_t STALE_MS = 500;  // no new frame this long = camera stalled
    static constexpr uint8_t MAX_FAILS = 5;     // failed reads in a row = unplugged
    static constexpr uint16_t RECHECK_MS = 2000;// probe for a missing camera this often

    explicit Esp32Cam(uint8_t address = MiniAuto::ESP32S3_CAM_ADDR) : Sensor(address) {}

    // The camera is OPTIONAL. begin() probes the I2C address; if nothing
    // answers, update() skips all camera reads and only re-probes every
    // RECHECK_MS, so a camera plugged in later is picked up automatically.
    // MAX_FAILS failed reads in a row mark it disconnected again. While
    // disconnected every getter reports "nothing seen".
    bool begin() override;
    bool update() override;
    bool connected() const { return connected_; }

    void setMode(Mode m) { mode_ = m; }
    Mode mode() const { return mode_; }

    // ---------------- Object detection (MODE_OBJECTS) ----------------
    void onObjectEvent(ObjectEventCallback cb) { callback_ = cb; }

    // Detections below this confidence are ignored (default 50 %).
    void setMinConfidence(uint8_t percent) { minConfidence_ = percent; }

    // Debounced: true while the object is considered present.
    bool objectPresent(ObjectClass cls) const {
        return cls < ObjProto::OBJ_CLASS_COUNT && present_[cls];
    }

    // Largest box of that class in the latest frame, or nullptr.
    // Not debounced. Use it for steering once objectPresent() is true.
    const Detection* find(ObjectClass cls) const;

    uint8_t detectionCount() const { return count_; }
    const Detection& detection(uint8_t i) const { return dets_[i]; }

    // True if the last update() received a new frame from the camera.
    bool newFrame() const { return newFrame_; }
    // True if a frame has arrived within STALE_MS.
    bool hasFreshData() const { return haveFrame_ && millis() - lastFrameMs_ <= STALE_MS; }

    static const __FlashStringHelper* className(ObjectClass cls);

    // ---------------- Arena color blobs (custom firmware, MODE_OBJECTS) ----------------
    // When enabled, update() also reads REG_COLORS: the largest blob of each
    // arena zone color (ObjProto::ColorId) in the latest camera frame.
    // Records: cls = ColorId, confidence = % of the image covered, cx/cy/w/h as
    // for objects. Not debounced. Costs one extra 26-byte I2C read per loop.
    void enableColors(bool on) { readColors_ = on; if (!on) colorCount_ = 0; }
    // Largest blob of that color in the latest color frame, or nullptr.
    const Detection* findColor(uint8_t colorId) const;
    uint8_t colorBlobCount() const { return colorCount_; }
    const Detection& colorBlob(uint8_t i) const { return colors_[i]; }
    static const __FlashStringHelper* colorName(uint8_t colorId);

    // ---------------- Color recognition (MODE_COLOR_ID, stock firmware) ----------------
    enum Color : uint8_t { RED = 0, YELLOW, GREEN, BLUE, BLACK, NUM_COLORS };
    static constexpr uint8_t REG_COLOR_ID = 0xC5;
    static constexpr uint8_t COLOR_ID_LEN = 7;
    static constexpr uint8_t NOT_DETECTED = 0xFF;

    uint8_t colorValue(Color c) const { return c < NUM_COLORS ? colorIds_[c] : NOT_DETECTED; }
    // Treats 0 and 255 as "not seen". The wiki's text and example code disagree
    // on the ID numbering, so print colorValue() on your module to check.
    bool colorSeen(Color c) const {
        uint8_t v = colorValue(c);
        return v != NOT_DETECTED && v != 0;
    }

    // Read any result register (max 32 bytes). Returns bytes read or -1.
    int readResult(uint8_t reg, uint8_t* buf, uint8_t len) const {
        return readRegisters(reg, buf, len);
    }

private:
    void markLost();
    bool readDetections();
    bool readColorBlobs();
    bool readColorIds();
    void updatePresence();
    void clearPresence();
    void fire(ObjectClass cls, bool appeared, const Detection& det);

    bool connected_ = false;
    uint8_t failCount_ = 0;
    uint32_t lastProbeMs_ = 0;

    Mode mode_ = MODE_OBJECTS;
    ObjectEventCallback callback_ = nullptr;
    uint8_t minConfidence_ = 50;

    Detection dets_[ObjProto::MAX_DETECTIONS] = {};
    uint8_t count_ = 0;
    uint8_t frameId_ = 0;
    bool haveFrame_ = false;
    bool newFrame_ = false;
    uint32_t lastFrameMs_ = 0;

    bool present_[ObjProto::OBJ_CLASS_COUNT] = {};
    uint8_t hits_[ObjProto::OBJ_CLASS_COUNT] = {};
    uint8_t misses_[ObjProto::OBJ_CLASS_COUNT] = {};
    Detection lastSeen_[ObjProto::OBJ_CLASS_COUNT] = {};

    bool readColors_ = false;
    Detection colors_[ObjProto::MAX_DETECTIONS] = {};
    uint8_t colorCount_ = 0;
    uint8_t colorFrameId_ = 0;
    uint32_t lastColorFrameMs_ = 0;

    uint8_t colorIds_[NUM_COLORS] = {NOT_DETECTED, NOT_DETECTED, NOT_DETECTED,
                                     NOT_DETECTED, NOT_DETECTED};
};
