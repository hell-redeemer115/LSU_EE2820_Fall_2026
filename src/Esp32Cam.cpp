#include "Esp32Cam.h"
#include <Wire.h>

using namespace ObjProto;

bool Esp32Cam::begin() {
    Wire.begin();
    Wire.setClock(100000);  // the vision module expects 100 kHz
    Wire.setWireTimeout(25000, true);  // never hang if the camera holds the bus
    connected_ = isConnected();
    failCount_ = 0;
    lastProbeMs_ = millis();
    return connected_;
}

void Esp32Cam::markLost() {
    connected_ = false;
    failCount_ = 0;
    lastProbeMs_ = millis();
    count_ = 0;
    colorCount_ = 0;
    haveFrame_ = false;
    newFrame_ = false;
    clearPresence();  // fires "lost" events for anything that was present
}

bool Esp32Cam::update() {
    if (!connected_) {
        // Camera absent: no reads, just an occasional probe.
        newFrame_ = false;
        lastReadOk_ = false;
        if (millis() - lastProbeMs_ < RECHECK_MS) return false;
        lastProbeMs_ = millis();
        if (!isConnected()) return false;
        connected_ = true;
        failCount_ = 0;
    }

    bool ok;
    if (mode_ == MODE_COLOR_ID) {
        ok = readColorIds();
    } else {
        ok = readDetections();
        if (ok && readColors_) readColorBlobs();
    }
    if (ok) failCount_ = 0;
    else if (++failCount_ >= MAX_FAILS) markLost();
    return ok;
}

// ---------------------------------------------------------------------------
// Arena color blobs
// ---------------------------------------------------------------------------

bool Esp32Cam::readColorBlobs() {
    uint8_t buf[FRAME_LEN];
    const bool ok = readRegisters(REG_COLORS, buf, FRAME_LEN) == FRAME_LEN;
    const uint32_t now = millis();
    if (ok && buf[0] != colorFrameId_) {
        colorFrameId_ = buf[0];
        lastColorFrameMs_ = now;
        const uint8_t n = buf[1] < MAX_DETECTIONS ? buf[1] : MAX_DETECTIONS;
        colorCount_ = 0;
        for (uint8_t i = 0; i < n; ++i) {
            const uint8_t* p = buf + HEADER_LEN + i * DET_LEN;
            if (p[0] == COLOR_NONE || p[0] >= COLOR_COUNT) continue;
            colors_[colorCount_++] = {p[0], p[1], p[2], p[3], p[4], p[5]};
        }
    } else if (now - lastColorFrameMs_ > STALE_MS) {
        colorCount_ = 0;  // no fresh color frames: don't steer on old blobs
    }
    return ok;
}

const Detection* Esp32Cam::findColor(uint8_t colorId) const {
    for (uint8_t i = 0; i < colorCount_; ++i)
        if (colors_[i].cls == colorId) return &colors_[i];
    return nullptr;
}

const __FlashStringHelper* Esp32Cam::colorName(uint8_t colorId) {
    switch (colorId) {
        case COLOR_PURPLE: return F("purple");
        case COLOR_BLUE:   return F("blue");
        case COLOR_GREEN:  return F("green");
        case COLOR_YELLOW: return F("yellow");
        case COLOR_ORANGE: return F("orange");
        case COLOR_PINK:   return F("pink");
        default:           return F("none");
    }
}

// ---------------------------------------------------------------------------
// Object detection
// ---------------------------------------------------------------------------

bool Esp32Cam::readDetections() {
    uint8_t buf[FRAME_LEN];
    newFrame_ = false;
    lastReadOk_ = readRegisters(REG_DETECTIONS, buf, FRAME_LEN) == FRAME_LEN;
    const uint32_t now = millis();

    if (lastReadOk_ && (!haveFrame_ || buf[0] != frameId_)) {
        haveFrame_ = true;
        newFrame_ = true;
        frameId_ = buf[0];
        lastFrameMs_ = now;

        const uint8_t n = buf[1] < MAX_DETECTIONS ? buf[1] : MAX_DETECTIONS;
        count_ = 0;
        for (uint8_t i = 0; i < n; ++i) {
            const uint8_t* p = buf + HEADER_LEN + i * DET_LEN;
            Detection d = {p[0], p[1], p[2], p[3], p[4], p[5]};
            if (d.cls == OBJ_NONE || d.cls >= OBJ_CLASS_COUNT) continue;
            if (d.confidence < minConfidence_) continue;
            dets_[count_++] = d;
        }
        updatePresence();
    } else if (haveFrame_ && now - lastFrameMs_ > STALE_MS) {
        // Camera stopped producing frames (or the bus failed): forget everything.
        count_ = 0;
        clearPresence();
    }
    return lastReadOk_;
}

const Detection* Esp32Cam::find(ObjectClass cls) const {
    const Detection* best = nullptr;
    uint16_t bestArea = 0;
    for (uint8_t i = 0; i < count_; ++i) {
        if (dets_[i].cls != cls) continue;
        const uint16_t area = (uint16_t)dets_[i].w * dets_[i].h;
        if (!best || area > bestArea) {
            best = &dets_[i];
            bestArea = area;
        }
    }
    return best;
}

void Esp32Cam::updatePresence() {
    for (uint8_t c = 1; c < OBJ_CLASS_COUNT; ++c) {
        const ObjectClass cls = (ObjectClass)c;
        const Detection* d = find(cls);
        if (d) {
            lastSeen_[c] = *d;
            misses_[c] = 0;
            if (hits_[c] < 255) ++hits_[c];
            if (!present_[c] && hits_[c] >= CONFIRM_FRAMES) {
                present_[c] = true;
                fire(cls, true, *d);
            }
        } else {
            hits_[c] = 0;
            if (misses_[c] < 255) ++misses_[c];
            if (present_[c] && misses_[c] >= LOSE_FRAMES) {
                present_[c] = false;
                fire(cls, false, lastSeen_[c]);
            }
        }
    }
}

void Esp32Cam::clearPresence() {
    for (uint8_t c = 1; c < OBJ_CLASS_COUNT; ++c) {
        hits_[c] = 0;
        misses_[c] = 0;
        if (present_[c]) {
            present_[c] = false;
            fire((ObjectClass)c, false, lastSeen_[c]);
        }
    }
}

void Esp32Cam::fire(ObjectClass cls, bool appeared, const Detection& det) {
    if (callback_) callback_(cls, appeared, det);
}

const __FlashStringHelper* Esp32Cam::className(ObjectClass cls) {
    switch (cls) {
        case OBJ_MINIAUTO: return F("miniAuto");
        case OBJ_PAYLOAD:  return F("payload");
        default:           return F("none");
    }
}

// ---------------------------------------------------------------------------
// Stock color recognition
// ---------------------------------------------------------------------------

bool Esp32Cam::readColorIds() {
    uint8_t buf[COLOR_ID_LEN];
    lastReadOk_ = readRegisters(REG_COLOR_ID, buf, COLOR_ID_LEN) == COLOR_ID_LEN;
    if (lastReadOk_) {
        for (uint8_t i = 0; i < NUM_COLORS; ++i) colorIds_[i] = buf[i];
    }
    return lastReadOk_;
}
