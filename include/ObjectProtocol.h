#pragma once
// Object-detection protocol between the ESP32-S3 vision module and the UNO.
//
// Plain C++ (no Arduino headers) so the ESP32 firmware can include this same
// file and the two sides can't drift apart.
//
// The stock Hiwonder firmware does NOT provide this. It needs custom ESP32
// firmware running an object-detection model trained on the classes below.
//
// ---------------------------------------------------------------------------
// Transport: ESP32 is an I2C slave at 0x53. The UNO writes the register byte
// REG_DETECTIONS, then reads FRAME_LEN bytes:
//
//   byte 0      frame id    incremented by the ESP32 after every inference;
//                           the UNO uses it to tell new results from repeats
//   byte 1      count       number of valid detections (0..MAX_DETECTIONS)
//   then MAX_DETECTIONS records of DET_LEN bytes each (unused ones are 0):
//     +0 class        ObjectClass
//     +1 confidence   0..100 %
//     +2 cx           box centre x, 0..255 across the image (128 = centre)
//     +3 cy           box centre y, 0..255 top to bottom
//     +4 w            box width,  0..255 = fraction of image width
//     +5 h            box height, 0..255 = fraction of image height
//
// Coordinates are normalised to 0..255 so the protocol doesn't depend on the
// camera resolution. The ESP32 should send the highest-confidence
// detections first and keep the frame contents consistent (double-buffer it).
// ---------------------------------------------------------------------------

#include <stdint.h>

namespace ObjProto {

constexpr uint8_t REG_DETECTIONS = 0xE0;  // chosen clear of stock regs (e.g. 0xC5)
constexpr uint8_t MAX_DETECTIONS = 4;
constexpr uint8_t HEADER_LEN = 2;
constexpr uint8_t DET_LEN = 6;
constexpr uint8_t FRAME_LEN = HEADER_LEN + MAX_DETECTIONS * DET_LEN;  // 26 (< 32-byte Wire buffer)
constexpr uint8_t IMAGE_CENTER = 128;

// Predefined objects. Add new classes before OBJ_CLASS_COUNT and keep the
// numbering identical in the ESP32 model's label map.
enum ObjectClass : uint8_t {
    OBJ_NONE = 0,
    OBJ_MINIAUTO = 1,  // another miniAuto robot
    OBJ_PAYLOAD = 2,   // grey metal block to pick up with the electromagnet
    OBJ_CLASS_COUNT
};

struct Detection {
    uint8_t cls;
    uint8_t confidence;
    uint8_t cx, cy, w, h;
};

static_assert(sizeof(Detection) == DET_LEN, "Detection must match the wire format");

// ---------------------------------------------------------------------------
// Color recognition (runs alongside object detection on the same frames).
//
// REG_COLORS: same 26-byte layout as REG_DETECTIONS, with its own frame id.
// Each record is the largest blob of one color, biggest blob first:
//     +0 color        ColorId
//     +1 coverage     % of the image the blob covers (1..100)
//     +2..+5          cx, cy, w, h of the blob's bounding box (0..255, as above)
//
// REG_COLOR_ID (0xC5, 7 bytes): byte i (0..5) is ColorId i+1 if that color is
// seen anywhere, 0xFF if not. Byte 6 is 0xFF. (Same register and length as the
// stock Hiwonder firmware, but these six arena colors, not the stock five.)
//
// The colors are the six arena delivery zones, numbered clockwise from the
// top of the arena diagram: purple, light blue, green, yellow, orange, pink.
// ---------------------------------------------------------------------------
constexpr uint8_t REG_COLORS = 0xE1;
constexpr uint8_t REG_COLOR_ID = 0xC5;
constexpr uint8_t COLOR_ID_LEN = 7;
constexpr uint8_t COLOR_NOT_SEEN = 0xFF;

enum ColorId : uint8_t {
    COLOR_NONE = 0,
    COLOR_PURPLE = 1,
    COLOR_BLUE = 2,    // light blue / cyan
    COLOR_GREEN = 3,   // light green
    COLOR_YELLOW = 4,
    COLOR_ORANGE = 5,  // red-orange
    COLOR_PINK = 6,    // magenta-pink
    COLOR_COUNT
};

}  // namespace ObjProto
