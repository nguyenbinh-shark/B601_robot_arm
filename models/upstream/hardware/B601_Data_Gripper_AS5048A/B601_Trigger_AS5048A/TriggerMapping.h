#pragma once

#include <cmath>
#include <cstdint>

namespace b601 {
constexpr uint16_t kAngleMask = 0x3fff;
constexpr uint16_t kErrorFlag = 0x4000;
constexpr int kHalfTurn = 8192;
constexpr int kFullTurn = 16384;

inline bool evenParity(uint16_t frame) {
    frame ^= frame >> 8;
    frame ^= frame >> 4;
    frame ^= frame >> 2;
    frame ^= frame >> 1;
    return (frame & 1u) == 0;
}

inline uint16_t readCommand(uint16_t registerAddress) {
    const uint16_t command = kErrorFlag | (registerAddress & kAngleMask);
    return evenParity(command) ? command : (command | 0x8000u);
}

inline bool validResponse(uint16_t frame) {
    return evenParity(frame) && !(frame & kErrorFlag);
}

inline bool healthyField(uint16_t diagnostic) {
    // OCF is set when startup compensation has finished. COF, COMP LOW
    // and COMP HIGH must all be clear (AS5048A register 0x3FFD, bits 8 to 11).
    return (diagnostic & 0x0f00) == 0x0100;
}

inline int wrappedDelta(uint16_t angle, uint16_t reference) {
    int delta = static_cast<int>(angle) - static_cast<int>(reference);
    if (delta >= kHalfTurn) delta -= kFullTurn;
    if (delta < -kHalfTurn) delta += kFullTurn;
    return delta;
}

inline bool triggerFraction(uint16_t angle, uint16_t released, uint16_t pressed, float& fraction) {
    const int span = wrappedDelta(pressed, released);
    if (!span || span == -kHalfTurn) return false;
    const float ratio = static_cast<float>(wrappedDelta(angle, released)) / span;
    fraction = ratio < 0.f ? 0.f : ratio > 1.f ? 1.f : ratio;
    return true;
}

inline bool motorTarget(float fraction, float openRad, float closedRad, float& target) {
    if (!std::isfinite(openRad) || !std::isfinite(closedRad) || openRad == closedRad) return false;
    target = openRad + (closedRad - openRad) * fraction;
    return std::isfinite(target);
}
}  // namespace b601
