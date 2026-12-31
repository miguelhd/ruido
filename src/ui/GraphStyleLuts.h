#pragma once

#include "core/DspMath.h"
#include "ui/MonoCanvas.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace ruido {

// Compile-time natural log for any x > 0 (extends cxLnUnit to x > 1 for constexpr LUT baking).
constexpr float cxLnPos(float x) noexcept {
    if (x <= 1.0e-12f) {
        return -27.631021f;
    }
    float m = x;
    int p2 = 0;
    while (m < 0.5f && p2 > -30) {
        m *= 2.0f;
        --p2;
    }
    while (m > 1.0f && p2 < 30) {
        m *= 0.5f;
        ++p2;
    }
    const float y = (m - 1.0f) / (m + 1.0f);
    const float y2 = y * y;
    const float series =
        2.0f * y *
        (1.0f +
         y2 * ((1.0f / 3.0f) + y2 * ((1.0f / 5.0f) + y2 * ((1.0f / 7.0f) + y2 * (1.0f / 9.0f)))));
    return series + static_cast<float>(p2) * 0.69314718f;
}

inline constexpr float kFillDecayLutMaxU = 6.375f;
inline constexpr float kFillDecayLutScale = 255.0f / kFillDecayLutMaxU; // 40.0f

// Zero-SRAM XIP Flash LUT for `fastExpNeg(u^gamma)` across `u = dist * rate in [0, 6.375]`.
// Eliminates 2x Newton-Raphson `fastInvSqrt` + polynomial division on every shaded pixel.
constexpr std::array<uint16_t, 256> makeGraphFillDecayLut(float gamma) noexcept {
    std::array<uint16_t, 256> lut{};
    lut[0] = 4096u;
    for (size_t i = 1u; i < 256u; ++i) {
        const float u = static_cast<float>(i) * (1.0f / kFillDecayLutScale);
        const float uPow = cxExp(gamma * cxLnPos(u));
        const float val = fastExpNeg(uPow);
        lut[i] = static_cast<uint16_t>(clampf(val * 4096.0f + 0.5f, 0.0f, 4096.0f));
    }
    return lut;
}

inline constexpr float kDriveFlareLutSpanY = 44.1f;           // kKneeY (80.1) - kColYTop (36.0)
inline constexpr float kDriveFlareLutScale = 179.0f / 44.75f; // exact 4.0f (0.25 px step)

// Zero-SRAM XIP Flash LUT for `maxFlare * (dy / 44.1)^exponent` across `dy in [0, 44.75] px`.
// Eliminates ~8,000 runtime `fastExp2(fastLog2(...))` calls per frame in >70% LEVEL overdrive.
constexpr std::array<uint16_t, 180> makeDriveConeFlareLut(float maxFlarePx,
                                                          float exponent) noexcept {
    std::array<uint16_t, 180> lut{};
    lut[0] = 0u;
    for (size_t i = 1u; i < 180u; ++i) {
        const float dy = static_cast<float>(i) * (1.0f / kDriveFlareLutScale);
        const float vNorm = clampf(dy * (1.0f / kDriveFlareLutSpanY), 1.0e-4f, 1.0f);
        const float flare = maxFlarePx * cxExp(exponent * cxLnPos(vNorm));
        lut[i] = static_cast<uint16_t>(clampf(flare * 512.0f + 0.5f, 0.0f, 65535.0f));
    }
    return lut;
}

inline constexpr float kPanBellLutMaxT = 18.25f; // (1 + 18.2305)^-1.5 == 0.012 toe cutoff
inline constexpr float kPanBellLutScale = 255.0f / kPanBellLutMaxT;

// Zero-SRAM XIP Flash LUT for Cauchy-Lorentzian stereo bell `((1 + t)^-1.5 - 0.012) / 0.988`.
// Eliminates ~75,000 `fastInvSqrt` evaluations per frame across EDIT PAN's 4-row hardware slices.
constexpr std::array<uint16_t, 256> makePanBellLut() noexcept {
    std::array<uint16_t, 256> lut{};
    lut[0] = 32768u;
    for (size_t i = 1u; i < 256u; ++i) {
        const float t = static_cast<float>(i) * (1.0f / kPanBellLutScale);
        const float rawBell = cxExp(-1.5f * cxLnPos(1.0f + t));
        const float bell = (rawBell > 0.012f) ? ((rawBell - 0.012f) * (1.0f / 0.988f)) : 0.0f;
        lut[i] = static_cast<uint16_t>(clampf(bell * 32768.0f + 0.5f, 0.0f, 32768.0f));
    }
    return lut;
}

inline constexpr std::array<uint16_t, 256> kPanBellLut = makePanBellLut();

} // namespace ruido
