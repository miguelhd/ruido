#pragma once

#include "core/DspMath.h"
#include "core/LfoMath.h"
#include "ui/MonoCanvas.h"

#include <array>
#include <cstdint>

namespace ruido::arp_die {

struct DiePose {
    float pitchTurns, yawTurns, rollTurns;
};
struct Vec3 {
    float x, y, z;
};
struct Mat3 {
    float m00, m01, m02, m10, m11, m12, m20, m21, m22;
};
struct ProjectedCorner {
    float sx, sy;
};
struct DieEdge {
    uint8_t a, b, faceA, faceB;
};

inline constexpr float kTumbleDurationSec = 0.52f;
inline constexpr float kCenterX = 120.0f;
inline constexpr float kCenterY = 105.0f;
inline constexpr float kPerspScale = 272.0f;
inline constexpr float kCamDist = 4.2f;
inline constexpr float kFrontFaceNzThresh = 0.794654f / kCamDist; // ~0.1892f (inradius/dist)

constexpr std::array<uint16_t, 64> makeSmokeLut() noexcept {
    std::array<uint16_t, 64> lut{};
    for (size_t i = 0u; i < 64u; ++i) {
        const float d2 = static_cast<float>(i) * 0.25f; // [0 .. 15.75] px^2
        lut[i] = static_cast<uint16_t>(256.0f * cxExp(-0.22f * d2) + 0.5f);
    }
    return lut;
}

inline constexpr std::array<uint16_t, 64> kSmokeLut = makeSmokeLut();

constexpr std::array<uint16_t, 111> makeAuraXLut() noexcept {
    std::array<uint16_t, 111> lut{};
    for (size_t d = 0u; d <= 110u; ++d) {
        const float df = static_cast<float>(d);
        const float edgeRem = 110.0f - df;
        const float u = (edgeRem < 24.0f) ? (edgeRem * (1.0f / 24.0f)) : 1.0f;
        const float xEnv = (u > 0.0f) ? (u * u * (3.0f - 2.0f * u)) : 0.0f;
        const float w = cxExp(-(df * df) * (1.0f / 4200.0f)) * xEnv;
        lut[d] = static_cast<uint16_t>(256.0f * w + 0.5f);
    }
    return lut;
}

inline constexpr std::array<uint16_t, 111> kAuraXLut = makeAuraXLut();

// 6 distinct oblique resting poses for the Platonic D20 (turns = deg / 360)
inline constexpr std::array<DiePose, 6> kPoses{{
    {-14.0f / 360.0f, -21.0f / 360.0f, 0.0f / 360.0f},
    {22.0f / 360.0f, 154.0f / 360.0f, 8.0f / 360.0f},
    {-46.0f / 360.0f, 38.0f / 360.0f, -6.0f / 360.0f},
    {34.0f / 360.0f, -132.0f / 360.0f, 7.0f / 360.0f},
    {-24.0f / 360.0f, 116.0f / 360.0f, -5.0f / 360.0f},
    {52.0f / 360.0f, -58.0f / 360.0f, 6.0f / 360.0f},
}};

inline constexpr std::array<Vec3, 12> kVertices{{
    {0.000000f, -0.525731f, 0.850651f},
    {0.000000f, 0.525731f, 0.850651f},
    {0.000000f, -0.525731f, -0.850651f},
    {0.000000f, 0.525731f, -0.850651f},
    {-0.525731f, 0.850651f, 0.000000f},
    {0.525731f, 0.850651f, 0.000000f},
    {-0.525731f, -0.850651f, 0.000000f},
    {0.525731f, -0.850651f, 0.000000f},
    {0.850651f, 0.000000f, -0.525731f},
    {0.850651f, 0.000000f, 0.525731f},
    {-0.850651f, 0.000000f, -0.525731f},
    {-0.850651f, 0.000000f, 0.525731f},
}};

inline constexpr std::array<Vec3, 20> kFaceNormals{{
    {0.356822f, 0.000000f, 0.934172f},   {-0.356822f, 0.000000f, 0.934172f},
    {0.000000f, -0.934172f, 0.356822f},  {-0.577350f, -0.577350f, 0.577350f},
    {0.577350f, -0.577350f, 0.577350f},  {0.000000f, 0.934172f, 0.356822f},
    {-0.577350f, 0.577350f, 0.577350f},  {0.577350f, 0.577350f, 0.577350f},
    {0.356822f, 0.000000f, -0.934172f},  {-0.356822f, 0.000000f, -0.934172f},
    {0.000000f, -0.934172f, -0.356822f}, {-0.577350f, -0.577350f, -0.577350f},
    {0.577350f, -0.577350f, -0.577350f}, {0.000000f, 0.934172f, -0.356822f},
    {-0.577350f, 0.577350f, -0.577350f}, {0.577350f, 0.577350f, -0.577350f},
    {-0.934172f, 0.356822f, 0.000000f},  {0.934172f, 0.356822f, 0.000000f},
    {-0.934172f, -0.356822f, 0.000000f}, {0.934172f, -0.356822f, 0.000000f},
}};

inline constexpr std::array<std::array<uint8_t, 3>, 20> kFaces{{
    {0u, 1u, 9u}, {0u, 1u, 11u},  {0u, 6u, 7u}, {0u, 6u, 11u},  {0u, 7u, 9u},
    {1u, 4u, 5u}, {1u, 4u, 11u},  {1u, 5u, 9u}, {2u, 3u, 8u},   {2u, 3u, 10u},
    {2u, 6u, 7u}, {2u, 6u, 10u},  {2u, 7u, 8u}, {3u, 4u, 5u},   {3u, 4u, 10u},
    {3u, 5u, 8u}, {4u, 10u, 11u}, {5u, 8u, 9u}, {6u, 10u, 11u}, {7u, 8u, 9u},
}};

inline constexpr std::array<DieEdge, 30> kEdges{{
    {0u, 1u, 0u, 1u},    {0u, 6u, 2u, 3u},     {0u, 7u, 2u, 4u},   {0u, 9u, 0u, 4u},
    {0u, 11u, 1u, 3u},   {1u, 4u, 5u, 6u},     {1u, 5u, 5u, 7u},   {1u, 9u, 0u, 7u},
    {1u, 11u, 1u, 6u},   {2u, 3u, 8u, 9u},     {2u, 6u, 10u, 11u}, {2u, 7u, 10u, 12u},
    {2u, 8u, 8u, 12u},   {2u, 10u, 9u, 11u},   {3u, 4u, 13u, 14u}, {3u, 5u, 13u, 15u},
    {3u, 8u, 8u, 15u},   {3u, 10u, 9u, 14u},   {4u, 5u, 5u, 13u},  {4u, 10u, 14u, 16u},
    {4u, 11u, 6u, 16u},  {5u, 8u, 15u, 17u},   {5u, 9u, 7u, 17u},  {6u, 7u, 2u, 10u},
    {6u, 10u, 11u, 18u}, {6u, 11u, 3u, 18u},   {7u, 8u, 12u, 19u}, {7u, 9u, 4u, 19u},
    {8u, 9u, 17u, 19u},  {10u, 11u, 16u, 18u},
}};

inline float easeOutQuad(float t) noexcept {
    const float u = 1.0f - clampf(t, 0.0f, 1.0f);
    return 1.0f - u * u;
}

inline float rollArcOffset(float tParam, float startYaw, float tgtYaw) noexcept {
    if (tParam <= 0.0f || tParam >= 1.0f) {
        return 0.0f;
    }
    const float spinSign = (tgtYaw < startYaw) ? -1.0f : 1.0f;
    return spinSign * 0.08f * 4.0f * tParam * (1.0f - tParam);
}

inline float wrapSignedTurns(float turns) noexcept {
    return wrapLfoPhase01(turns + 0.5f) - 0.5f;
}

inline Mat3 makeEulerMat3(float pitchTurns, float yawTurns, float rollTurns) noexcept {
    const float p01 = wrapLfoPhase01(pitchTurns);
    const float y01 = wrapLfoPhase01(yawTurns);
    const float r01 = wrapLfoPhase01(rollTurns);
    const float sp = evalAnalogSine(p01);
    const float cp = evalAnalogSine(wrapLfoPhase01(p01 + 0.25f));
    const float sy = evalAnalogSine(y01);
    const float cy = evalAnalogSine(wrapLfoPhase01(y01 + 0.25f));
    const float sr = evalAnalogSine(r01);
    const float cr = evalAnalogSine(wrapLfoPhase01(r01 + 0.25f));
    return Mat3{
        cr * cy - sr * sp * sy,
        -sr * cp,
        cr * sy + sr * sp * cy,
        sr * cy + cr * sp * sy,
        cr * cp,
        sr * sy - cr * sp * cy,
        -cp * sy,
        sp,
        cp * cy,
    };
}

inline Vec3 mulMat3(const Mat3& m, const Vec3& v) noexcept {
    return Vec3{
        m.m00 * v.x + m.m01 * v.y + m.m02 * v.z,
        m.m10 * v.x + m.m11 * v.y + m.m12 * v.z,
        m.m20 * v.x + m.m21 * v.y + m.m22 * v.z,
    };
}

inline ProjectedCorner projectPoint(const Vec3& v) noexcept {
    const float denom = kCamDist - v.z;
    const float invZ = (denom > 0.5f) ? (1.0f / denom) : 2.0f;
    return ProjectedCorner{kCenterX + v.x * kPerspScale * invZ,
                           kCenterY + v.y * kPerspScale * invZ};
}

inline int ceilPosInt(float v) noexcept {
    if (v <= 0.0f) {
        return 0;
    }
    const int i = static_cast<int>(v);
    return (v > static_cast<float>(i)) ? (i + 1) : i;
}

inline void drawAmbientSmokeAura(const MonoStripCanvas& canvas, float pulse01,
                                 void (*coProcYield)() noexcept = nullptr) noexcept {
    const float masterScale = static_cast<float>(canvas.masterAlpha8) * (1.0f / 255.0f);
    const float peakAlpha = (24.0f + 6.0f * pulse01) * masterScale;
    if (peakAlpha < 0.4f) {
        return;
    }
    const int pyS = (canvas.y0 > 24) ? canvas.y0 : 24;
    const int pyE = (canvas.y1 - 1 < 183) ? (canvas.y1 - 1) : 183;
    for (int py = pyS; py <= pyE; ++py) {
        const float pyF = static_cast<float>(py);
        const float dy = pyF - (kCenterY + 2.0f);
        const float yEnv = smoothstep01((pyF - 24.0f) * (1.0f / 18.0f)) *
                           smoothstep01((183.0f - pyF) * (1.0f / 18.0f));
        if (yEnv <= 0.01f) {
            continue;
        }
        const float rowWeight = peakAlpha * yEnv * fastExpNeg((dy * dy) * (1.0f / 4200.0f));
        const uint32_t rowBaseQ8 = static_cast<uint32_t>(rowWeight * 256.0f + 0.5f);
        if (rowBaseQ8 < 128u) {
            continue;
        }
        uint8_t* row = canvas.lum + static_cast<size_t>(py - canvas.y0) * kDisplayWidth;
        const uint32_t aCenter = (rowBaseQ8 * kAuraXLut[0] + 32768u) >> 16u;
        if (aCenter > 0u) {
            row[120] =
                blendLum8(row[120], 240u, static_cast<uint8_t>((aCenter > 220u) ? 220u : aCenter));
        }
        for (size_t d = 1u; d <= 110u; ++d) {
            const uint32_t a = (rowBaseQ8 * kAuraXLut[d] + 32768u) >> 16u;
            if (a == 0u) {
                break;
            }
            const auto a8 = static_cast<uint8_t>((a > 220u) ? 220u : a);
            row[120u - d] = blendLum8(row[120u - d], 240u, a8);
            row[120u + d] = blendLum8(row[120u + d], 240u, a8);
        }
        if (coProcYield != nullptr && ((py - pyS) & 1) == 1) {
            coProcYield();
        }
    }
}

inline void softUnionLinear(uint16_t& cell, uint32_t add) noexcept {
    if (add == 0u) {
        return;
    }
    const uint32_t oldE = cell;
    const uint32_t hi = (oldE > add) ? oldE : add;
    const uint32_t lo = (oldE < add) ? oldE : add;
    const uint32_t next = hi + ((lo * 22u) >> 8u);
    cell = static_cast<uint16_t>((next > 4095u) ? 4095u : next);
}

inline void splatPhotonSample(uint16_t& cell, float d2, uint32_t energyQ8, uint32_t smokeQ8,
                              bool hasSmoke) noexcept {
    uint32_t add = 0u;
    if (d2 < 3.95f) {
        add += (static_cast<uint32_t>(kGaussLut[static_cast<size_t>(d2 * 16.0f)]) * energyQ8) >> 8u;
    }
    if (hasSmoke) {
        add += (static_cast<uint32_t>(kSmokeLut[static_cast<size_t>(d2 * 4.0f)]) * smokeQ8) >> 8u;
    }
    softUnionLinear(cell, add);
}

inline void shadeFrontFacet(const MonoStripCanvas& canvas, float x0, float y0, float x1, float y1,
                            float x2, float y2, float baseAlpha) noexcept {
    const float masterScale = static_cast<float>(canvas.masterAlpha8) * (1.0f / 255.0f);
    if (baseAlpha * masterScale < 0.4f) {
        return;
    }
    auto swapV = [](float& ax, float& ay, float& bx, float& by) noexcept {
        const float tx = ax, ty = ay;
        ax = bx;
        ay = by;
        bx = tx;
        by = ty;
    };
    if (y1 < y0) {
        swapV(x0, y0, x1, y1);
    }
    if (y2 < y0) {
        swapV(x0, y0, x2, y2);
    }
    if (y2 < y1) {
        swapV(x1, y1, x2, y2);
    }
    const float spanTotal = y2 - y0;
    if (spanTotal < 0.25f) {
        return;
    }

    const int pyStart = (ceilPosInt(y0) > canvas.y0) ? ceilPosInt(y0) : canvas.y0;
    const int pyEnd = (ceilPosInt(y2) - 1 < canvas.y1 - 1) ? (ceilPosInt(y2) - 1) : (canvas.y1 - 1);
    if (pyStart > pyEnd) {
        return;
    }

    const float invTotal = 1.0f / spanTotal;
    const float spanUpper = y1 - y0;
    const float spanLower = y2 - y1;
    const float invUpper = (spanUpper > 1.0e-4f) ? (1.0f / spanUpper) : 0.0f;
    const float invLower = (spanLower > 1.0e-4f) ? (1.0f / spanLower) : 0.0f;

    for (int py = pyStart; py <= pyEnd; ++py) {
        const float pyF = static_cast<float>(py);
        float xA = x0 + clampf((pyF - y0) * invTotal, 0.0f, 1.0f) * (x2 - x0);
        float xB = xA;
        if (pyF < y1 && spanUpper > 1.0e-4f) {
            xB = x0 + clampf((pyF - y0) * invUpper, 0.0f, 1.0f) * (x1 - x0);
        } else if (spanLower > 1.0e-4f) {
            xB = x1 + clampf((pyF - y1) * invLower, 0.0f, 1.0f) * (x2 - x1);
        } else {
            xB = x1;
        }
        if (xA > xB) {
            const float tmp = xA;
            xA = xB;
            xB = tmp;
        }
        const int px0 = (ceilPosInt(xA) > 0) ? ceilPosInt(xA) : 0;
        const int maxPx = static_cast<int>(kDisplayWidth) - 1;
        const int px1 = (ceilPosInt(xB) - 1 < maxPx) ? (ceilPosInt(xB) - 1) : maxPx;
        if (px0 > px1) {
            continue;
        }

        const float vTaper =
            clampf(1.25f - 0.87f * ((pyF - 46.0f) * (1.0f / 116.0f)), 0.38f, 1.25f);
        int alpha = static_cast<int>(baseAlpha * vTaper * masterScale + 0.5f);
        if (alpha <= 0) {
            continue;
        }
        const auto alpha8 = static_cast<uint8_t>((alpha > 220) ? 220 : alpha);
        uint8_t* row = canvas.lum + static_cast<size_t>(py - canvas.y0) * kDisplayWidth;
        for (int px = px0; px <= px1; ++px) {
            row[px] = blendLum8(row[px], 240u, alpha8);
        }
    }
}

inline void splatPhotonEdge(int y0, int y1, uint16_t* linScratch, float ax, float ay, float bx,
                            float by, float energy, float smokeWeight) noexcept {
    if (energy <= 0.5f) {
        return;
    }
    const float dxRaw = bx - ax;
    const float dyRaw = by - ay;
    const float len2Raw = dxRaw * dxRaw + dyRaw * dyRaw;
    if (len2Raw > 36.0f) {
        const float invLen = fastInvSqrt(len2Raw);
        constexpr float kCornerInset = 1.4f;
        ax += dxRaw * invLen * kCornerInset;
        ay += dyRaw * invLen * kCornerInset;
        bx -= dxRaw * invLen * kCornerInset;
        by -= dyRaw * invLen * kCornerInset;
    }

    const bool hasSmoke = (smokeWeight > 0.02f);
    const float pad = hasSmoke ? 4.0f : 2.0f;
    const float maxD2 = hasSmoke ? 15.9f : 3.95f;
    const float minYf = (ay < by ? ay : by) - pad;
    const float maxYf = (ay > by ? ay : by) + pad;
    if (maxYf < static_cast<float>(y0) || minYf >= static_cast<float>(y1)) {
        return;
    }
    const int py0 = (static_cast<int>(minYf) < y0) ? y0 : static_cast<int>(minYf);
    const int py1 =
        (static_cast<int>(maxYf + 0.999f) > y1 - 1) ? (y1 - 1) : static_cast<int>(maxYf + 0.999f);
    if (py0 > py1) {
        return;
    }

    const float dx = bx - ax;
    const float dy = by - ay;
    const float len2 = dx * dx + dy * dy;
    const float invLen2 = (len2 > 1.0e-4f) ? (1.0f / len2) : 0.0f;
    const float xMinAll = (ax < bx ? ax : bx) - pad;
    const float xMaxAll = (ax > bx ? ax : bx) + pad;
    const uint32_t energyQ8 = static_cast<uint32_t>(energy + 0.5f);
    const uint32_t smokeQ8 = hasSmoke ? static_cast<uint32_t>(energy * smokeWeight + 0.5f) : 0u;
    const int maxPx = static_cast<int>(kDisplayWidth) - 1;

    for (int py = py0; py <= py1; ++py) {
        const float pyF = static_cast<float>(py);
        float rowXMin = xMinAll;
        float rowXMax = xMaxAll;
        if (absf(dy) > 0.5f) {
            const float invDy = 1.0f / dy;
            const float xa = ax + clampf((pyF - pad - ay) * invDy, 0.0f, 1.0f) * dx;
            const float xb = ax + clampf((pyF + pad - ay) * invDy, 0.0f, 1.0f) * dx;
            rowXMin = (xa < xb ? xa : xb) - pad;
            rowXMax = (xa > xb ? xa : xb) + pad;
        }
        const int px0 = (static_cast<int>(rowXMin) < 0) ? 0 : static_cast<int>(rowXMin);
        const int px1 = (static_cast<int>(rowXMax + 0.999f) > maxPx)
                            ? maxPx
                            : static_cast<int>(rowXMax + 0.999f);
        if (px0 > px1) {
            continue;
        }

        uint16_t* row = linScratch + static_cast<size_t>(py - y0) * kDisplayWidth;
        for (int px = px0; px <= px1; ++px) {
            const float pxF = static_cast<float>(px);
            const float tProj = clampf(((pxF - ax) * dx + (pyF - ay) * dy) * invLen2, 0.0f, 1.0f);
            const float cx = ax + tProj * dx;
            const float cy = ay + tProj * dy;
            const float d2 = (pxF - cx) * (pxF - cx) + (pyF - cy) * (pyF - cy);
            if (d2 < maxD2) {
                splatPhotonSample(row[px], d2, energyQ8, smokeQ8, hasSmoke);
            }
        }
    }
}

inline void splatRoundedCorner(int y0, int y1, uint16_t* linScratch, float cx, float cy,
                               float energy, float smokeWeight) noexcept {
    if (energy <= 0.5f) {
        return;
    }
    const bool hasSmoke = (smokeWeight > 0.02f);
    const float pad = hasSmoke ? 4.0f : 2.0f;
    const float maxD2 = hasSmoke ? 15.9f : 3.95f;
    const int py0 = (static_cast<int>(cy - pad) < y0) ? y0 : static_cast<int>(cy - pad);
    const int py1 = (static_cast<int>(cy + pad + 0.999f) > y1 - 1)
                        ? (y1 - 1)
                        : static_cast<int>(cy + pad + 0.999f);
    const int px0 = (static_cast<int>(cx - pad) < 0) ? 0 : static_cast<int>(cx - pad);
    const int maxPx = static_cast<int>(kDisplayWidth) - 1;
    const int px1 =
        (static_cast<int>(cx + pad + 0.999f) > maxPx) ? maxPx : static_cast<int>(cx + pad + 0.999f);
    if (py0 > py1 || px0 > px1) {
        return;
    }
    const uint32_t energyQ8 = static_cast<uint32_t>(energy + 0.5f);
    const uint32_t smokeQ8 = hasSmoke ? static_cast<uint32_t>(energy * smokeWeight + 0.5f) : 0u;
    for (int py = py0; py <= py1; ++py) {
        const float dy = static_cast<float>(py) - cy;
        const float dy2 = dy * dy;
        uint16_t* row = linScratch + static_cast<size_t>(py - y0) * kDisplayWidth;
        for (int px = px0; px <= px1; ++px) {
            const float dx = static_cast<float>(px) - cx;
            const float d2 = dx * dx + dy2;
            if (d2 < maxD2) {
                splatPhotonSample(row[px], d2, energyQ8, smokeQ8, hasSmoke);
            }
        }
    }
}

} // namespace ruido::arp_die
