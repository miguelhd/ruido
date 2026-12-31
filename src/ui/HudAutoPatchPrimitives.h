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
struct Quat {
    float w, x, y, z;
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

// Scales duration with spin angle so launch speed stays at ~800 deg/s while coasting un-braked.
inline float tumbleDurationSec(float spinTurns) noexcept {
    return clampf((4.5f / 2.22f) * spinTurns, 0.96f, 1.46f);
}
inline constexpr float kCenterX = 120.0f;
inline constexpr float kCenterY = 105.0f;
inline constexpr float kPerspScale = 536.0f;
inline constexpr float kCamDist = 8.4f;
inline constexpr float kFrontFaceNzThresh = 0.794654f / kCamDist; // ~0.0946f (inradius/dist)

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

constexpr std::array<uint16_t, 160> makeAuraYLut() noexcept {
    std::array<uint16_t, 160> lut{};
    for (size_t i = 0u; i < 160u; ++i) {
        const float pyF = static_cast<float>(24u + i);
        const float dy = pyF - (kCenterY + 2.0f);
        const float yEnv = smoothstep01((pyF - 24.0f) * (1.0f / 18.0f)) *
                           smoothstep01((183.0f - pyF) * (1.0f / 18.0f));
        const float w = yEnv * cxExp(-(dy * dy) * (1.0f / 4200.0f));
        lut[i] = static_cast<uint16_t>(256.0f * w + 0.5f);
    }
    return lut;
}

inline constexpr std::array<uint16_t, 160> kAuraYLut = makeAuraYLut();

// 6 distinct face-up tabletop resting poses for the Platonic D20 (turns = deg / 360)
inline constexpr std::array<DiePose, 6> kPoses{{
    {-7.8f / 360.0f, -14.2f / 360.0f, 18.1f / 360.0f},
    {-6.9f / 360.0f, 151.1f / 360.0f, -24.1f / 360.0f},
    {15.3f / 360.0f, -81.1f / 360.0f, 34.9f / 360.0f},
    {-8.3f / 360.0f, 14.7f / 360.0f, -14.1f / 360.0f},
    {12.0f / 360.0f, 95.8f / 360.0f, 6.0f / 360.0f},
    {-5.6f / 360.0f, -167.5f / 360.0f, -36.1f / 360.0f},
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

// Exponential-cubic friction coast: matches original ~800 deg/s launch speed over 0..300 ms,
// then decays exponentially (halving speed every ~170 ms) to a C2 rest (E'(1) = E''(1) = 0).
inline float easeOutTumble(float t) noexcept {
    const float tc = clampf(t, 0.0f, 1.0f);
    const float u = 1.0f - tc;
    return 1.0f - fastExpNeg(1.5f * tc) * (u * u * u);
}

// Pure mathematical sin(2*pi*phase01) without LFO JFET saturation so sin^2 + cos^2 == 1.00000.
inline float pureSin01(float phase01) noexcept {
    float q = wrapLfoPhase01(phase01) + 0.25f;
    if (q >= 1.0f) {
        q -= 1.0f;
    }
    const float u = 1.0f - 4.0f * absf(q - 0.5f);
    const float u2 = u * u;
    return u * (1.57079633f + u2 * (-0.64596410f + u2 * (0.07953921f - 0.00437144f * u2)));
}

inline float fastAcos01(float x) noexcept {
    const float c = clampf(x, 0.0f, 1.0f);
    const float u = 1.0f - c;
    if (u <= 1.0e-7f) {
        return 0.0f;
    }
    const float root = u * fastInvSqrt(u);
    return root * (1.5707288f + c * (-0.2121144f + c * (0.0742610f - 0.0187293f * c)));
}

inline Quat mulQuat(const Quat& a, const Quat& b) noexcept {
    return Quat{
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    };
}

inline Quat normalizeQuat(const Quat& q) noexcept {
    const float n2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (n2 <= 1.0e-8f) {
        return Quat{1.0f, 0.0f, 0.0f, 0.0f};
    }
    const float inv = fastInvSqrt(n2);
    return Quat{q.w * inv, q.x * inv, q.y * inv, q.z * inv};
}

inline Quat quatFromAxisTurns(const Vec3& axis, float turns) noexcept {
    const float hp = wrapLfoPhase01(0.5f * turns);
    const float s = pureSin01(hp);
    const float c = pureSin01(hp + 0.25f);
    return Quat{c, axis.x * s, axis.y * s, axis.z * s};
}

inline Quat quatFromEuler(float pitchTurns, float yawTurns, float rollTurns) noexcept {
    const Quat qx = quatFromAxisTurns(Vec3{1.0f, 0.0f, 0.0f}, pitchTurns);
    const Quat qy = quatFromAxisTurns(Vec3{0.0f, 1.0f, 0.0f}, yawTurns);
    const Quat qz = quatFromAxisTurns(Vec3{0.0f, 0.0f, 1.0f}, rollTurns);
    return normalizeQuat(mulQuat(qz, mulQuat(qx, qy)));
}

inline Quat poseQuat(size_t idx) noexcept {
    const DiePose& p = kPoses[idx % kPoses.size()];
    return quatFromEuler(p.pitchTurns, p.yawTurns, p.rollTurns);
}

inline Mat3 quatToMat3(const Quat& raw) noexcept {
    const Quat q = normalizeQuat(raw);
    const float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    const float xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    const float wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    return Mat3{
        1.0f - 2.0f * (yy + zz), 2.0f * (xy - wz),        2.0f * (xz + wy),
        2.0f * (xy + wz),        1.0f - 2.0f * (xx + zz), 2.0f * (yz - wx),
        2.0f * (xz - wy),        2.0f * (yz + wx),        1.0f - 2.0f * (xx + yy),
    };
}

// Extracts the true constant 3D world-space rigid-body spin axis & turn count from qCur -> qTgt
// so the D20 decelerates straight along its circular orbit with zero Euler/roll axis veer.
inline void extractSpinGeodesic(const Quat& qCur, const Quat& qTgt, bool isUndo, Vec3& outAxis,
                                float& outTurns) noexcept {
    Quat dq = mulQuat(qTgt, Quat{qCur.w, -qCur.x, -qCur.y, -qCur.z});
    if (dq.w < 0.0f) {
        dq = Quat{-dq.w, -dq.x, -dq.y, -dq.z};
    }
    const float v2 = dq.x * dq.x + dq.y * dq.y + dq.z * dq.z;
    if (v2 < 1.0e-8f) {
        outAxis = Vec3{0.0f, isUndo ? -1.0f : 1.0f, 0.0f};
        outTurns = 1.0f;
        return;
    }
    const float invV = fastInvSqrt(v2);
    Vec3 axis{dq.x * invV, dq.y * invV, dq.z * invV};
    float turns = fastAcos01(dq.w) * (1.0f / kPi);
    const bool wantPosY = !isUndo;
    if ((axis.y >= 0.0f) != wantPosY) {
        axis = Vec3{-axis.x, -axis.y, -axis.z};
        turns = 1.0f - turns;
    }
    if (turns < 0.42f) {
        turns += 1.0f;
    }
    outAxis = axis;
    outTurns = turns;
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
    const uint32_t peakAlphaQ8 = static_cast<uint32_t>(peakAlpha * 256.0f + 0.5f);
    const int pyS = (canvas.y0 > 24) ? canvas.y0 : 24;
    const int pyE = (canvas.y1 - 1 < 183) ? (canvas.y1 - 1) : 183;
    for (int py = pyS; py <= pyE; ++py) {
        const uint32_t rowBaseQ8 =
            (peakAlphaQ8 * kAuraYLut[static_cast<size_t>(py - 24)] + 128u) >> 8u;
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

inline constexpr float kEdgeCoreD2Scale = 28.0f;
inline constexpr float kEdgeCoreMaxD2 = 63.0f / kEdgeCoreD2Scale; // ~2.25 px^2 (~0.76x width)
inline constexpr float kEdgeSmokeD2Scale = 6.0f;
inline constexpr float kEdgeSmokeMaxD2 = 63.0f / kEdgeSmokeD2Scale; // 10.5 px^2

inline void splatPhotonSample(uint16_t& cell, float d2, uint32_t energyQ8, uint32_t smokeQ8,
                              bool hasSmoke) noexcept {
    uint32_t add = 0u;
    if (d2 < kEdgeCoreMaxD2) {
        add += (static_cast<uint32_t>(kGaussLut[static_cast<size_t>(d2 * kEdgeCoreD2Scale)]) *
                energyQ8) >>
               8u;
    }
    if (hasSmoke && d2 < kEdgeSmokeMaxD2) {
        add += (static_cast<uint32_t>(kSmokeLut[static_cast<size_t>(d2 * kEdgeSmokeD2Scale)]) *
                smokeQ8) >>
               8u;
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
    const bool hasSmoke = (smokeWeight > 0.02f);
    const float pad = hasSmoke ? 3.3f : 1.6f;
    // Reject edges outside this 4-row slice BEFORE running `fastInvSqrt` corner inset!
    const float rawMinY = (ay < by ? ay : by) - pad;
    const float rawMaxY = (ay > by ? ay : by) + pad;
    if (rawMaxY < static_cast<float>(y0) || rawMinY >= static_cast<float>(y1)) {
        return;
    }

    const float dxRaw = bx - ax;
    const float dyRaw = by - ay;
    const float len2Raw = dxRaw * dxRaw + dyRaw * dyRaw;
    if (len2Raw > 25.0f) {
        const float invLen = fastInvSqrt(len2Raw);
        constexpr float kCornerInset = 1.05f;
        ax += dxRaw * invLen * kCornerInset;
        ay += dyRaw * invLen * kCornerInset;
        bx -= dxRaw * invLen * kCornerInset;
        by -= dyRaw * invLen * kCornerInset;
    }

    const float maxD2 = hasSmoke ? kEdgeSmokeMaxD2 : kEdgeCoreMaxD2;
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
    const float pad = hasSmoke ? 3.3f : 1.6f;
    const float maxD2 = hasSmoke ? kEdgeSmokeMaxD2 : kEdgeCoreMaxD2;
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
