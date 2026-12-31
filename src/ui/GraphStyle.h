#pragma once

#include "core/DspMath.h"
#include "core/HudEnvelope.h"
#include "ui/GraphStyleLuts.h"
#include "ui/MonoCanvas.h"

#include <cstddef>
#include <cstdint>

namespace ruido {

using CoProcYieldFn = void (*)() noexcept;

RUIDO_ALWAYS_INLINE void yieldCoProcEvery(CoProcYieldFn fn, size_t idx, size_t mask) noexcept {
    if (fn != nullptr && (idx & mask) == 0u) {
        fn();
    }
}

// Canonical full-screen graph viewport & optical reference styling (shared across FILTER, PAN,
// LEVEL, DUTY, DRIFT, and LFO so baseline position, opacity, and guide filaments never drift).
inline constexpr float kGraphTopY = 26.0f;
inline constexpr float kGraphBaselineY = 183.0f;
inline constexpr float kGraphBaselinePeakLum = 50.0f;
inline constexpr float kGraphBaselineHalfSigma = 0.50f;
inline constexpr float kGraphBipolarZeroLum = 38.0f;
inline constexpr float kGraphRefLinePeakLum = 22.0f;
inline constexpr float kGraphRefLineHalfSigma = 0.48f;
inline constexpr float kGraphGuideSlitLum = 22.0f;
inline constexpr float kGraphSeparatorLum = 35.0f;
inline constexpr float kGraphLimitTickLum = 28.0f;
inline constexpr float kGraphLimitTickFocusLum = kGraphBaselinePeakLum;
inline constexpr int kGraphStripMinY1 = 16;
inline constexpr int kGraphStripMaxY0 = 198;

// Canonical 4-oscillator photon curve spine weights (`splatPhotonSegment` /
// `splatVerticalPhotonSegment` -> `kTonemapLut`, shared across skirt-backed PAN and DUTY plus
// lane-framed DRIFT).
inline constexpr float kGraphVoiceSpineRestWeight = 0.62f;
inline constexpr float kGraphVoiceSpineDimWeight = 0.28f;
inline constexpr float kGraphVoiceSpineFocusWeight = 1.04f;
inline constexpr float kGraphVoiceMuteDimScale = 0.76f;
inline constexpr float kGraphSpineMinDwell = 0.62f;

// Canonical LEVEL vertical fader-bar & (> 70% MS-20 overdrive cap) optical tokens:
// Unbacked isolated vertical stems compensate for the absence of a 65-80 lum 2D skirt fill so
// rendered bar crests (`~130` unfocused -> `~167` focused, ~2.0 px optical bar width) match the
// perceived brightness of skirt-backed FILTER / PAN / DUTY curves and harmonize with `HudChrome`
// bottom fader tracks without clipping to #FFFFFF.
inline constexpr float kGraphLevelStemRestWeight = 1.28f;
inline constexpr float kGraphLevelStemFocusWeight = 2.05f;
inline constexpr float kGraphLevelStemHalfWidth = 0.44f;
inline constexpr float kGraphLevelStemEdgeSharpness = 2.15f;
inline constexpr float kGraphLevelStemSideRatio = 0.509f; // exp(-(1.0 - 0.44)^2 * 2.15), ~2.0 px
inline constexpr std::array<float, 3> kGraphDriveHairOverlapShare = {0.52f, 0.30f, 0.18f};
inline constexpr std::array<float, 3> kGraphDriveHairSplayShare = {0.72f, 0.42f, 0.24f};
// Canonical unified matte-veil gradient fill tokens (`lumBuf` alpha shading toward
// `kGraphFillTargetLum`, shared across FILTER, EDIT PAN, REC KEY LOOP, LFO, DUTY, EDIT LEVELS,
// and RAIL COUPLING so every filled visualization uses one cohesive material, falloff, and
// focus hierarchy).
inline constexpr uint8_t kGraphFillTargetLum = 182u;
inline constexpr float kGraphFillCrestAmp = 49.0f;
inline constexpr float kGraphFillBaseAlpha = 18.0f;
inline constexpr float kGraphFillDecayRate = 0.074f;
inline constexpr float kGraphFillGamma = 1.25f;
inline constexpr float kGraphFillPerpMix = 0.35f;
inline constexpr float kGraphFillHornBoost = 0.16f;
inline constexpr float kGraphFillFocusScale = 0.84f;
inline constexpr float kGraphFillLaneRestScale = 0.76f;
inline constexpr float kGraphFillOverlapRestScale = 0.32f;
inline constexpr float kGraphFillOverlapDimScale = 0.14f;
inline constexpr float kGraphFillBipolarNegRatio = 0.80f;
inline constexpr int kGraphFillMaxAlpha = 220;

inline constexpr float kGraphDriveConeMaxFlarePx = 3.95f;
inline constexpr float kGraphDriveConeExponent = 0.62f;
inline constexpr float kGraphDriveConeDomeArchPx = 1.20f;
inline constexpr float kGraphDriveConeBaseAlpha = kGraphFillBaseAlpha * 1.25f;
inline constexpr float kGraphDriveConeCrestAlpha = kGraphFillCrestAmp * 0.74f;
inline constexpr float kGraphDriveKneeJoinDecay = 0.55f;
inline constexpr float kGraphDriveMinWaveSpanPx = 18.0f;
inline constexpr float kGraphDriveClipCrestGain = 1.16f;

// Canonical separated-lane active-adjustment optical pearl weights (shared by LEVEL and DUTY).
inline constexpr float kGraphAdjustBeadBaseInt = 0.82f;
inline constexpr float kGraphAdjustBeadFocusInt = 0.18f;
inline constexpr float kGraphAdjustBeadMuteDim = 0.60f;
inline constexpr float kGraphAdjustBeadMinInt = 0.25f;
inline constexpr float kGraphAdjustBeadBaseRad = 1.90f;
inline constexpr float kGraphAdjustBeadFocusRad = 0.35f;

inline constexpr std::array<uint16_t, 256> kGraphFillDecayLut =
    makeGraphFillDecayLut(kGraphFillGamma);
inline constexpr std::array<uint16_t, 180> kDriveConeFlareLut =
    makeDriveConeFlareLut(kGraphDriveConeMaxFlarePx, kGraphDriveConeExponent);

RUIDO_ALWAYS_INLINE float evalGraphFillDecay(float dist,
                                             float rate = kGraphFillDecayRate) noexcept {
    const float uScaled = dist * rate * kFillDecayLutScale;
    if (uScaled <= 0.0f) {
        return 1.0f;
    }
    if (uScaled >= 255.0f) {
        return 0.0f;
    }
    const auto idx = static_cast<size_t>(uScaled);
    const float frac = uScaled - static_cast<float>(idx);
    const float a = static_cast<float>(kGraphFillDecayLut[idx]);
    const float b = static_cast<float>(kGraphFillDecayLut[idx + 1u]);
    return (a + frac * (b - a)) * (1.0f / 4096.0f);
}

RUIDO_ALWAYS_INLINE void blendGraphFillPixel(uint8_t& dst, float rawAlpha) noexcept {
    int a8 = static_cast<int>(rawAlpha + 0.5f);
    if (a8 > kGraphFillMaxAlpha) {
        a8 = kGraphFillMaxAlpha;
    }
    if (a8 > 0) {
        dst = blendLum8(dst, kGraphFillTargetLum, static_cast<uint8_t>(a8));
    }
}

inline constexpr float evalOverlappingVoiceFillScale(float hasAnyFocus01, float voiceFocus01,
                                                     float muteDim01,
                                                     float masterAlpha01) noexcept {
    const float activeW = 1.0f - kGraphVoiceMuteDimScale * clampf(muteDim01, 0.0f, 1.0f);
    const float fW = clampf(voiceFocus01, 0.0f, 1.0f);
    const float hF = clampf(hasAnyFocus01, 0.0f, 1.0f);
    const float spotScale =
        kGraphFillOverlapDimScale + (kGraphFillFocusScale - kGraphFillOverlapDimScale) * fW;
    return (kGraphFillOverlapRestScale + hF * (spotScale - kGraphFillOverlapRestScale)) * activeW *
           masterAlpha01;
}

inline constexpr float evalSeparatedLaneFillScale(float voiceFocus01, float muteDim01,
                                                  float masterAlpha01) noexcept {
    const float activeW = 1.0f - kGraphVoiceMuteDimScale * clampf(muteDim01, 0.0f, 1.0f);
    const float fW = clampf(voiceFocus01, 0.0f, 1.0f);
    return (kGraphFillLaneRestScale + (kGraphFillFocusScale - kGraphFillLaneRestScale) * fW) *
           activeW * masterAlpha01;
}

inline constexpr float evalVoiceSpinePhotonWeight(float hasAnyFocus01, float voiceFocus01,
                                                  float muteDim01, float masterAlpha01) noexcept {
    const float activeW = 1.0f - kGraphVoiceMuteDimScale * clampf(muteDim01, 0.0f, 1.0f);
    const float fW = clampf(voiceFocus01, 0.0f, 1.0f);
    const float hF = clampf(hasAnyFocus01, 0.0f, 1.0f);
    const float spotWgt =
        kGraphVoiceSpineDimWeight + (kGraphVoiceSpineFocusWeight - kGraphVoiceSpineDimWeight) * fW;
    return (kGraphVoiceSpineRestWeight + hF * (spotWgt - kGraphVoiceSpineRestWeight)) * activeW *
           masterAlpha01;
}

// Separated 4-lane photon spine hierarchy (used by DRIFT where each oscillator occupies its own
// 60 px column: unfocused active lanes hold `kGraphVoiceSpineRestWeight` without dimming, while
// the focused lane steps up to `kGraphVoiceSpineFocusWeight`).
inline constexpr float evalSeparatedLanePhotonWeight(float voiceFocus01, float muteDim01,
                                                     float masterAlpha01) noexcept {
    const float activeW = 1.0f - kGraphVoiceMuteDimScale * clampf(muteDim01, 0.0f, 1.0f);
    const float fW = clampf(voiceFocus01, 0.0f, 1.0f);
    const float laneWgt = kGraphVoiceSpineRestWeight +
                          (kGraphVoiceSpineFocusWeight - kGraphVoiceSpineRestWeight) * fW;
    return laneWgt * activeW * masterAlpha01;
}

inline constexpr float evalLevelStemPhotonWeight(float voiceFocus01, float muteDim01,
                                                 float masterAlpha01) noexcept {
    const float activeW = 1.0f - kGraphVoiceMuteDimScale * clampf(muteDim01, 0.0f, 1.0f);
    const float fW = clampf(voiceFocus01, 0.0f, 1.0f);
    const float laneWgt =
        kGraphLevelStemRestWeight + (kGraphLevelStemFocusWeight - kGraphLevelStemRestWeight) * fW;
    return laneWgt * activeW * masterAlpha01;
}

// Canonical 4-column HUD layout aligned 1-to-1 with physical KNOB 1-4 / OSC 1-4 columns
inline constexpr int kHudColStartX = 30;
inline constexpr int kHudColStrideX = 60;
inline constexpr int kHudBotLabelY = 190;
inline constexpr float kHudBotTrackY = 205.5f;
inline constexpr float kHudTrackIdleLum = 42.0f;
inline constexpr float kHudTrackDimLum = 22.0f;
inline constexpr float kHudTrackHalfSigma = 0.58f;
inline constexpr float kHudTrackFillLum = 225.0f;
inline constexpr float kHudTrackFillHalfSigma = 0.68f;
inline constexpr int kHudBotValueY = 211;
inline constexpr int kHudBotDisabledValueY = 213;
inline constexpr int kHudHomeModRowY = 230;
inline constexpr int kHudHomeFxLfoGapPx = 10;
inline constexpr int kHudHomeLfoPairGapPx = 6;

inline constexpr int hudColumnCenterX(size_t col) noexcept {
    return kHudColStartX + static_cast<int>(col) * kHudColStrideX;
}

inline constexpr float hudColumnCenterXF(size_t col) noexcept {
    return static_cast<float>(hudColumnCenterX(col));
}

// Cohesive standby visualization floor when audio output is stopped (`!masterRun`)
inline constexpr float kAudioOffVizGain = 0.36f;

inline float computeAudioVizGain(float audioRunPhase01) noexcept {
    return kAudioOffVizGain +
           (1.0f - kAudioOffVizGain) * smoothstep01(clampf(audioRunPhase01, 0.0f, 1.0f));
}

inline void stepAudioRunPhase(float& phase, bool& primed, bool masterRun, float dtSec,
                              float dtClamped) noexcept {
    if (!primed || dtSec <= 0.0f) {
        phase = masterRun ? 1.0f : 0.0f;
        primed = true;
        return;
    }
    phase = stepHudFadeLinear(phase, masterRun, dtClamped);
}

// Shared S-curve sub-view envelope clamped by master HUD opacity
inline uint8_t resolveSubViewAlpha(float linearPhase, float hudAlpha01,
                                   float& outAlpha01) noexcept {
    const float env01 = smoothstep01(clampf(linearPhase, 0.0f, 1.0f));
    outAlpha01 = (env01 < hudAlpha01) ? env01 : hudAlpha01;
    return static_cast<uint8_t>(outAlpha01 * 255.0f + 0.5f);
}

// Visualization sub-view envelope modulated by live audio run state (`vizGain01`)
inline uint8_t resolveVizSubViewAlpha(float linearPhase, float hudAlpha01, float vizGain01,
                                      float& outAlpha01) noexcept {
    const float env01 = smoothstep01(clampf(linearPhase, 0.0f, 1.0f));
    outAlpha01 = ((env01 < hudAlpha01) ? env01 : hudAlpha01) * vizGain01;
    return static_cast<uint8_t>(outAlpha01 * 255.0f + 0.5f);
}

inline uint8_t scaleAlpha8(uint8_t alpha8, float gain01) noexcept {
    return static_cast<uint8_t>(clampf(static_cast<float>(alpha8) * gain01, 0.0f, 255.0f) + 0.5f);
}

inline float maxGraphEnv5(float a, float b, float c, float d, float e) noexcept {
    float m = (a > b) ? a : b;
    if (c > m) {
        m = c;
    }
    if (d > m) {
        m = d;
    }
    return (e > m) ? e : m;
}

// Canonical edge-to-edge unipolar graph baseline (y = 183, shared by FILTER, PAN, and LEVEL)
inline void drawGraphBaseline(const MonoStripCanvas& cv) noexcept {
    cv.drawHorizontalFilament(0.0f, static_cast<float>(kDisplayWidth - 1u), kGraphBaselineY,
                              kGraphBaselinePeakLum, kGraphBaselineHalfSigma, false);
}

// Canonical edge-to-edge secondary reference horizon (e.g., FILTER 0 dB & LEVEL 70% Drive Knee)
inline void drawGraphRefHorizon(const MonoStripCanvas& cv, float yCenter) noexcept {
    cv.drawHorizontalFilament(0.0f, static_cast<float>(kDisplayWidth - 1u), yCenter,
                              kGraphRefLinePeakLum, kGraphRefLineHalfSigma, false);
}

// Canonical vertical guide hairline stopping 1 px above kGraphBaselineY so baseline opacity stays
// 100% uniform across all 240 columns
inline void drawGraphGuideSlit(const MonoStripCanvas& cv, float xCenter, float yTop) noexcept {
    cv.drawVerticalSlit(xCenter, yTop, kGraphBaselineY - 1.0f, kGraphGuideSlitLum);
}

// Canonical 3 vertical oscillator-lane separators (x = 60, 120, 180) using mid-tier structural
// divider brightness (`kGraphSeparatorLum = 35.0f` — softer than baseline 50, visible when stopped)
inline void drawGraphColumnSeparators(const MonoStripCanvas& cv, float yTop, float yBot) noexcept {
    for (size_t s = 1u; s < 4u; ++s) {
        const float sepX = static_cast<float>(kHudColStartX) +
                           (static_cast<float>(s) - 0.5f) * static_cast<float>(kHudColStrideX);
        cv.drawVerticalSlit(sepX, yTop, yBot, kGraphSeparatorLum);
    }
}

// Shared 4x-subsampled directional vertical-decay skirt shader for unipolar full-screen curves
// (used by MS-20 FILTER passbands, Cauchy-Lorentzian PAN soundstage bells, and REC KEY LOOP).
inline void shadeUnipolarGraphColumn(size_t colX, float yA, float yB, float zeroRefY,
                                     float colScale, int y0, int y1, uint8_t* lumBuf) noexcept {
    if (colScale <= 0.004f) {
        return;
    }
    const float yTopSeg = (yA < yB) ? yA : yB;
    if (kGraphBaselineY - yTopSeg <= 0.25f) {
        return;
    }
    int pyStart = static_cast<int>(yTopSeg - 0.5f);
    if (pyStart < static_cast<int>(kGraphTopY)) {
        pyStart = static_cast<int>(kGraphTopY);
    }
    if (pyStart < y0) {
        pyStart = y0;
    }
    int pyEnd = static_cast<int>(kGraphBaselineY) - 1;
    if (pyEnd > y1 - 1) {
        pyEnd = y1 - 1;
    }
    if (pyStart > pyEnd) {
        return;
    }

    const float yHiSeg = (yA > yB) ? yA : yB;
    const float dy = yB - yA;
    const float absDy = absf(dy);
    const float yMid = 0.5f * (yA + yB);
    const float hornBoost =
        1.0f + kGraphFillHornBoost * clampf((zeroRefY - yTopSeg) * (1.0f / 56.0f), 0.0f, 1.0f);
    const float glowAmp = kGraphFillCrestAmp * hornBoost;
    const float invL2 = fastRecipPos(1.0f + dy * dy);
    const bool steepSeg = (absDy > 1.5f);

    for (int py = pyStart; py <= pyEnd; ++py) {
        const float pyF = static_cast<float>(py);
        float subEdge = 1.0f;
        if (pyF < yHiSeg + 0.5f) {
            if (!steepSeg) {
                subEdge = clampf((pyF + 0.5f) - yMid, 0.0f, 1.0f);
            } else {
                subEdge = 0.0f;
                for (int s = 0; s < 4; ++s) {
                    const float u = (static_cast<float>(s) + 0.5f) * 0.25f;
                    const float ySub = yA + u * dy;
                    subEdge += clampf((pyF + 0.5f) - ySub, 0.0f, 1.0f) * 0.25f;
                }
            }
            if (subEdge <= 0.004f) {
                continue;
            }
        }

        const float vy = pyF - yMid;
        const float vDist = (vy > 0.0f) ? vy : 0.0f;
        float perpDist = vDist;
        if (absDy >= 0.22f) {
            const float segT = clampf(vy * dy * invL2, -0.5f, 0.5f);
            const float ey = vy - dy * segT;
            const float d2 = segT * segT + ey * ey;
            perpDist = d2 * fastInvSqrt(d2 + 0.25f);
        }
        const float effDist = (1.0f - kGraphFillPerpMix) * vDist + kGraphFillPerpMix * perpDist;
        const float crestGlow = glowAmp * evalGraphFillDecay(effDist);
        blendGraphFillPixel(lumBuf[static_cast<size_t>(py - y0) * kDisplayWidth + colX],
                            (kGraphFillBaseAlpha + crestGlow) * colScale * subEdge);
    }
}

// Splat a single anti-aliased 1-px vertical Gaussian photon segment (`rowY -> rowY + 1`) into
// `linScratch` (exact 90-degree transpose of `splatPhotonSegment` for vertical time-series traces).
inline void splatVerticalPhotonSegment(int rowY, float xA, float xB, float weight, float minDwell,
                                       int y0, int y1, uint16_t* linScratch) noexcept {
    if (rowY < y0 || rowY >= y1) {
        return;
    }
    const float xLo = (xA < xB) ? xA : xB;
    const float xHi = (xA > xB) ? xA : xB;
    int pxS = static_cast<int>(xLo) - 3;
    int pxE = static_cast<int>(xHi) + 4;
    if (pxS < 2) {
        pxS = 2;
    }
    if (pxE > static_cast<int>(kDisplayWidth) - 2) {
        pxE = static_cast<int>(kDisplayWidth) - 2;
    }
    if (pxS >= pxE) {
        return;
    }
    const float dx = xB - xA;
    const float dxInvL2 = dx * fastRecipPos(1.0f + dx * dx);
    const float dwell =
        (minDwell + (1.0f - minDwell) * fastInvSqrt(1.0f + 0.14f * dx * dx)) * weight;
    const uint32_t dwellQ8 = static_cast<uint32_t>(dwell * 256.0f + 0.5f);
    const float xMid = 0.5f * (xA + xB);
    uint16_t* linRow = linScratch + static_cast<size_t>(rowY - y0) * kDisplayWidth;
    float vx = static_cast<float>(pxS) - xMid;
    for (int px = pxS; px < pxE; ++px, vx += 1.0f) {
        const float segT = clampf(vx * dxInvL2, -0.5f, 0.5f);
        const float ex = vx - dx * segT;
        const float d2 = segT * segT + ex * ex;
        if (d2 < 3.95f) {
            const size_t lutIdx = static_cast<size_t>(d2 * 16.0f);
            const uint32_t add = (static_cast<uint32_t>(kGaussLut[lutIdx]) * dwellQ8) >> 8u;
            uint16_t& cell = linRow[static_cast<size_t>(px)];
            const uint32_t next = static_cast<uint32_t>(cell) + add;
            cell = static_cast<uint16_t>((next > 4095u) ? 4095u : next);
        }
    }
}

// Evaluate horizontal half-width flare (beyond `kGraphLevelStemHalfWidth`) of the > 70% physical
// MS-20 overdrive V-cone at `dyAboveKnee = kKneeY - y` via prebaked XIP LUT (zero log2/exp2).
inline float evalLevelDriveConeFlarePx(float dyAboveKnee) noexcept {
    const float s = dyAboveKnee * kDriveFlareLutScale;
    if (s <= 0.0f) {
        return 0.0f;
    }
    if (s >= 179.0f) {
        return static_cast<float>(kDriveConeFlareLut[179]) * (1.0f / 512.0f);
    }
    const auto idx = static_cast<size_t>(s);
    const float frac = s - static_cast<float>(idx);
    const float a = static_cast<float>(kDriveConeFlareLut[idx]);
    const float b = static_cast<float>(kDriveConeFlareLut[idx + 1u]);
    return (a + frac * (b - a)) * (1.0f / 512.0f);
}

// Shade the translucent > 70% V-cone overdrive skirt into `lumBuf` (`blendGraphLobeFillPixel`,
// matching FILTER / PAN / LFO / DUTY fill grammar) with a convex meniscus dome across `fy`.
inline void shadeLevelDriveCone(int cxInt, float fy, float kKneeY, float fillScale, int pyStart,
                                int driveYEnd, int y0, uint8_t* lumBuf) noexcept {
    const float hZone = kKneeY - fy;
    if (fillScale <= 0.004f || hZone <= 0.10f || pyStart >= driveYEnd) {
        return;
    }
    const float invHZone = fastRecipPos(hZone);
    const float topFlare = evalLevelDriveConeFlarePx(hZone);
    const float topHalfW = kGraphLevelStemHalfWidth + topFlare;
    const float invTopW = fastRecipPos(topHalfW);
    const float domeArch = clampf(topFlare * 0.34f, 0.35f, kGraphDriveConeDomeArchPx);
    int coneY0 = static_cast<int>(fy - domeArch - 1.5f);
    if (coneY0 < pyStart) {
        coneY0 = pyStart;
    }
    const int maxDx = static_cast<int>(topHalfW) + 2;
    for (int py = coneY0; py < driveYEnd; ++py) {
        const float pyF = static_cast<float>(py);
        const float botCov = clampf(kKneeY - (pyF - 0.5f), 0.0f, 1.0f);
        if (botCov <= 0.004f) {
            continue;
        }
        const float yBody = (pyF > fy) ? pyF : fy;
        const float dy = (kKneeY > yBody) ? (kKneeY - yBody) : 0.0f;
        const float u = clampf(dy * invHZone, 0.0f, 1.0f);
        const float rowHalfW = kGraphLevelStemHalfWidth + evalLevelDriveConeFlarePx(dy);
        const float rowAlphaBase =
            (kGraphDriveConeBaseAlpha + kGraphDriveConeCrestAlpha * u) * fillScale * botCov;
        uint8_t* lumRow = lumBuf + static_cast<size_t>(py - y0) * kDisplayWidth;
        for (int d = 0; d <= maxDx; ++d) {
            const float dx = static_cast<float>(d);
            const float sideCov = clampf((rowHalfW + 0.80f) - dx, 0.0f, 1.0f);
            if (sideCov <= 0.0f) {
                break;
            }
            const float rNorm = clampf(dx * invTopW, 0.0f, 1.0f);
            const float yRim = fy - domeArch * (1.0f - rNorm * rNorm) + 0.35f * rNorm * rNorm;
            const float topCov = clampf((pyF + 0.65f) - yRim, 0.0f, 1.0f);
            if (topCov <= 0.0f) {
                continue;
            }
            const float radial = 0.72f + 0.28f * (1.0f - rNorm * rNorm);
            const float rawA = rowAlphaBase * radial * sideCov * topCov;
            if (rawA >= 0.5f) {
                const int xL = cxInt - d;
                if (xL >= 2 && xL <= 237) {
                    blendGraphFillPixel(lumRow[xL], rawA);
                }
                if (d > 0) {
                    const int xR = cxInt + d;
                    if (xR >= 2 && xR <= 237) {
                        blendGraphFillPixel(lumRow[xR], rawA);
                    }
                }
            }
        }
    }
}

// Splat an axis-aligned ~2.0 px crisp anti-aliased vertical fader bar (`yTop -> yBot` at `colX`)
// with a true 2D rounded SDF capsule tip when `roundTop == true` (free clean bar apex) or a
// partition-of-unity interior butt-join when `roundTop == false` (meeting the > 70% drive cap).
inline void splatVerticalPhotonBar(int colX, float yTop, float yBot, float weight, bool roundTop,
                                   int y0, int y1, uint16_t* linScratch) noexcept {
    if (weight <= 0.004f || yBot <= yTop || colX < 1 ||
        colX >= static_cast<int>(kDisplayWidth) - 1) {
        return;
    }
    int pyS = static_cast<int>(yTop - (roundTop ? 2.0f : 0.5f));
    int pyE = static_cast<int>(yBot + 0.5f) + 1;
    if (pyS < y0) {
        pyS = y0;
    }
    if (pyE > y1) {
        pyE = y1;
    }
    if (pyS >= pyE) {
        return;
    }
    const float baseE = weight * 256.0f;
    const auto uCol = static_cast<size_t>(colX);
    for (int py = pyS; py < pyE; ++py) {
        const float pyF = static_cast<float>(py);
        const float botCov = clampf(yBot - pyF, 0.0f, 1.0f);
        if (botCov <= 0.0f) {
            continue;
        }
        uint32_t addCenter = 0u;
        uint32_t addSide = 0u;
        if (roundTop && pyF < yTop + 1.8f) {
            const float ySpineTop = yTop + kGraphLevelStemHalfWidth;
            const float dy = (ySpineTop > pyF) ? (ySpineTop - pyF) : 0.0f;
            const float dy2 = dy * dy;
            constexpr float kSideDx2 =
                (1.0f - kGraphLevelStemHalfWidth) * (1.0f - kGraphLevelStemHalfWidth);
            const float wCenter = fastExpNeg(dy2 * kGraphLevelStemEdgeSharpness);
            const float wSide = fastExpNeg((kSideDx2 + dy2) * kGraphLevelStemEdgeSharpness);
            const float rowE = baseE * botCov;
            addCenter = static_cast<uint32_t>(rowE * wCenter + 0.5f);
            addSide = static_cast<uint32_t>(rowE * wSide + 0.5f);
        } else {
            const float topCov = roundTop ? 1.0f : clampf((pyF + 0.5f) - yTop, 0.0f, 1.0f);
            const float rowE = baseE * topCov * botCov;
            if (rowE < 0.5f) {
                continue;
            }
            addCenter = static_cast<uint32_t>(rowE + 0.5f);
            addSide = static_cast<uint32_t>(rowE * kGraphLevelStemSideRatio + 0.5f);
        }
        if (addCenter == 0u && addSide == 0u) {
            continue;
        }
        uint16_t* linRow = linScratch + static_cast<size_t>(py - y0) * kDisplayWidth;
        const uint32_t nextC = static_cast<uint32_t>(linRow[uCol]) + addCenter;
        linRow[uCol] = static_cast<uint16_t>((nextC > 4095u) ? 4095u : nextC);
        if (addSide > 0u) {
            const uint32_t nextL = static_cast<uint32_t>(linRow[uCol - 1u]) + addSide;
            const uint32_t nextR = static_cast<uint32_t>(linRow[uCol + 1u]) + addSide;
            linRow[uCol - 1u] = static_cast<uint16_t>((nextL > 4095u) ? 4095u : nextL);
            linRow[uCol + 1u] = static_cast<uint16_t>((nextR > 4095u) ? 4095u : nextR);
        }
    }
}

// Draw the active-only separated-lane adjustment pearl (shared across LEVEL and DUTY).
inline void drawSeparatedLaneAdjustBead(const MonoStripCanvas& cv, float cx, float cy,
                                        uint8_t adjustVisQ8, float effFocus01,
                                        float muteDim01) noexcept {
    if (adjustVisQ8 <= 1u) {
        return;
    }
    const float vis = smoothstep01(static_cast<float>(adjustVisQ8) * (1.0f / 255.0f));
    const float rawInt = (kGraphAdjustBeadBaseInt + kGraphAdjustBeadFocusInt * effFocus01) *
                         (1.0f - kGraphAdjustBeadMuteDim * muteDim01);
    cv.drawOpticalBead(cx, cy, clampf(rawInt, kGraphAdjustBeadMinInt, 1.0f) * vis,
                       kGraphAdjustBeadBaseRad + kGraphAdjustBeadFocusRad * effFocus01);
}

// Splat a unipolar curve spine segment with smooth baseline-toe feathering so resting stopbands
// and distant tails never brighten the canonical y = 183 baseline filament.
inline void splatUnipolarGraphSegment(size_t colX, float yA, float yB, float weight, int y0, int y1,
                                      uint16_t* linScratch) noexcept {
    const float yTopSeg = (yA < yB) ? yA : yB;
    const float tailFade = smoothstep01((kGraphBaselineY - yTopSeg - 1.2f) * (1.0f / 4.5f));
    if (tailFade > 0.004f) {
        splatPhotonSegment(static_cast<int>(colX), yA, yB, weight * tailFade, kGraphSpineMinDwell,
                           y0, y1, linScratch);
    }
}

// Frosted smoked-glass pickup lens (`r = 5.2 px`, 25% smoked veil + whisper bevel, softly
// diffusing the underlying curve/filament strictly inside a razor-sharp 1 px SDF boundary and
// staying steady until physical edge contact before condensing into the live pearl on catch).
inline void drawPickupFocusDot(const MonoStripCanvas& cv, float cx, float cy, uint8_t alphaQ8,
                               uint8_t tightQ8) noexcept {
    if (alphaQ8 == 0u || cv.masterAlpha8 == 0u) {
        return;
    }
    const float vis01 = static_cast<float>(alphaQ8) * (1.0f / 255.0f) *
                        (static_cast<float>(cv.masterAlpha8) * (1.0f / 255.0f));
    if (vis01 <= 0.005f) {
        return;
    }

    constexpr float kBaseRadius = 5.20f;
    constexpr float kCaughtRadius = 2.15f;
    constexpr float kBaseOpacity = 0.25f;

    float contactPull01 = 0.0f;
    float condense01 = 0.0f;
    if (tightQ8 <= 148u) {
        contactPull01 = static_cast<float>(tightQ8) * (1.0f / 148.0f);
    } else {
        contactPull01 = 1.0f;
        condense01 = static_cast<float>(tightQ8 - 148u) * (1.0f / 107.0f);
    }
    const float pullFrac = 0.28f * contactPull01 + 0.72f * condense01;
    const float radius = kBaseRadius - (kBaseRadius - kCaughtRadius) * pullFrac;
    const float reach = radius + 0.75f;

    int pxStart = static_cast<int>(cx - reach);
    int pxEnd = static_cast<int>(cx + reach) + 1;
    if (pxStart < 0) {
        pxStart = 0;
    }
    if (pxEnd > static_cast<int>(kDisplayWidth) - 1) {
        pxEnd = static_cast<int>(kDisplayWidth) - 1;
    }
    int pyStart = static_cast<int>(cy - reach);
    int pyEnd = static_cast<int>(cy + reach) + 1;
    if (pyStart < cv.y0) {
        pyStart = cv.y0;
    }
    if (pyEnd > cv.y1 - 1) {
        pyEnd = cv.y1 - 1;
    }
    if (pxStart > pxEnd || pyStart > pyEnd) {
        return;
    }

    // Separable 5x5 [1, 2, 3, 2, 1] backdrop blur strictly over the <= 17x13 lens bounding box
    const int sy0 = (pyStart - 2 >= cv.y0) ? (pyStart - 2) : cv.y0;
    const int sy1 = (pyEnd + 2 <= cv.y1 - 1) ? (pyEnd + 2) : (cv.y1 - 1);
    const int maxX = static_cast<int>(kDisplayWidth) - 1;
    uint16_t hBlur[18][14]{};
    const int wCols = pxEnd - pxStart + 1;
    const int hRows = sy1 - sy0 + 1;
    if (wCols > 14 || hRows > 18) {
        return;
    }
    for (int ry = 0; ry < hRows; ++ry) {
        const uint8_t* srcRow = cv.lum + static_cast<size_t>(sy0 + ry - cv.y0) * kDisplayWidth;
        for (int rx = 0; rx < wCols; ++rx) {
            const int px = pxStart + rx;
            const int xm2 = (px - 2 >= 0) ? (px - 2) : 0;
            const int xm1 = (px - 1 >= 0) ? (px - 1) : 0;
            const int xp1 = (px + 1 <= maxX) ? (px + 1) : maxX;
            const int xp2 = (px + 2 <= maxX) ? (px + 2) : maxX;
            hBlur[ry][rx] = static_cast<uint16_t>(
                static_cast<uint32_t>(srcRow[xm2]) + 2u * static_cast<uint32_t>(srcRow[xm1]) +
                3u * static_cast<uint32_t>(srcRow[px]) + 2u * static_cast<uint32_t>(srcRow[xp1]) +
                static_cast<uint32_t>(srcRow[xp2]));
        }
    }

    const float invDiam = 1.0f / (2.0f * radius);
    const float rimFade = 1.0f - 0.5f * condense01;
    const float maxOuter = radius + 0.5f;
    const float maxOuter2 = maxOuter * maxOuter;

    for (int py = pyStart; py <= pyEnd; ++py) {
        const float dy = static_cast<float>(py) - cy;
        const float dy2 = dy * dy;
        const float vNorm = clampf(0.5f - dy * invDiam, 0.0f, 1.0f);
        const int rym2 = ((py - 2 >= cv.y0) ? (py - 2) : cv.y0) - sy0;
        const int rym1 = ((py - 1 >= cv.y0) ? (py - 1) : cv.y0) - sy0;
        const int ry0 = py - sy0;
        const int ryp1 = ((py + 1 <= cv.y1 - 1) ? (py + 1) : (cv.y1 - 1)) - sy0;
        const int ryp2 = ((py + 2 <= cv.y1 - 1) ? (py + 2) : (cv.y1 - 1)) - sy0;

        uint8_t* row = cv.lum + static_cast<size_t>(py - cv.y0) * kDisplayWidth;
        for (int px = pxStart; px <= pxEnd; ++px) {
            const float dx = static_cast<float>(px) - cx;
            const float r2 = dx * dx + dy2;
            if (r2 >= maxOuter2) {
                continue;
            }
            const float dist = (r2 > 1.0e-6f) ? (r2 * fastInvSqrt(r2)) : 0.0f;
            const float outerCov = clampf(maxOuter - dist, 0.0f, 1.0f);
            if (outerCov <= 0.0f) {
                continue;
            }

            const int rx = px - pxStart;
            const uint32_t vSum = static_cast<uint32_t>(hBlur[rym2][rx]) +
                                  2u * static_cast<uint32_t>(hBlur[rym1][rx]) +
                                  3u * static_cast<uint32_t>(hBlur[ry0][rx]) +
                                  2u * static_cast<uint32_t>(hBlur[ryp1][rx]) +
                                  static_cast<uint32_t>(hBlur[ryp2][rx]);
            const auto bgBlur = static_cast<uint8_t>((vSum + 40u) / 81u);
            const auto frostA8 = static_cast<uint8_t>(outerCov * vis01 * 220.0f + 0.5f);
            uint8_t cur = blendLum8(row[px], bgBlur, frostA8);

            const float bodyOp =
                kBaseOpacity * (0.87f + 0.28f * vNorm) + 0.08f * contactPull01 + 0.42f * condense01;
            const float rimDist = absf(dist - (radius - 0.35f));
            const float rimBand = clampf(1.0f - rimDist * (1.0f / 0.65f), 0.0f, 1.0f);
            const float rimOp = rimBand * kBaseOpacity * (0.28f + 0.34f * vNorm) * rimFade;
            const float veilA = clampf(bodyOp + rimOp, 0.0f, 0.92f) * outerCov * vis01;
            const auto veilA8 = static_cast<uint8_t>(veilA * 255.0f + 0.5f);
            if (veilA8 > 0u) {
                cur = blendLum8(cur, 245u, veilA8);
            }
            row[px] = cur;
        }
    }
}

} // namespace ruido
