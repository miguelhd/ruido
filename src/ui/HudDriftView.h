#pragma once

#include "core/ControlSurface.h"
#include "core/DspMath.h"
#include "core/Parameters.h"
#include "core/VoiceCircuit.h"
#include "ui/GraphStyle.h"
#include "ui/MonoCanvas.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace ruido {

// 4-lane real-time Tuner (`sqrt`-cents) vertical pitch-drift recorder (`2.10 s` continuous
// append-only history across `y = 42..181`, aligned 1-to-1 with the 139 px lane separators,
// calibrated ~95% peak excursion ticks, and steady non-dimming active lane hierarchy).
struct HudDriftHistory {
    static constexpr float kYTop = 42.0f;
    static constexpr float kYBot = kGraphBaselineY - 2.0f; // 181.0f (exact match to separators)
    static constexpr int kRowTop = 42;
    static constexpr int kRowBot = 181;
    static constexpr size_t kIntervals = 70u; // 140 rows / 70 = exact 2.00 px/step over 2.10 s
    static constexpr size_t kNodes = kIntervals + 1u;
    static constexpr float kRowToStep =
        static_cast<float>(kIntervals) / static_cast<float>(kRowBot + 1 - kRowTop);
    static constexpr float kWindowSec = 2.10f;
    static constexpr float kStepSec = kWindowSec / static_cast<float>(kIntervals);
    static constexpr float kMaxHalfSpanX = 21.5f;
    static constexpr float kTunerFullScaleOct = 0.072f;
    static constexpr float kLimitTickExcursionRatio = 0.53f;

    std::array<std::array<int8_t, kNodes>, kNumOscillators> histQ7_{};
    std::array<float, kNumOscillators> liveSigned_{0.0f, 0.0f, 0.0f, 0.0f};
    std::array<float, kNumOscillators> focusWeight_{0.0f, 0.0f, 0.0f, 0.0f};
    float stepCarrySec_ = 0.0f;
    uint8_t headIdx_ = 0u;
    bool historyPrimed_ = false;

    void reset() noexcept {
        for (auto& h : histQ7_) {
            h.fill(0);
        }
        liveSigned_.fill(0.0f);
        focusWeight_.fill(0.0f);
        stepCarrySec_ = 0.0f;
        headIdx_ = 0u;
        historyPrimed_ = false;
    }

    // Exact cubic cents taper from SchmittOscillatorBank::stepVoiceThermalDrift (`max = 0.10 oct`).
    static constexpr float maxDriftOctFor(float drift01) noexcept {
        const float d = clampf(drift01, 0.0f, 1.0f);
        return d * (0.018f + 0.082f * d * d);
    }

    // Non-linear hardware strobe-tuner scale: `sign(oct) * sqrt(|oct| / kTunerFullScaleOct)`.
    static inline float mapOctaveToTunerSigned(float octOffset) noexcept {
        const float u = clampf(absf(octOffset) * (1.0f / kTunerFullScaleOct), 0.0f, 1.0f);
        if (u <= 1.0e-7f) {
            return 0.0f;
        }
        const float mag = clampf(u * fastInvSqrt(u), 0.0f, 1.0f);
        return (octOffset >= 0.0f) ? mag : -mag;
    }

    // Places left/right range ticks at the ~95% real excursion envelope of `stepVoiceThermalDrift`
    // so the visible wave peaks align naturally with the tick bracket at every Drift % setting.
    static inline float mapDriftCeilingPx(float drift01) noexcept {
        const float d = clampf(drift01, 0.0f, 1.0f);
        if (d <= 0.004f) {
            return 0.0f;
        }
        return mapOctaveToTunerSigned(maxDriftOctFor(d) * kLimitTickExcursionRatio) * kMaxHalfSpanX;
    }

    void recordSampleStep(float dtClamped, const EngineControlState& control, bool scopeFrozen,
                          const std::array<float, kNumOscillators>& voiceDriftNorm) noexcept {
        if (!control.global.masterRun || scopeFrozen || dtClamped <= 0.0f) {
            return;
        }
        bool anyNonZero = false;
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            const float d = effectiveVoiceDrift01(control, v);
            // `voiceDriftNorm[v]` from Core 1 is `wanderNorm * effDrift`, so multiplying by
            // `(0.018 + 0.082 * d^2)` yields the exact instantaneous DSP pitch offset in octaves.
            const float oct =
                (d > 1.0e-5f) ? (clampf(voiceDriftNorm[v], -1.0f, 1.0f) * (0.018f + 0.082f * d * d))
                              : 0.0f;
            liveSigned_[v] = mapOctaveToTunerSigned(oct);
            if (absf(voiceDriftNorm[v]) > 1.0e-6f) {
                anyNonZero = true;
            }
        }
        if (!historyPrimed_ && anyNonZero) {
            historyPrimed_ = true;
            for (size_t v = 0u; v < kNumOscillators; ++v) {
                const float s = clampf(liveSigned_[v], -1.0f, 1.0f);
                const auto q = static_cast<int8_t>(s * 127.0f + ((s >= 0.0f) ? 0.5f : -0.5f));
                histQ7_[v].fill(q);
            }
        }
        stepCarrySec_ += dtClamped;
        while (stepCarrySec_ >= kStepSec) {
            stepCarrySec_ -= kStepSec;
            headIdx_ = static_cast<uint8_t>((headIdx_ + 1u) % kNodes);
            for (size_t v = 0u; v < kNumOscillators; ++v) {
                const float s = clampf(liveSigned_[v], -1.0f, 1.0f);
                histQ7_[v][headIdx_] =
                    static_cast<int8_t>(s * 127.0f + ((s >= 0.0f) ? 0.5f : -0.5f));
            }
        }
    }

    void updateFocus(float dtClamped, bool snap, const HudState& rawHud) noexcept {
        const float alphaFoc = snap ? 1.0f : (1.0f - fastExpNeg(dtClamped * (1.0f / 0.042f)));
        const bool onDriftBank = (rawHud.knobBank == KnobBankMode::VoiceDrift);
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            const float tgt =
                (onDriftBank && rawHud.focusedKnob < kNumOscillators && rawHud.focusedKnob == v)
                    ? 1.0f
                    : 0.0f;
            focusWeight_[v] = slewScalar(focusWeight_[v], tgt, alphaFoc, 0.002f);
        }
    }

    float evalNodeSigned(size_t v, size_t stepsBack) const noexcept {
        const size_t idx = (static_cast<size_t>(headIdx_) + kNodes - (stepsBack % kNodes)) % kNodes;
        return static_cast<float>(histQ7_[v][idx]) * (1.0f / 127.0f);
    }

    float evalRowX(size_t v, int py) const noexcept {
        const float cx = hudColumnCenterXF(v);
        if (py <= kRowTop) {
            return cx + liveSigned_[v] * kMaxHalfSpanX;
        }
        const float posSteps = static_cast<float>(py - kRowTop) * kRowToStep;
        const float frac = clampf(stepCarrySec_ * (1.0f / kStepSec), 0.0f, 0.9999f);
        float s = 0.0f;
        if (posSteps <= frac && frac > 1.0e-5f) {
            const float t = posSteps * (1.0f / frac);
            s = liveSigned_[v] + t * (evalNodeSigned(v, 0u) - liveSigned_[v]);
        } else {
            const float rel = clampf(posSteps - frac, 0.0f, static_cast<float>(kIntervals) - 1e-4f);
            const size_t k0 = static_cast<size_t>(rel);
            const float t = rel - static_cast<float>(k0);
            const float s0 = evalNodeSigned(v, k0);
            const float s1 = evalNodeSigned(v, k0 + 1u);
            s = s0 + t * (s1 - s0);
        }
        return cx + s * kMaxHalfSpanX;
    }

    void compositeStrip(int y0, int y1, uint16_t stripHeight, uint8_t* lumBuf, uint16_t* linScratch,
                        float effAlpha01, uint8_t alpha8, uint8_t uiAlpha8,
                        const std::array<float, kNumOscillators>& driftAmt,
                        const std::array<float, kNumOscillators>& muteDim,
                        CoProcYieldFn coProcYield) const noexcept {
        const MonoStripCanvas sepCv{lumBuf, y0, y1, uiAlpha8};
        drawGraphColumnSeparators(sepCv, kYTop, kYBot);

        const MonoStripCanvas cv{lumBuf, y0, y1, alpha8};
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            const float cx = hudColumnCenterXF(v);
            const float ceilPx = mapDriftCeilingPx(driftAmt[v]);
            if (ceilPx > 0.6f) {
                cv.drawVerticalSlit(cx, kYTop, kYBot, kGraphGuideSlitLum);
                const float dim = clampf(muteDim[v], 0.0f, 1.0f);
                const float effFoc = clampf(focusWeight_[v], 0.0f, 1.0f) * (1.0f - dim);
                const float baseTick =
                    kGraphLimitTickLum + (kGraphLimitTickFocusLum - kGraphLimitTickLum) * effFoc;
                const float tickLum = baseTick * (1.0f - 0.65f * dim);
                cv.drawVerticalSlit(cx - ceilPx, kYTop, kYTop + 3.5f, tickLum);
                cv.drawVerticalSlit(cx + ceilPx, kYTop, kYTop + 3.5f, tickLum);
                cv.drawVerticalSlit(cx - ceilPx, kYBot - 3.5f, kYBot, tickLum);
                cv.drawVerticalSlit(cx + ceilPx, kYBot - 3.5f, kYBot, tickLum);
            }
        }

        const int pyStart = (y0 > kRowTop) ? y0 : kRowTop;
        const int pyEnd = (y1 < (kRowBot + 1)) ? y1 : (kRowBot + 1);
        if (effAlpha01 > 0.004f && pyStart < pyEnd) {
            std::memset(linScratch, 0,
                        static_cast<size_t>(stripHeight) * kDisplayWidth * sizeof(uint16_t));
            for (size_t v = 0u; v < kNumOscillators; ++v) {
                if (coProcYield != nullptr) {
                    coProcYield();
                }
                const float dim = clampf(muteDim[v], 0.0f, 1.0f);
                const float effFoc = clampf(focusWeight_[v], 0.0f, 1.0f) * (1.0f - dim);
                const float weight = evalSeparatedLanePhotonWeight(effFoc, dim, effAlpha01);
                if (weight <= 0.004f) {
                    continue;
                }
                float xA = evalRowX(v, pyStart);
                for (int py = pyStart; py < pyEnd; ++py) {
                    const float xB = evalRowX(v, py + 1);
                    splatVerticalPhotonSegment(py, xA, xB, weight, kGraphSpineMinDwell, y0, y1,
                                               linScratch);
                    xA = xB;
                }
            }
            screenBlendLinearStrip(stripHeight, 2u, 238u, linScratch, lumBuf);
        }
    }
};

} // namespace ruido
