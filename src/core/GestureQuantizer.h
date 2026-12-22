#pragma once

#include "core/ControlSurface.h"
#include "core/DspMath.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace ruido {

// Pure stateless non-destructive 0-100% 1/16-note timing quantizer for `GestureLooper`
// (`REC KEY LOOP`, OP-Z style). Smoothly pulls contiguous key-press attack onsets from raw human
// timing (`0%`) onto the nearest `1/16` beat slot (`100%`) anchored at `START`, preserving each
// press's natural duration and pressure contour without collapsing beats into empty gaps.
inline float snapFreeLoopWholeBeats(float takeSec, float effectiveBpm) noexcept {
    const float bpm = clampf(effectiveBpm, 20.0f, 3000.0f);
    const float rawBeats = takeSec * (bpm * (1.0f / 60.0f));
    if (rawBeats < 0.75f) {
        return 1.0f;
    }
    const uint32_t whole = static_cast<uint32_t>(rawBeats + 0.5f);
    return static_cast<float>((whole < 1u) ? 1u : ((whole > 240u) ? 240u : whole));
}

inline uint8_t quantizeRecordedHalfBeats(float recBeats) noexcept {
    if (recBeats < 0.75f) {
        return 1u;
    }
    uint32_t whole = static_cast<uint32_t>(recBeats + 0.5f);
    if (whole < 1u) {
        whole = 1u;
    } else if (whole > 120u) {
        whole = 120u;
    }
    return static_cast<uint8_t>(whole * 2u);
}

inline uint8_t encodeEffectiveLoopHalfBeats(uint8_t loopHalfBeats, float span01,
                                            float speedMul) noexcept {
    if (loopHalfBeats == 0u) {
        return 0u;
    }
    const float effBeats = (0.5f * static_cast<float>(loopHalfBeats) * span01) / speedMul;
    if (effBeats < 0.09375f) {
        return kKeyLoopBeatSixteenth;
    }
    if (effBeats < 0.1875f) {
        return kKeyLoopBeatEighth;
    }
    if (effBeats < 0.375f) {
        return kKeyLoopBeatQuarter;
    }
    if (effBeats < 0.75f) {
        return 1u;
    }
    const uint32_t hb = static_cast<uint32_t>(effBeats * 2.0f + 0.5f);
    return static_cast<uint8_t>((hb > 250u) ? 250u : hb);
}

inline uint16_t evalInterpolatedPadQ16(uint8_t a8, uint8_t b8, uint8_t seam8, float frac,
                                       float seamBlend, float q16Scale) noexcept {
    float v8 = static_cast<float>(a8) + (static_cast<float>(b8) - static_cast<float>(a8)) * frac;
    if (seamBlend > 0.0f) {
        v8 += (static_cast<float>(seam8) - v8) * seamBlend;
    }
    return static_cast<uint16_t>(clampf(v8 * q16Scale, 0.0f, 65535.0f) + 0.5f);
}

inline void packKeyLoopWaveNibble(std::array<uint8_t, kKeyLoopWavePackedBytes>& packed,
                                  size_t binIdx, uint8_t val4) noexcept {
    if (binIdx >= kKeyLoopWaveBins) {
        return;
    }
    const uint8_t nib = static_cast<uint8_t>(val4 & 0x0Fu);
    uint8_t& dst = packed[binIdx >> 1u];
    if ((binIdx & 1u) == 0u) {
        dst = static_cast<uint8_t>((dst & 0xF0u) | nib);
    } else {
        dst = static_cast<uint8_t>((dst & 0x0Fu) | static_cast<uint8_t>(nib << 4u));
    }
}

inline float computeKeyLoopSixteenthStepFrames(bool clockSynced, uint8_t loopHalfBeats,
                                               float effectiveBpm, float speedMul, float loopFps,
                                               size_t frameCount) noexcept {
    if (frameCount == 0u || loopFps <= 0.0f) {
        return 0.0f;
    }
    const float maxFramesF = static_cast<float>(frameCount);
    const float takeBeats = (clockSynced && loopHalfBeats > 0u)
                                ? (0.5f * static_cast<float>(loopHalfBeats))
                                : snapFreeLoopWholeBeats(maxFramesF / loopFps, effectiveBpm);
    const float rawStepFrames = maxFramesF * (0.25f * speedMul) / takeBeats;
    return clampf(rawStepFrames, 1.5f, (maxFramesF > 1.5f) ? maxFramesF : 1.5f);
}

template <size_t NumPads, size_t MaxFrames>
inline float
evalStrengthQuantizedPadV8(const std::array<std::array<uint8_t, NumPads>, MaxFrames>& frames,
                           size_t frameCount, size_t padIdx, float sFrame, float eFrame, float fPos,
                           float stepFrames, float strength01) noexcept {
    if (frameCount == 0u || padIdx >= NumPads) {
        return 0.0f;
    }
    const auto sampleLinearAt = [&](float posF) noexcept -> float {
        const float clamped = clampf(posF, 0.0f, static_cast<float>(frameCount) - 1.0e-4f);
        const size_t i0 = static_cast<size_t>(clamped) % frameCount;
        const size_t i1 = (i0 + 1u) % frameCount;
        const float frac = clamped - static_cast<float>(static_cast<size_t>(clamped));
        const float a = static_cast<float>(frames[i0][padIdx]);
        const float b = static_cast<float>(frames[i1][padIdx]);
        return a + (b - a) * frac;
    };

    const float strength = clampf(strength01, 0.0f, 1.0f);
    const float winFrames = eFrame - sFrame;
    if (strength <= 0.004f || stepFrames <= 0.0f || winFrames <= 1.5f) {
        return sampleLinearAt(fPos);
    }

    int iStart = static_cast<int>(sFrame);
    int iEnd = static_cast<int>(eFrame + 0.999f);
    if (iStart < 0) {
        iStart = 0;
    }
    if (iEnd > static_cast<int>(frameCount)) {
        iEnd = static_cast<int>(frameCount);
    }
    if (iEnd <= iStart) {
        return sampleLinearAt(fPos);
    }

    constexpr uint8_t kPadGateQ8 = 2u;
    bool allActive = true;
    bool anyActive = false;
    for (int i = iStart; i < iEnd; ++i) {
        if (frames[static_cast<size_t>(i)][padIdx] > kPadGateQ8) {
            anyActive = true;
        } else {
            allActive = false;
        }
    }
    if (!anyActive) {
        return 0.0f;
    }
    if (allActive) {
        return sampleLinearAt(fPos); // Continuous full-window hold stays unwarped
    }

    const float uPos = clampf(fPos - sFrame, 0.0f, winFrames);
    const float invStep = 1.0f / stepFrames;
    float bestV8 = 0.0f;

    const auto evalShiftedAttack = [&](float u0, float rawDur, auto&& sampleAtRel) noexcept {
        if (rawDur <= 0.25f) {
            return;
        }
        const float uClamped = clampf(u0, 0.0f, winFrames);
        const int m0 = static_cast<int>(uClamped * invStep + 0.5f);
        const float targetQ0 = clampf(static_cast<float>(m0) * stepFrames, 0.0f, winFrames);
        float qStart = uClamped + (targetQ0 - uClamped) * strength;
        if (qStart >= winFrames - 0.25f) {
            qStart -= winFrames;
            if (qStart < 0.0f) {
                qStart = 0.0f;
            }
        }
        const float effDur = clampf(rawDur, 0.5f, winFrames);
        float rel = uPos - qStart;
        if (rel < 0.0f) {
            rel += winFrames;
        }
        if (rel > effDur) {
            return;
        }
        float v8 = sampleAtRel(rel);
        // Clickless ~10 ms micro-feather scaled by timing shift
        constexpr float kEdgeFrames = 0.65f;
        if (rel < kEdgeFrames) {
            v8 *= clampf(rel * (1.0f / kEdgeFrames), 0.0f, 1.0f);
        }
        if ((effDur - rel) < kEdgeFrames) {
            v8 *= clampf((effDur - rel) * (1.0f / kEdgeFrames), 0.0f, 1.0f);
        }
        if (v8 > bestV8) {
            bestV8 = v8;
        }
    };

    int scanStart = iStart;
    int scanEnd = iEnd;
    if (frames[static_cast<size_t>(iStart)][padIdx] > kPadGateQ8 &&
        frames[static_cast<size_t>(iEnd - 1)][padIdx] > kPadGateQ8) {
        int headEnd = iStart;
        while (headEnd < iEnd && frames[static_cast<size_t>(headEnd)][padIdx] > kPadGateQ8) {
            ++headEnd;
        }
        int tailStart = iEnd;
        while (tailStart > headEnd &&
               frames[static_cast<size_t>(tailStart - 1)][padIdx] > kPadGateQ8) {
            --tailStart;
        }
        const float origTailStart = clampf(static_cast<float>(tailStart), sFrame, eFrame);
        const float headEndF = clampf(static_cast<float>(headEnd), sFrame, eFrame);
        const float tailDur = eFrame - origTailStart;
        const float headDur = headEndF - sFrame;
        const float maxTailPos =
            (eFrame > origTailStart + 1.0e-3f) ? (eFrame - 1.0e-3f) : origTailStart;
        const float maxHeadPos = (headEndF > sFrame + 1.0e-3f) ? (headEndF - 1.0e-3f) : sFrame;
        evalShiftedAttack(origTailStart - sFrame, tailDur + headDur, [&](float rel) noexcept {
            if (rel < tailDur) {
                return sampleLinearAt(clampf(origTailStart + rel, origTailStart, maxTailPos));
            }
            return sampleLinearAt(clampf(sFrame + (rel - tailDur), sFrame, maxHeadPos));
        });
        scanStart = headEnd;
        scanEnd = tailStart;
    }

    int cur = scanStart;
    while (cur < scanEnd) {
        while (cur < scanEnd && frames[static_cast<size_t>(cur)][padIdx] <= kPadGateQ8) {
            ++cur;
        }
        if (cur >= scanEnd) {
            break;
        }
        const int runStart = cur;
        while (cur < scanEnd && frames[static_cast<size_t>(cur)][padIdx] > kPadGateQ8) {
            ++cur;
        }
        const int runEnd = cur;

        const float origStart = clampf(static_cast<float>(runStart), sFrame, eFrame);
        const float origEnd = clampf(static_cast<float>(runEnd), origStart, eFrame);
        const float rawDur = origEnd - origStart;
        const float maxRawPos = (origEnd > origStart + 1.0f) ? (origEnd - 1.0f) : origStart;
        evalShiftedAttack(origStart - sFrame, rawDur, [&](float rel) noexcept {
            return sampleLinearAt(clampf(origStart + rel, origStart, maxRawPos));
        });
    }
    return bestV8;
}

inline uint8_t keyLoopPeakQ8ToNibble(uint8_t q8) noexcept {
    if (q8 <= 2u) {
        return 0u;
    }
    const uint32_t scaled = (static_cast<uint32_t>(q8) * 15u + 127u) / 255u;
    return static_cast<uint8_t>((scaled == 0u) ? 1u : ((scaled > 15u) ? 15u : scaled));
}

template <size_t NumPads>
inline uint8_t computeKeyLoopActivityFromPeakSum(uint32_t peak, uint32_t sumAll) noexcept {
    if (peak == 0u) {
        return 0u;
    }
    const uint32_t chordExtra = (sumAll > peak) ? ((sumAll - peak) / 2u) : 0u;
    const uint32_t hi = (peak + chordExtra > 255u) ? 255u : (peak + chordExtra);
    const uint32_t combined = (peak * 176u + hi * 80u + 128u) >> 8u;
    return static_cast<uint8_t>((combined > 255u) ? 255u : combined);
}

template <size_t NumPads>
inline uint8_t computeKeyLoopPadActivityQ8(const std::array<uint8_t, NumPads>& frame) noexcept {
    uint32_t peak = 0u;
    uint32_t sumAll = 0u;
    for (uint8_t v : frame) {
        if (v > peak) {
            peak = v;
        }
        sumAll += v;
    }
    return computeKeyLoopActivityFromPeakSum<NumPads>(peak, sumAll);
}

template <size_t NumPads, size_t MaxFrames>
inline uint32_t
computeKeyLoopActivePadMask(const std::array<std::array<uint8_t, NumPads>, MaxFrames>& frames,
                            size_t frameCount) noexcept {
    uint32_t mask = 0u;
    constexpr uint32_t kFullMask = (NumPads >= 32u) ? 0xFFFFFFFFu : ((1u << NumPads) - 1u);
    for (size_t f = 0u; f < frameCount && mask != kFullMask; ++f) {
        const auto& fr = frames[f];
        for (size_t k = 0u; k < NumPads; ++k) {
            if (fr[k] > 2u) {
                mask |= (1u << k);
            }
        }
    }
    return mask;
}

// Single-pass pad-outer quantized wave builder (`O(ActivePads * Frames)` instead of `2400 * Frames`
// scans), running in <30 us on AC791N Core 0 for zero encoder lag when sweeping `QUANTIZE`.
template <size_t NumPads, size_t MaxFrames>
inline void
buildQuantizedKeyLoopWave(const std::array<std::array<uint8_t, NumPads>, MaxFrames>& frames,
                          size_t frameCount, uint32_t activePadMask, float s0, float e0,
                          float stepFrames, float strength01,
                          std::array<uint8_t, kKeyLoopWavePackedBytes>& ioQuantWave) noexcept {
    const float strength = clampf(strength01, 0.0f, 1.0f);
    if (frameCount == 0u || stepFrames <= 0.0f || strength <= 0.004f) {
        return;
    }
    const float fCountF = static_cast<float>(frameCount);
    const float sFrame = s0 * fCountF;
    const float eFrame = e0 * fCountF;
    const float winFrames = eFrame - sFrame;
    if (winFrames <= 1.5f) {
        return;
    }

    int iStart = static_cast<int>(sFrame);
    int iEnd = static_cast<int>(eFrame + 0.999f);
    if (iStart < 0) {
        iStart = 0;
    }
    if (iEnd > static_cast<int>(frameCount)) {
        iEnd = static_cast<int>(frameCount);
    }
    if (iEnd <= iStart) {
        return;
    }

    constexpr size_t kSubPerBin = 3u;
    constexpr size_t kMaxSamples = kKeyLoopWaveBins * kSubPerBin;
    std::array<float, kMaxSamples> sampleU{};
    std::array<uint8_t, kMaxSamples> sampleBin{};
    size_t numSamples = 0u;

    constexpr float kInvBins = 1.0f / static_cast<float>(kKeyLoopWaveBins);
    uint64_t activeBinMask = 0u;
    for (size_t b = 0u; b < kKeyLoopWaveBins; ++b) {
        const float b0 = static_cast<float>(b) * kInvBins;
        const float b1 = static_cast<float>(b + 1u) * kInvBins;
        if (b1 <= s0 || b0 >= e0) {
            continue;
        }
        activeBinMask |= (uint64_t{1u} << b);
        const float seg0 = ((b0 > s0) ? b0 : s0) * fCountF;
        const float seg1 = ((b1 < e0) ? b1 : e0) * fCountF;
        for (size_t sub = 0u; sub < kSubPerBin; ++sub) {
            const float fSample = clampf(
                seg0 + (seg1 - seg0) * (0.25f * static_cast<float>(sub + 1u)), sFrame, eFrame);
            sampleU[numSamples] = clampf(fSample - sFrame, 0.0f, winFrames);
            sampleBin[numSamples] = static_cast<uint8_t>(b);
            ++numSamples;
        }
    }
    if (numSamples == 0u) {
        return;
    }

    std::array<uint8_t, kMaxSamples> subPeak{};
    std::array<uint16_t, kMaxSamples> subSum{};
    const float invStep = 1.0f / stepFrames;
    constexpr uint8_t kPadGateQ8 = 2u;

    for (size_t padIdx = 0u; padIdx < NumPads; ++padIdx) {
        if (((activePadMask >> padIdx) & 1u) == 0u) {
            continue;
        }
        bool allActive = true;
        bool anyActive = false;
        for (int i = iStart; i < iEnd; ++i) {
            if (frames[static_cast<size_t>(i)][padIdx] > kPadGateQ8) {
                anyActive = true;
            } else {
                allActive = false;
            }
        }
        if (!anyActive) {
            continue;
        }

        const auto sampleLinearAt = [&](float posF) noexcept -> float {
            const float clamped = clampf(posF, 0.0f, fCountF - 1.0e-4f);
            const size_t i0 = static_cast<size_t>(clamped) % frameCount;
            const size_t i1 = (i0 + 1u) % frameCount;
            const float frac = clamped - static_cast<float>(static_cast<size_t>(clamped));
            const float a = static_cast<float>(frames[i0][padIdx]);
            const float b = static_cast<float>(frames[i1][padIdx]);
            return a + (b - a) * frac;
        };

        if (allActive) {
            for (size_t s = 0u; s < numSamples; ++s) {
                const auto q8 = static_cast<uint8_t>(
                    clampf(sampleLinearAt(sFrame + sampleU[s]) + 0.5f, 0.0f, 255.0f));
                if (q8 > subPeak[s]) {
                    subPeak[s] = q8;
                }
                subSum[s] = static_cast<uint16_t>(subSum[s] + q8);
            }
            continue;
        }

        std::array<uint8_t, kMaxSamples> padBest{};
        const auto splatShiftedRun = [&](float u0, float rawDur, auto&& sampleAtRel) noexcept {
            if (rawDur <= 0.25f) {
                return;
            }
            const float uClamped = clampf(u0, 0.0f, winFrames);
            const int m0 = static_cast<int>(uClamped * invStep + 0.5f);
            const float targetQ0 = clampf(static_cast<float>(m0) * stepFrames, 0.0f, winFrames);
            float qStart = uClamped + (targetQ0 - uClamped) * strength;
            if (qStart >= winFrames - 0.25f) {
                qStart -= winFrames;
                if (qStart < 0.0f) {
                    qStart = 0.0f;
                }
            }
            const float effDur = clampf(rawDur, 0.5f, winFrames);
            constexpr float kEdgeFrames = 0.65f;
            for (size_t s = 0u; s < numSamples; ++s) {
                float rel = sampleU[s] - qStart;
                if (rel < 0.0f) {
                    rel += winFrames;
                }
                if (rel > effDur) {
                    continue;
                }
                float v8 = sampleAtRel(rel);
                if (rel < kEdgeFrames) {
                    v8 *= clampf(rel * (1.0f / kEdgeFrames), 0.0f, 1.0f);
                }
                if ((effDur - rel) < kEdgeFrames) {
                    v8 *= clampf((effDur - rel) * (1.0f / kEdgeFrames), 0.0f, 1.0f);
                }
                const auto q8 = static_cast<uint8_t>(clampf(v8 + 0.5f, 0.0f, 255.0f));
                if (q8 > padBest[s]) {
                    padBest[s] = q8;
                }
            }
        };

        int scanStart = iStart;
        int scanEnd = iEnd;
        if (frames[static_cast<size_t>(iStart)][padIdx] > kPadGateQ8 &&
            frames[static_cast<size_t>(iEnd - 1)][padIdx] > kPadGateQ8) {
            int headEnd = iStart;
            while (headEnd < iEnd && frames[static_cast<size_t>(headEnd)][padIdx] > kPadGateQ8) {
                ++headEnd;
            }
            int tailStart = iEnd;
            while (tailStart > headEnd &&
                   frames[static_cast<size_t>(tailStart - 1)][padIdx] > kPadGateQ8) {
                --tailStart;
            }
            const float origTailStart = clampf(static_cast<float>(tailStart), sFrame, eFrame);
            const float headEndF = clampf(static_cast<float>(headEnd), sFrame, eFrame);
            const float tailDur = eFrame - origTailStart;
            const float headDur = headEndF - sFrame;
            const float maxTailPos =
                (eFrame > origTailStart + 1.0e-3f) ? (eFrame - 1.0e-3f) : origTailStart;
            const float maxHeadPos = (headEndF > sFrame + 1.0e-3f) ? (headEndF - 1.0e-3f) : sFrame;
            splatShiftedRun(origTailStart - sFrame, tailDur + headDur, [&](float rel) noexcept {
                if (rel < tailDur) {
                    return sampleLinearAt(clampf(origTailStart + rel, origTailStart, maxTailPos));
                }
                return sampleLinearAt(clampf(sFrame + (rel - tailDur), sFrame, maxHeadPos));
            });
            scanStart = headEnd;
            scanEnd = tailStart;
        }

        int cur = scanStart;
        while (cur < scanEnd) {
            while (cur < scanEnd && frames[static_cast<size_t>(cur)][padIdx] <= kPadGateQ8) {
                ++cur;
            }
            if (cur >= scanEnd) {
                break;
            }
            const int runStart = cur;
            while (cur < scanEnd && frames[static_cast<size_t>(cur)][padIdx] > kPadGateQ8) {
                ++cur;
            }
            const int runEnd = cur;
            const float origStart = clampf(static_cast<float>(runStart), sFrame, eFrame);
            const float origEnd = clampf(static_cast<float>(runEnd), origStart, eFrame);
            const float rawDur = origEnd - origStart;
            const float maxRawPos = (origEnd > origStart + 1.0f) ? (origEnd - 1.0f) : origStart;
            splatShiftedRun(origStart - sFrame, rawDur, [&](float rel) noexcept {
                return sampleLinearAt(clampf(origStart + rel, origStart, maxRawPos));
            });
        }

        for (size_t s = 0u; s < numSamples; ++s) {
            const uint8_t q8 = padBest[s];
            if (q8 > 0u) {
                if (q8 > subPeak[s]) {
                    subPeak[s] = q8;
                }
                subSum[s] = static_cast<uint16_t>(subSum[s] + q8);
            }
        }
    }

    std::array<uint8_t, kKeyLoopWaveBins> binPeakAct{};
    for (size_t s = 0u; s < numSamples; ++s) {
        const uint8_t act = computeKeyLoopActivityFromPeakSum<NumPads>(subPeak[s], subSum[s]);
        const uint8_t b = sampleBin[s];
        if (act > binPeakAct[b]) {
            binPeakAct[b] = act;
        }
    }
    for (size_t b = 0u; b < kKeyLoopWaveBins; ++b) {
        if (((activeBinMask >> b) & 1u) != 0u) {
            packKeyLoopWaveNibble(ioQuantWave, b, keyLoopPeakQ8ToNibble(binPeakAct[b]));
        }
    }
}

} // namespace ruido
