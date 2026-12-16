#pragma once

#include "core/Config.h"
#include "core/ControlSurface.h"
#include "core/DspMath.h"
#include "core/LfoMath.h"
#include "core/Parameters.h"

#include <cstdint>

namespace ruido {

// Decade-aligned whole-Hz oscillator step ladder for Standard gear (1 Hz .. 20,000 Hz, 124
// detents = ~5.17 turns). Every band boundary is a common multiple of adjacent step sizes so
// stepping CW and CCW across boundaries is 100% reversible and never leaves fractional Hz:
//   1..20: 1 Hz, 20..50: 2 Hz, 50..100: 5 Hz, 100..200: 10 Hz, 200..500: 20 Hz,
//   500..1000: 50 Hz, 1000..2000: 100 Hz, 2000..5000: 200 Hz, 5000..10000: 500 Hz,
//   10000..20000: 1000 Hz (in centi-Hz where 100 = 1 Hz, exact in float & int32_t).
inline int32_t voiceFreqStepCentiHz(int32_t cHz, int32_t dir) noexcept {
    const int32_t probe = (dir < 0) ? (cHz - 1) : cHz;
    if (probe < 2000) {
        return 100; // 1 .. 20 Hz: 1 Hz
    }
    if (probe < 5000) {
        return 200; // 20 .. 50 Hz: 2 Hz
    }
    if (probe < 10000) {
        return 500; // 50 .. 100 Hz: 5 Hz
    }
    if (probe < 20000) {
        return 1000; // 100 .. 200 Hz: 10 Hz
    }
    if (probe < 50000) {
        return 2000; // 200 .. 500 Hz: 20 Hz
    }
    if (probe < 100000) {
        return 5000; // 500 .. 1000 Hz: 50 Hz
    }
    if (probe < 200000) {
        return 10000; // 1000 .. 2000 Hz: 100 Hz
    }
    if (probe < 500000) {
        return 20000; // 2000 .. 5000 Hz: 200 Hz
    }
    if (probe < 1000000) {
        return 50000; // 5000 .. 10000 Hz: 500 Hz
    }
    return 100000; // 10000 .. 20000 Hz: 1000 Hz
}

// Strictly linear 3-gear X4 quadrature encoder scaling (96 steps = 360 deg; zero velocity accel):
//   Fine (Hold OCT-)   : ~63 cents/turn continuous audio (~0.66 cents/step, 0.05 Hz .. 20 kHz)
//   Standard           : whole-number Hz detents only (1 Hz .. 20 kHz, ~5.17 turns)
//   Coarse (Hold OCT+) : ~1.35 turns full 18.6-octave continuous sweep (0.05 Hz <-> 20 kHz)
template <typename AccumInt>
inline void adjustVoiceFrequency(VoiceParams& vp, int32_t ticks, KnobRate rate,
                                 AccumInt& accum) noexcept {
    if (ticks == 0) {
        return;
    }
    if (rate != KnobRate::Standard) {
        accum = static_cast<AccumInt>(0);
        const float steps = static_cast<float>(ticks);
        const float octPerStep = (rate == KnobRate::Fine) ? 0.00055f : 0.14500f;
        const float nextHz = vp.frequencyHz * fastExp2(steps * octPerStep);
        vp.frequencyHz = clampf(nextHz, kAudioFreqMinHz, kAudioFreqMaxHz);
        return;
    }

    constexpr int32_t kDetentThreshold = 4;
    constexpr int32_t kStdMinCHz = 100;     // 1 Hz whole-number floor in Standard
    constexpr int32_t kStdMaxCHz = 2000000; // 20,000 Hz ceiling

    int32_t cHz = static_cast<int32_t>(
        clampf(vp.frequencyHz, kAudioFreqMinHz, kAudioFreqMaxHz) * 100.0f + 0.5f);
    int32_t acc = static_cast<int32_t>(accum);
    if ((ticks > 0 && acc < 0) || (ticks < 0 && acc > 0)) {
        acc = 0;
    }
    acc += ticks;
    const int32_t steps = acc / kDetentThreshold;
    if (steps == 0) {
        if ((cHz <= kStdMinCHz && acc < 0) || (cHz >= kStdMaxCHz && acc > 0)) {
            acc = 0;
        }
        accum = static_cast<AccumInt>(acc);
        return;
    }
    acc -= steps * kDetentThreshold;
    const int32_t dir = (steps > 0) ? 1 : -1;
    const int32_t count = (steps > 0) ? steps : -steps;
    bool crossedIntoWholeRange = false;
    for (int32_t i = 0; i < count; ++i) {
        if (dir > 0) {
            if (cHz < kStdMinCHz) {
                cHz = kStdMinCHz;
            } else {
                const int32_t step = voiceFreqStepCentiHz(cHz, 1);
                cHz = ((cHz / step) + 1) * step;
            }
            crossedIntoWholeRange = true;
            if (cHz >= kStdMaxCHz) {
                cHz = kStdMaxCHz;
                if (acc > 0) {
                    acc = 0;
                }
                break;
            }
        } else {
            if (cHz < kStdMinCHz) {
                if (acc < 0) {
                    acc = 0;
                }
                break;
            }
            if (cHz == kStdMinCHz) {
                cHz = kStdMinCHz;
                crossedIntoWholeRange = true;
                if (acc < 0) {
                    acc = 0;
                }
                break;
            }
            const int32_t step = voiceFreqStepCentiHz(cHz, -1);
            const int32_t rem = cHz % step;
            cHz = (rem == 0) ? (cHz - step) : (cHz - rem);
            crossedIntoWholeRange = true;
            if (cHz <= kStdMinCHz) {
                cHz = kStdMinCHz;
                if (acc < 0) {
                    acc = 0;
                }
                break;
            }
        }
    }
    accum = static_cast<AccumInt>(acc);
    if (crossedIntoWholeRange && cHz >= kStdMinCHz) {
        vp.frequencyHz = static_cast<float>(cHz / 100);
    }
}

inline float adjustFilterCutoff(float currentHz, int32_t ticks, KnobRate rate) noexcept {
    const float octPerStep =
        (rate == KnobRate::Fine) ? 0.00250f : ((rate == KnobRate::Coarse) ? 0.10800f : 0.03650f);
    const float octDelta = static_cast<float>(ticks) * octPerStep;
    return clampf(currentHz * fastExp2(octDelta), kFilterCutoffMinHz, kFilterCutoffMaxHz);
}

// Step size in milliHz for one physical encoder detent (4 X4 quadrature ticks).
// Every band boundary is a common multiple of its adjacent step sizes so stepping CW and CCW
// across boundaries is 100% reversible and every LFO lands on exact integer and clean decimal
// rates regardless of its initial preset frequency.
inline int32_t lfoRateStepMilliHz(int32_t mHz, int32_t dir, KnobRate rate) noexcept {
    const int32_t probe = (dir < 0) ? (mHz - 1) : mHz;
    if (rate == KnobRate::Fine) {
        if (probe < 1000) {
            return 10; // 0.01 .. 1.00 Hz: 0.01 Hz
        }
        if (probe < 5000) {
            return 50; // 1.00 .. 5.00 Hz: 0.05 Hz
        }
        if (probe < 20000) {
            return 100; // 5.0 .. 20.0 Hz: 0.10 Hz
        }
        if (probe < 50000) {
            return 500; // 20 .. 50 Hz: 0.50 Hz
        }
        if (probe < 200000) {
            return 1000; // 50 .. 200 Hz: 1.0 Hz
        }
        if (probe < 500000) {
            return 5000; // 200 .. 500 Hz: 5.0 Hz
        }
        return 10000; // 500 .. 2000 Hz: 10 Hz
    }
    if (rate == KnobRate::Coarse) {
        if (probe < 100) {
            return 50; // 0.01 .. 0.10 Hz: 0.05 Hz
        }
        if (probe < 500) {
            return 100; // 0.10 .. 0.50 Hz: 0.10 Hz
        }
        if (probe < 2000) {
            return 500; // 0.50 .. 2.00 Hz: 0.50 Hz
        }
        if (probe < 5000) {
            return 1000; // 2.0 .. 5.0 Hz: 1.0 Hz
        }
        if (probe < 10000) {
            return 2500; // 5.0 .. 10.0 Hz: 2.5 Hz
        }
        if (probe < 20000) {
            return 5000; // 10 .. 20 Hz: 5.0 Hz
        }
        if (probe < 50000) {
            return 10000; // 20 .. 50 Hz: 10 Hz
        }
        if (probe < 100000) {
            return 25000; // 50 .. 100 Hz: 25 Hz
        }
        if (probe < 200000) {
            return 50000; // 100 .. 200 Hz: 50 Hz
        }
        if (probe < 500000) {
            return 100000; // 200 .. 500 Hz: 100 Hz
        }
        if (probe < 1000000) {
            return 250000; // 500 .. 1000 Hz: 250 Hz
        }
        return 500000; // 1000 .. 2000 Hz: 500 Hz
    }
    if (probe < 100) {
        return 10; // 0.01 .. 0.10 Hz: 0.01 Hz
    }
    if (probe < 500) {
        return 50; // 0.10 .. 0.50 Hz: 0.05 Hz
    }
    if (probe < 2000) {
        return 100; // 0.50 .. 2.00 Hz: 0.10 Hz
    }
    if (probe < 5000) {
        return 200; // 2.00 .. 5.00 Hz: 0.20 Hz
    }
    if (probe < 10000) {
        return 500; // 5.0 .. 10.0 Hz: 0.50 Hz
    }
    if (probe < 20000) {
        return 1000; // 10 .. 20 Hz: 1.0 Hz
    }
    if (probe < 50000) {
        return 2000; // 20 .. 50 Hz: 2.0 Hz
    }
    if (probe < 100000) {
        return 5000; // 50 .. 100 Hz: 5.0 Hz
    }
    if (probe < 200000) {
        return 10000; // 100 .. 200 Hz: 10 Hz
    }
    if (probe < 500000) {
        return 25000; // 200 .. 500 Hz: 25 Hz
    }
    if (probe < 1000000) {
        return 50000; // 500 .. 1000 Hz: 50 Hz
    }
    return 100000; // 1000 .. 2000 Hz: 100 Hz
}

template <typename AccumInt>
inline float adjustLfoRate(float currentHz, int32_t ticks, KnobRate rate,
                           AccumInt& accum) noexcept {
    constexpr int32_t kDetentThreshold = 4;
    constexpr int32_t kMinMHz = 10;      // 0.01 Hz
    constexpr int32_t kMaxMHz = 2000000; // 2000.0 Hz

    int32_t mHz =
        static_cast<int32_t>(clampf(currentHz, kLfoFreqMinHz, kLfoFreqMaxHz) * 1000.0f + 0.5f);
    int32_t acc = static_cast<int32_t>(accum);
    if ((ticks > 0 && acc < 0) || (ticks < 0 && acc > 0)) {
        acc = 0;
    }
    acc += ticks;
    const int32_t steps = acc / kDetentThreshold;
    if (steps == 0) {
        if ((mHz <= kMinMHz && acc < 0) || (mHz >= kMaxMHz && acc > 0)) {
            acc = 0;
        }
        accum = static_cast<AccumInt>(acc);
        return clampf(currentHz, kLfoFreqMinHz, kLfoFreqMaxHz);
    }
    acc -= steps * kDetentThreshold;
    const int32_t dir = (steps > 0) ? 1 : -1;
    const int32_t count = (steps > 0) ? steps : -steps;
    for (int32_t i = 0; i < count; ++i) {
        const int32_t step = lfoRateStepMilliHz(mHz, dir, rate);
        if (dir > 0) {
            mHz = ((mHz / step) + 1) * step;
            if (mHz >= kMaxMHz) {
                mHz = kMaxMHz;
                if (acc > 0) {
                    acc = 0;
                }
                break;
            }
        } else {
            const int32_t rem = mHz % step;
            mHz = (rem == 0) ? (mHz - step) : (mHz - rem);
            if (mHz <= kMinMHz) {
                mHz = kMinMHz;
                if (acc < 0) {
                    acc = 0;
                }
                break;
            }
        }
    }
    accum = static_cast<AccumInt>(acc);
    return clampf(static_cast<float>(mHz) * 0.001f, kLfoFreqMinHz, kLfoFreqMaxHz);
}

inline float adjustLinear01(float current, int32_t ticks, KnobRate rate, float lo = 0.0f,
                            float hi = 1.0f) noexcept {
    const float stepFrac =
        (rate == KnobRate::Fine) ? 0.00090f : ((rate == KnobRate::Coarse) ? 0.00800f : 0.00420f);
    const float span = hi - lo;
    const float delta = static_cast<float>(ticks) * stepFrac * span;
    return clampf(current + delta, lo, hi);
}

// 3-gear logarithmic Master Tempo scaling on ALGORITHM in RHYTHM LAB (20 -> 3,000 BPM = 7.23 oct):
//   Fine (Hold OCT-)   : ~0.058 oct/turn (~0.2 BPM/detent @ 120 BPM; ~0.72 cents/tick @ audio rate)
//   Standard           : 2.00 oct/turn (1 semitone/detent; ~3.6 turns across 20 -> 3,000 BPM)
//   Coarse (Hold OCT+) : 6.00 oct/turn (3 semitones/detent; ~1.2 turns across 20 -> 3,000 BPM)
inline float adjustClockBpm(float currentBpm, int32_t ticks, KnobRate rate) noexcept {
    const float octPerStep =
        (rate == KnobRate::Fine) ? 0.00060f : ((rate == KnobRate::Coarse) ? 0.06250f : 0.02083333f);
    const float nextBpm = currentBpm * fastExp2(static_cast<float>(ticks) * octPerStep);
    return clampf(nextBpm, kMinInternalClockBpm, kMaxInternalClockBpm);
}

// Normalized [0, 1] log-octave position across [kMinInternalClockBpm, kMaxInternalClockBpm]
inline float normalizeClockBpmLog01(float bpm) noexcept {
    constexpr float kLogMin = 4.32192809f;                            // log2(20.0f)
    constexpr float kInvLogSpan = 1.0f / (11.5507468f - 4.32192809f); // 1 / log2(3000 / 20)
    const float clamped = clampf(bpm, kMinInternalClockBpm, kMaxInternalClockBpm);
    return clampf((fastLog2(clamped) - kLogMin) * kInvLogSpan, 0.0f, 1.0f);
}

// Piecewise logarithmic oscillator horizontal gauge calibration:
// Compresses the 8.64-octave subsonic band [0.05 Hz .. 20 Hz] into the leftmost 16% of the track
// (well under a quarter of the bar) while devoting the upper 84% [0.16 .. 1.00] to the audible
// [20 Hz .. 20 kHz] range (~330 Hz at center 50%).
inline float normalizeOscFreqIndicator01(float hz) noexcept {
    constexpr float kSubKneeHz = 20.0f;
    constexpr float kSubKneeNorm = 0.16f;
    constexpr float kLogMin = cxLog2Pos(kAudioFreqMinHz); // -4.32192809f
    constexpr float kLogKnee = cxLog2Pos(kSubKneeHz);     // +4.32192809f
    constexpr float kLogMax = cxLog2Pos(kAudioFreqMaxHz); // +14.2877124f
    const float clamped = clampf(hz, kAudioFreqMinHz, kAudioFreqMaxHz);
    const float logHz = fastLog2(clamped);
    if (clamped <= kSubKneeHz) {
        return clampf((logHz - kLogMin) * (kSubKneeNorm / (kLogKnee - kLogMin)), 0.0f,
                      kSubKneeNorm);
    }
    return clampf(kSubKneeNorm +
                      (logHz - kLogKnee) * ((1.0f - kSubKneeNorm) / (kLogMax - kLogKnee)),
                  kSubKneeNorm, 1.0f);
}

// Discrete notched encoder stepper: always 1 item per physical detent (4 X4 quadrature ticks)
// across Fine, Standard, and Coarse gears, with zero-windup clamping at [0, maxVal].
// Performs arithmetic in `int32_t` before storing the [-3, +3] sub-detent remainder so `int8_t`
// accumulators never overflow regardless of `ticks` magnitude.
template <typename AccumInt>
inline int32_t stepClampedDetent(int32_t currentVal, int32_t maxVal, int32_t ticks, KnobRate rate,
                                 AccumInt& accum) noexcept {
    (void)rate;
    constexpr int32_t kDetentThreshold = 4;
    int32_t acc = static_cast<int32_t>(accum);
    if ((ticks > 0 && acc < 0) || (ticks < 0 && acc > 0)) {
        acc = 0;
    }
    acc += ticks;
    const int32_t steps = acc / kDetentThreshold;
    if (steps == 0) {
        if ((currentVal <= 0 && acc < 0) || (currentVal >= maxVal && acc > 0)) {
            acc = 0;
        }
        accum = static_cast<AccumInt>(acc);
        return currentVal;
    }
    acc -= steps * kDetentThreshold;
    int32_t next = currentVal + steps;
    if (next <= 0) {
        next = 0;
        if (acc < 0) {
            acc = 0;
        }
    } else if (next >= maxVal) {
        next = maxVal;
        if (acc > 0) {
            acc = 0;
        }
    }
    accum = static_cast<AccumInt>(acc);
    return next;
}

template <typename AccumInt>
inline void applyHomeKnobDelta(HomeTarget target, VoiceParams& vp, int32_t ticks, KnobRate rate,
                               AccumInt& freqAccum) noexcept {
    switch (target) {
    case HomeTarget::Width:
        vp.pulseWidth = adjustLinear01(vp.pulseWidth, ticks, rate, kPulseWidthMin, kPulseWidthMax);
        break;
    case HomeTarget::Drift:
        vp.drift = adjustLinear01(vp.drift, ticks, rate, 0.0f, 1.0f);
        break;
    case HomeTarget::Frequency:
    case HomeTarget::Count:
        adjustVoiceFrequency(vp, ticks, rate, freqAccum);
        break;
    }
}

inline void applyVoiceLevelKnobDelta(VoiceParams& vp, int32_t ticks, KnobRate rate) noexcept {
    if (vp.muted) {
        if (ticks > 0) {
            vp.muted = false;
            vp.amplitude = adjustLinear01(0.0f, ticks, rate, 0.0f, 1.0f);
        }
    } else {
        const float nextAmp = adjustLinear01(vp.amplitude, ticks, rate, 0.0f, 1.0f);
        const bool lfoAmpActive = (vp.lfoTarget == LfoTarget::Amplitude && vp.lfoDepth > 1.0e-4f) ||
                                  (vp.lfoBTarget == LfoTarget::Amplitude && vp.lfoBDepth > 1.0e-4f);
        if (nextAmp <= 1.0e-4f && !lfoAmpActive) {
            vp.amplitude = 0.0f;
            vp.muted = true;
        } else {
            vp.amplitude = nextAmp;
        }
    }
}

inline void applyVoiceFilterKnobDelta(VoiceParams& vp, uint8_t knobIdx, int32_t ticks,
                                      KnobRate rate) noexcept {
    if (knobIdx == 0u) {
        vp.hpCutoffHz = adjustFilterCutoff(vp.hpCutoffHz, ticks, rate);
    } else if (knobIdx == 1u) {
        vp.hpResonance = adjustLinear01(vp.hpResonance, ticks, rate, 0.0f, 1.0f);
    } else if (knobIdx == 2u) {
        vp.lpCutoffHz = adjustFilterCutoff(vp.lpCutoffHz, ticks, rate);
    } else {
        vp.lpResonance = adjustLinear01(vp.lpResonance, ticks, rate, 0.0f, 1.0f);
    }
}

template <typename AccumInt>
inline void applyVoiceLfoKnobDelta(VoiceParams& vp, size_t subIdx, uint8_t knobIdx, int32_t ticks,
                                   KnobRate rate, AccumInt& targetTickAccum,
                                   AccumInt& rateTickAccum) noexcept {
    if (knobIdx == 0u) {
        LfoTarget& tgtRef = lfoSlotTargetRef(vp, subIdx);
        const int32_t maxTgt =
            static_cast<int32_t>((subIdx == 0u) ? kNumLfoATargets : kNumLfoBTargets) - 1;
        tgtRef = static_cast<LfoTarget>(
            stepClampedDetent(static_cast<int32_t>(tgtRef), maxTgt, ticks, rate, targetTickAccum));
    } else if (knobIdx == 1u) {
        lfoSlotShapeRef(vp, subIdx) =
            adjustLinear01(lfoSlotShape(vp, subIdx), ticks, rate, 0.0f, 1.0f);
    } else if (knobIdx == 2u) {
        lfoSlotRateHzRef(vp, subIdx) =
            adjustLfoRate(lfoSlotRateHz(vp, subIdx), ticks, rate, rateTickAccum);
    } else {
        lfoSlotDepthRef(vp, subIdx) =
            adjustLinear01(lfoSlotDepth(vp, subIdx), ticks, rate, 0.0f, 1.0f);
    }
}

inline void toggleVoiceMuteGate(VoiceParams& vp) noexcept {
    const bool lfoAmpActive =
        ((vp.lfoTarget == LfoTarget::Amplitude) && (vp.lfoDepth > kSilentAmpThreshold)) ||
        ((vp.lfoBTarget == LfoTarget::Amplitude) && (vp.lfoBDepth > kSilentAmpThreshold));
    if (!vp.muted && vp.amplitude <= kSilentAmpThreshold && !lfoAmpActive) {
        vp.amplitude = kDefaultVoiceAmp;
    } else {
        vp.muted = !vp.muted;
        if (!vp.muted && vp.amplitude <= 0.01f && !lfoAmpActive) {
            vp.amplitude = kDefaultVoiceAmp;
        }
    }
}

} // namespace ruido
