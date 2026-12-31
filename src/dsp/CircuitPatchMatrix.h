#pragma once

#include "core/Config.h"
#include "core/DspMath.h"
#include "core/LfoMath.h"
#include "dsp/SallenKeyFilter.h"
#include "dsp/SchmittOscillatorBank.h"
#include "dsp/VoiceFilterCoProcessor.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace ruido {

// 4x-oversampled (176.472 kHz) CMOS breadboard / West-Coast circuit-bend stages invoked around
// SchmittOscillatorBank and Ms20DualFilter on Core 1. Zero keyboard or UI coupling.

struct VoiceCrushState {
    uint32_t snhPhase = 0u;
    float heldSample = 0.0f;
    float capSample = 0.0f;
    uint8_t divCounter = 0u;
};

// 1. FOLD: 1.0x -> 6.2x West-Coast Serge sinusoidal wavefolder tapped off the CD40106 cap ramp.
RUIDO_ALWAYS_INLINE float evalWavefoldSineFast(float cycles) noexcept {
    // Bounded positive phase shift (+4.25f) fuses `wrapLfoPhase01` + `evalAnalogSine`'s +0.25f
    // quarter-cycle offset into a single branchless `itof(ftoi(qRaw))` wrap across [-3.5, +3.5].
    const float qRaw = clampf(cycles, -3.5f, 3.5f) + 4.25f;
    const float q = qRaw - static_cast<float>(static_cast<int32_t>(qRaw));
    const float u = 1.0f - 4.0f * absf(q - 0.5f);
    const float u2 = u * u;
    const float s = u * (1.57079633f + u2 * (-0.64596410f + u2 * (0.07953921f - 0.00437144f * u2)));
    const float s2 = s * s;
    return clampf(s * (1.0886366f - 0.0886366f * s2), -1.0f, 1.0f);
}

// 2. Unified 4x-oversampled (`176.472 kHz`) pre-filter Circuit Lab span post-processor
//    (`Cross-Pin XOR`, `Wavefold`, `CD4040 Sub-XOR`, and `Ring/XOR` matrix) operating directly on
//    the fast `SchmittOscillatorBank::processSpan4x` output buffers!
inline uint8_t computeCircuitCore1LoadTier(const std::array<float, kNumOscillators>& xmodDepths,
                                           const std::array<float, kNumOscillators>& foldDepths,
                                           const std::array<float, kNumOscillators>& crushDepths,
                                           bool anyRing, float hardSync) noexcept {
    uint8_t load = (anyRing ? 1u : 0u) + ((hardSync > 1.0e-4f) ? 1u : 0u);
    for (size_t v = 0u; v < kNumOscillators; ++v) {
        if (xmodDepths[v] > 1.0e-4f) {
            ++load;
        }
        if (foldDepths[v] > 1.0e-4f) {
            load = static_cast<uint8_t>(load + 2u);
        }
        if (crushDepths[v] > 1.0e-4f) {
            ++load;
        }
    }
    return (load >= 6u) ? 2u : ((load >= 3u) ? 1u : 0u);
}

inline void prepareCircuitPatchMasks(const std::array<float, kNumOscillators>& xmodDepths,
                                     const std::array<float, kNumOscillators>& foldDepths,
                                     bool anyXmod, bool anyFold,
                                     std::array<float, kNumOscillators>& outXmodOctSpan,
                                     uint8_t& outXmodMask, uint8_t& outNeedCapMask) noexcept {
    outXmodMask = 0u;
    outNeedCapMask = 0u;
    if (anyXmod) {
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            const float xd = clampf(xmodDepths[v], 0.0f, 1.0f);
            if (xd > 1.0e-4f) {
                outXmodOctSpan[v] = 3.2f * xd * (0.25f + 0.75f * xd);
                outXmodMask |= static_cast<uint8_t>(1u << v);
                outNeedCapMask |= static_cast<uint8_t>(1u << ((v + 1u) & 3u));
            } else {
                outXmodOctSpan[v] = 0.0f;
            }
        }
    }
    if (anyFold) {
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            if (foldDepths[v] > 1.0e-4f) {
                outNeedCapMask |= static_cast<uint8_t>(1u << v);
            }
        }
    }
}

RUIDO_NOINLINE inline void applyCircuitPatchPreFilterSlow4x(
    std::array<std::array<float, kOversampleFactor>, kMaxFilterSpanFrames>* __restrict spanSub,
    const SchmittOscillatorBank::CapRampSpan* __restrict capRamp,
    const uint16_t* __restrict subRising4x,
    const std::array<uint8_t, kNumOscillators>& risingCounts, size_t chunk, bool anyXmod,
    bool anyFold, bool anyCrush, bool anyRing, float ringModMix,
    const std::array<float, kNumOscillators>& xmodDepths,
    const std::array<float, kNumOscillators>& foldDepths,
    const std::array<float, kNumOscillators>& crushDepths,
    std::array<VoiceCrushState, kNumOscillators>& crushStates) noexcept {
    const size_t total4x = chunk * kOversampleFactor;
    const bool fuseXmodIntoCrush = anyXmod && anyCrush && !anyFold && (capRamp != nullptr);

    if (anyXmod && !fuseXmodIntoCrush && capRamp != nullptr) {
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            const float xd = clampf(xmodDepths[v], 0.0f, 1.0f);
            if (xd <= 1.0e-4f) {
                continue;
            }
            const float tearMix = 0.58f * xd;
            const float dryMix = 1.0f - tearMix;
            float* __restrict smp = spanSub[v][0].data();
            const float* __restrict nbrCap = capRamp[(v + 1u) & 3u][0].data();
            for (size_t idx = 0u; idx < total4x; ++idx) {
                const float s = smp[idx];
                const float xorTear = clampf(s * nbrCap[idx] * 1.35f, -1.15f, 1.15f);
                smp[idx] = s * dryMix + xorTear * tearMix;
            }
        }
    }

    if (anyFold && capRamp != nullptr) {
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            const float fd = clampf(foldDepths[v], 0.0f, 1.0f);
            if (fd <= 1.0e-4f) {
                continue;
            }
            const float fGain = 0.25f * computeWavefoldStages(fd);
            const float asymScale = 0.05f * fd;
            const float fMix = smoothstep01(fd * 2.4f);
            const float dryMix = 1.0f - fMix;
            const float wetGain = 1.12f * fMix;
            float* __restrict smp = spanSub[v][0].data();
            const float* __restrict ownCap = capRamp[v][0].data();
            for (size_t idx = 0u; idx < total4x; ++idx) {
                const float s = smp[idx];
                const float folded =
                    evalWavefoldSineFast(ownCap[idx] * fGain + asymScale * clampf(s, -1.0f, 1.0f));
                smp[idx] = s * dryMix + folded * wetGain;
            }
        }
    }

    if (anyCrush) {
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            const float xd = fuseXmodIntoCrush ? clampf(xmodDepths[v], 0.0f, 1.0f) : 0.0f;
            const bool vHasXmod = (xd > 1.0e-4f);
            const float xmTear = 0.58f * xd;
            const float xmDry = 1.0f - xmTear;
            const float* __restrict nbrCap = vHasXmod ? capRamp[(v + 1u) & 3u][0].data() : nullptr;

            const float cd = clampf(crushDepths[v], 0.0f, 1.0f);
            if (cd <= 1.0e-4f) {
                if (vHasXmod) {
                    float* __restrict smp = spanSub[v][0].data();
                    for (size_t idx = 0u; idx < total4x; ++idx) {
                        const float s = smp[idx];
                        const float xorTear = clampf(s * nbrCap[idx] * 1.35f, -1.15f, 1.15f);
                        smp[idx] = s * xmDry + xorTear * xmTear;
                    }
                }
                crushStates[v].divCounter =
                    static_cast<uint8_t>((crushStates[v].divCounter + risingCounts[v]) & 7u);
                continue;
            }
            const float subMix = 0.76f * smoothstep01(cd * 1.7f);
            const float dryMix = 1.0f - subMix;
            const float c2 = 0.32f * cd;
            const float c3 = 0.28f * cd * cd;
            const float gPos = 0.58f + c3;
            const float gNeg = 0.58f - c3;
            const bool noOuterClamp = (1.1f * gPos + c2 <= 1.15f);
            const float lutScale = noOuterClamp ? subMix : 1.0f;
            const float gPosS = gPos * lutScale;
            const float gNegS = gNeg * lutScale;
            const float c2S = c2 * lutScale;
            const std::array<float, 8> xorGainLut = {
                gNegS, -gNegS, gNegS, -gNegS, gPosS, -gPosS, gPosS, -gPosS,
            };
            const std::array<float, 8> biasLut = {
                -c2S, -c2S, c2S, c2S, -c2S, -c2S, c2S, c2S,
            };
            uint8_t cnt = static_cast<uint8_t>(crushStates[v].divCounter & 7u);
            if (risingCounts[v] == 0u) {
                const float g = xorGainLut[cnt];
                const float b = biasLut[cnt];
                float* __restrict smp = spanSub[v][0].data();
                if (noOuterClamp) {
                    if (vHasXmod) {
                        for (size_t idx = 0u; idx < total4x; ++idx) {
                            const float s0 = smp[idx];
                            const float raw =
                                s0 * xmDry +
                                clampf(s0 * nbrCap[idx] * 1.35f, -1.15f, 1.15f) * xmTear;
                            smp[idx] = raw * dryMix + clampf(raw, -1.1f, 1.1f) * g + b;
                        }
                    } else {
                        for (size_t idx = 0u; idx < total4x; ++idx) {
                            const float raw = smp[idx];
                            smp[idx] = raw * dryMix + clampf(raw, -1.1f, 1.1f) * g + b;
                        }
                    }
                } else {
                    for (size_t idx = 0u; idx < total4x; ++idx) {
                        float raw = smp[idx];
                        if (vHasXmod) {
                            raw = raw * xmDry +
                                  clampf(raw * nbrCap[idx] * 1.35f, -1.15f, 1.15f) * xmTear;
                        }
                        const float s = clampf(raw, -1.1f, 1.1f);
                        const float cascade = clampf(s * g + b, -1.15f, 1.15f);
                        smp[idx] = raw * dryMix + cascade * subMix;
                    }
                }
            } else {
                for (size_t k = 0u; k < chunk; ++k) {
                    const uint16_t r16 = subRising4x[k];
                    auto& dst4 = spanSub[v][k];
                    const size_t base4x = k * kOversampleFactor;
                    if (((r16 >> v) & 0x1111u) == 0u) {
                        const float g = xorGainLut[cnt];
                        const float b = biasLut[cnt];
                        if (noOuterClamp) {
                            for (size_t sub = 0u; sub < kOversampleFactor; ++sub) {
                                float raw = dst4[sub];
                                if (vHasXmod) {
                                    raw = raw * xmDry + clampf(raw * nbrCap[base4x + sub] * 1.35f,
                                                               -1.15f, 1.15f) *
                                                            xmTear;
                                }
                                dst4[sub] = raw * dryMix + clampf(raw, -1.1f, 1.1f) * g + b;
                            }
                        } else {
                            for (size_t sub = 0u; sub < kOversampleFactor; ++sub) {
                                float raw = dst4[sub];
                                if (vHasXmod) {
                                    raw = raw * xmDry + clampf(raw * nbrCap[base4x + sub] * 1.35f,
                                                               -1.15f, 1.15f) *
                                                            xmTear;
                                }
                                const float s = clampf(raw, -1.1f, 1.1f);
                                const float cascade = clampf(s * g + b, -1.15f, 1.15f);
                                dst4[sub] = raw * dryMix + cascade * subMix;
                            }
                        }
                    } else {
                        for (size_t sub = 0u; sub < kOversampleFactor; ++sub) {
                            cnt = static_cast<uint8_t>((cnt + ((r16 >> (sub * 4u + v)) & 1u)) & 7u);
                            float raw = dst4[sub];
                            if (vHasXmod) {
                                raw = raw * xmDry +
                                      clampf(raw * nbrCap[base4x + sub] * 1.35f, -1.15f, 1.15f) *
                                          xmTear;
                            }
                            const float s = clampf(raw, -1.1f, 1.1f);
                            if (noOuterClamp) {
                                dst4[sub] = raw * dryMix + s * xorGainLut[cnt] + biasLut[cnt];
                            } else {
                                dst4[sub] =
                                    raw * dryMix +
                                    clampf(s * xorGainLut[cnt] + biasLut[cnt], -1.15f, 1.15f) *
                                        subMix;
                            }
                        }
                    }
                }
            }
            crushStates[v].divCounter = cnt;
        }
    } else {
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            crushStates[v].divCounter =
                static_cast<uint8_t>((crushStates[v].divCounter + risingCounts[v]) & 7u);
        }
    }

    if (anyRing) {
        const float mix = clampf(ringModMix, 0.0f, 1.0f);
        if (mix > 1.0e-4f) {
            const float dry = 1.0f - mix;
            float* __restrict p0 = spanSub[0][0].data();
            float* __restrict p1 = spanSub[1][0].data();
            float* __restrict p2 = spanSub[2][0].data();
            float* __restrict p3 = spanSub[3][0].data();
            for (size_t idx = 0u; idx < total4x; ++idx) {
                const float s0 = p0[idx];
                const float s1 = p1[idx];
                const float s2 = p2[idx];
                const float s3 = p3[idx];
                p0[idx] = s0 * dry + clampf(s0 * s1, -1.25f, 1.25f) * mix;
                p1[idx] = s1 * dry + clampf(s1 * s2, -1.25f, 1.25f) * mix;
                p2[idx] = s2 * dry + clampf(s2 * s3, -1.25f, 1.25f) * mix;
                p3[idx] = s3 * dry + clampf(s3 * s0, -1.25f, 1.25f) * mix;
            }
        }
    }
}

inline void applyCircuitPatchPreFilterSpan4x(
    std::array<std::array<float, kOversampleFactor>, kMaxFilterSpanFrames>* __restrict spanSub,
    const SchmittOscillatorBank::CapRampSpan* __restrict capRamp,
    const uint16_t* __restrict subRising4x,
    const std::array<uint8_t, kNumOscillators>& risingCounts, size_t chunk, bool anyXmod,
    bool anyFold, bool anyCrush, bool anyRing, float ringModMix,
    const std::array<float, kNumOscillators>& xmodDepths,
    const std::array<float, kNumOscillators>& foldDepths,
    const std::array<float, kNumOscillators>& crushDepths,
    std::array<VoiceCrushState, kNumOscillators>& crushStates) noexcept {
    if (!anyXmod && !anyFold && !anyCrush && !anyRing) {
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            crushStates[v].divCounter =
                static_cast<uint8_t>((crushStates[v].divCounter + risingCounts[v]) & 7u);
        }
        return;
    }
    applyCircuitPatchPreFilterSlow4x(spanSub, capRamp, subRising4x, risingCounts, chunk, anyXmod,
                                     anyFold, anyCrush, anyRing, ringModMix, xmodDepths, foldDepths,
                                     crushDepths, crushStates);
}

// 3. CRUSH post-filter stage: CD4013 zero-order S&H clock decimator (16 kHz -> 165 Hz) + R-2R
//    stepped DAC rung quantizer capturing resonant Korg35 filter ringing before 4x->1x FIR.
//    Hoists per-voice S&H clock increment and R-2R step reciprocals across the full `chunk` span.
RUIDO_NOINLINE inline void
applySpanCrushPostFilter4x(VoiceFilterCoProcessor::VoiceSpanBuffer& spanSub, size_t chunk,
                           const std::array<float, kNumOscillators>& crushDepth,
                           float hzToOversampledPhaseU32,
                           std::array<VoiceCrushState, kNumOscillators>& st) noexcept {
    for (size_t v = 0u; v < kNumOscillators; ++v) {
        const float d = clampf(crushDepth[v], 0.0f, 1.0f);
        if (d <= 1.0e-4f) {
            st[v].snhPhase = 0u;
            const float rest = sanitizeState(spanSub[v][chunk - 1u][kOversampleFactor - 1u]);
            st[v].heldSample = rest;
            st[v].capSample = rest;
            continue;
        }
        const float snhHz = computeCrushClockHz(d);
        const float incF = snhHz * hzToOversampledPhaseU32;
        const uint32_t inc = (incF >= 1.0f) ? static_cast<uint32_t>(incF) : 1u;
        const float steps = 10.0f - 7.5f * d;
        const float invSteps = fastRecipPos(steps);
        const float wet = smoothstep01(d * 2.5f);
        const float dry = 1.0f - wet;
        const bool fullWet = (dry == 0.0f);

        float* __restrict smp = spanSub[v][0].data();
        const size_t total = chunk * kOversampleFactor;
        uint32_t phase = st[v].snhPhase;
        float held = st[v].heldSample;
        float heldWet = held * wet;
        float cap = st[v].capSample;
        size_t idx = 0u;
        while (idx + 4u <= total) {
            if (inc <= ((0xFFFFFFFFu - phase) >> 2u)) {
                phase += (inc << 2u);
                const float diff = held - cap;
                if (absf(diff) <= 1.0e-5f) {
                    cap = held;
                    if (fullWet) {
                        smp[idx] = held;
                        smp[idx + 1u] = held;
                        smp[idx + 2u] = held;
                        smp[idx + 3u] = held;
                    } else {
                        smp[idx] = smp[idx] * dry + heldWet;
                        smp[idx + 1u] = smp[idx + 1u] * dry + heldWet;
                        smp[idx + 2u] = smp[idx + 2u] * dry + heldWet;
                        smp[idx + 3u] = smp[idx + 3u] * dry + heldWet;
                    }
                } else if (fullWet) {
                    smp[idx] = cap + 0.24f * diff;
                    smp[idx + 1u] = cap + 0.4224f * diff;
                    smp[idx + 2u] = cap + 0.561024f * diff;
                    cap += 0.66637824f * diff;
                    smp[idx + 3u] = cap;
                } else {
                    const float c0 = cap + 0.24f * diff;
                    const float c1 = cap + 0.4224f * diff;
                    const float c2 = cap + 0.561024f * diff;
                    cap += 0.66637824f * diff;
                    smp[idx] = smp[idx] * dry + c0 * wet;
                    smp[idx + 1u] = smp[idx + 1u] * dry + c1 * wet;
                    smp[idx + 2u] = smp[idx + 2u] * dry + c2 * wet;
                    smp[idx + 3u] = smp[idx + 3u] * dry + cap * wet;
                }
                idx += 4u;
            } else {
                for (size_t sIdx = 0u; sIdx < 4u; ++sIdx, ++idx) {
                    const float raw = smp[idx];
                    const uint32_t prev = phase;
                    phase = prev + inc;
                    if (phase < prev) {
                        const float railClamped = clampf(raw, -1.35f, 1.35f) * steps;
                        const auto qInt = static_cast<int32_t>(
                            railClamped + ((railClamped >= 0.0f) ? 0.5f : -0.5f));
                        held = static_cast<float>(qInt) * invSteps;
                        heldWet = held * wet;
                    }
                    cap += 0.24f * (held - cap);
                    smp[idx] = fullWet ? cap : (raw * dry + cap * wet);
                }
            }
        }
        for (; idx < total; ++idx) {
            const float raw = smp[idx];
            const uint32_t prev = phase;
            phase = prev + inc;
            if (phase < prev) {
                const float railClamped = clampf(raw, -1.35f, 1.35f) * steps;
                const auto qInt =
                    static_cast<int32_t>(railClamped + ((railClamped >= 0.0f) ? 0.5f : -0.5f));
                held = static_cast<float>(qInt) * invSteps;
            }
            cap += 0.24f * (held - cap);
            smp[idx] = fullWet ? cap : (raw * dry + cap * wet);
        }
        st[v].snhPhase = phase;
        st[v].heldSample = held;
        st[v].capSample = sanitizeState(cap);
    }
}

} // namespace ruido
