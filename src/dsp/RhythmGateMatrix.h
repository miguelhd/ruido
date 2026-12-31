#pragma once

#include "core/Config.h"
#include "core/DspMath.h"
#include "core/LfoMath.h"
#include "core/ParameterSmoother.h"
#include "core/Parameters.h"
#include "core/RhythmMath.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace ruido {

// Core 1 audio-rate (44.118 kHz) master rhythm clock, clock dividers, 16-step Euclidean gates,
// free-speed stutter choppers, sidechain pump, round-robin chase, and percussive pluck envelopes.
struct RhythmClockState {
    uint32_t barPhaseU32 = 0u;
    float clockBpm = 120.0f;
    float warpedBar01 = 0.0f;
    std::array<uint8_t, kNumOscillators> voiceMode{0u, 0u, 0u, 0u};
    std::array<uint8_t, kNumOscillators> voiceParam{0u, 0u, 0u, 0u};
    // [0..7] = pump, chase, tempo, pluck, short, swing, pingPong, roll
    OnePoleSmootherBank<8> macroSmoothers{};
    OnePoleSmoother swingPanSmoother{};
    uint8_t lastResetSeq = 0u;
    bool pumpDouble = false;
    uint16_t lastMidiClockTickSeq = 0u;

    void init(float sampleRate, float slewSec) noexcept {
        barPhaseU32 = 0u;
        clockBpm = 120.0f;
        warpedBar01 = 0.0f;
        voiceMode = {0u, 0u, 0u, 0u};
        voiceParam = {0u, 0u, 0u, 0u};
        lastResetSeq = 0u;
        pumpDouble = false;
        lastMidiClockTickSeq = 0u;
        macroSmoothers.setTimeConstant(slewSec, sampleRate);
        for (size_t k = 0u; k < 8u; ++k) {
            macroSmoothers.snapChannel(k, 0.0f);
        }
        swingPanSmoother.init(0.0f, 0.0045f, sampleRate);
    }

    void updateTargets(const EngineControlState& state, bool snapImmediate) noexcept {
        clockBpm = clampf(state.global.clockBpm, kMinInternalClockBpm, kMaxInternalClockBpm);
        if (state.global.clockResetSeq != lastResetSeq) {
            lastResetSeq = state.global.clockResetSeq;
            barPhaseU32 = 0u;
        }
        if (state.global.midiClockTickSeq != lastMidiClockTickSeq) {
            lastMidiClockTickSeq = state.global.midiClockTickSeq;
            const uint32_t targetU32 = static_cast<uint32_t>(
                clampf(state.global.midiClockPhase01, 0.0f, 0.999999f) * 4294967296.0f);
            const int32_t errS32 = static_cast<int32_t>(targetU32 - barPhaseU32);
            if (snapImmediate || errS32 > 0x20000000 || errS32 < -0x20000000) {
                barPhaseU32 = targetU32;
            } else {
                barPhaseU32 += static_cast<uint32_t>(errS32 >> 2);
            }
        }
        voiceMode = state.keyMod.rhythmMode;
        voiceParam = state.keyMod.rhythmParam;
        pumpDouble = state.keyMod.rhythmPumpDouble;

        const std::array<float, 8> targets = {
            clampf(state.keyMod.rhythmPump, 0.0f, 1.0f),
            clampf(state.keyMod.rhythmChase, 0.0f, 1.0f),
            clampf(state.keyMod.rhythmTempo, 0.0f, 1.0f),
            clampf(state.keyMod.rhythmPluck, 0.0f, 1.0f),
            clampf(state.keyMod.rhythmShort, 0.0f, 1.0f),
            clampf(state.keyMod.rhythmSwing, 0.0f, 1.0f),
            clampf(state.keyMod.rhythmPingPong, 0.0f, 1.0f),
            clampf(state.keyMod.rhythmRoll, 0.0f, 1.0f),
        };

        if (snapImmediate) {
            for (size_t k = 0u; k < 8u; ++k) {
                macroSmoothers.snapChannel(k, targets[k]);
            }
            swingPanSmoother.snapTo(0.0f);
        } else {
            for (size_t k = 0u; k < 8u; ++k) {
                macroSmoothers.setTarget(k, targets[k]);
            }
        }
    }

    bool hasFastRhythm() const noexcept {
        const float tempo = (macroSmoothers.current(2u) > macroSmoothers.target(2u))
                                ? macroSmoothers.current(2u)
                                : macroSmoothers.target(2u);
        const float roll = (macroSmoothers.current(7u) > macroSmoothers.target(7u))
                               ? macroSmoothers.current(7u)
                               : macroSmoothers.target(7u);
        return (clockBpm * computeTempoMultiplier(tempo)) > 360.0f || roll > 0.25f;
    }
};

struct RhythmFrameResult {
    std::array<float, kNumOscillators> vcaGateTarget{1.0f, 1.0f, 1.0f, 1.0f};
    std::array<float, kNumOscillators> pluckEnv01{0.0f, 0.0f, 0.0f, 0.0f};
    float pluckDepth = 0.0f;
    float swingPanOffset = 0.0f;
    uint8_t gateMask = 0x0Fu;
};

inline RhythmFrameResult
stepRhythmSubBlock(RhythmClockState& rs, std::array<uint32_t, kNumOscillators>& stutterPhases,
                   const std::array<float, kNumOscillators>& stutterRatesHz,
                   const std::array<float, kNumOscillators>& stutterDepths, float hzToBasePhaseU32,
                   bool stasisFreeze, uint32_t stride) noexcept {
    RhythmFrameResult out{};

    const float pump = rs.macroSmoothers.nextN(0u, stride);
    const float chase = rs.macroSmoothers.nextN(1u, stride);
    const float tempo = rs.macroSmoothers.nextN(2u, stride);
    const float pluck = rs.macroSmoothers.nextN(3u, stride);
    const float shrt = rs.macroSmoothers.nextN(4u, stride);
    const float swing = rs.macroSmoothers.nextN(5u, stride);
    const float pingPong = rs.macroSmoothers.nextN(6u, stride);
    const float roll = rs.macroSmoothers.nextN(7u, stride);
    out.pluckDepth = pluck;

    // 1. Advance 4-beat bar clock (1 bar = 4 quarter-note beats = 240 / BPM seconds)
    const float effBpm = clampf(rs.clockBpm * computeTempoMultiplier(tempo), kMinInternalClockBpm,
                                kMaxEffectiveClockBpm);
    const float barHz = effBpm * (1.0f / 240.0f);
    if (!stasisFreeze && stride > 0u) {
        const auto barInc = static_cast<uint32_t>(barHz * hzToBasePhaseU32 + 0.5f);
        rs.barPhaseU32 += barInc * stride;
    }

    const float rawBar01 = static_cast<float>(rs.barPhaseU32) * (1.0f / 4294967296.0f);
    const bool anyVoiceMode =
        ((rs.voiceMode[0] | rs.voiceMode[1] | rs.voiceMode[2] | rs.voiceMode[3]) != 0u);
    const bool hasChase = (chase > 0.02f);
    const bool hasPump = (pump > 1.0e-4f);
    const bool hasRoll = (roll > 0.02f);
    const bool soloTopPulse = !anyVoiceMode && !hasChase && !hasPump &&
                              ((tempo > 1.0e-3f) || (pluck > 1.0e-3f) || (shrt > 1.0e-3f) ||
                               (swing > 1.0e-3f) || (pingPong > 1.0e-3f) || hasRoll);
    const float stut01 =
        (stutterDepths[0] > stutterDepths[1]) ? stutterDepths[0] : stutterDepths[1];
    const float stut23 =
        (stutterDepths[2] > stutterDepths[3]) ? stutterDepths[2] : stutterDepths[3];
    const float maxStut = (stut01 > stut23) ? stut01 : stut23;
    if (!anyVoiceMode && !hasChase && !hasPump && !soloTopPulse && maxStut <= 1.0e-4f &&
        swing <= 1.0e-4f && pingPong <= 1.0e-4f && rs.swingPanSmoother.current() == 0.0f) {
        rs.swingPanSmoother.setTarget(0.0f);
        rs.warpedBar01 = rawBar01;
        stutterPhases = {0x80000000u, 0x80000000u, 0x80000000u, 0x80000000u};
        return out;
    }

    const float bar01 = warpSwingBarPhase01(rawBar01, swing);
    rs.warpedBar01 = bar01;

    const float step16Scaled = bar01 * 16.0f;
    const auto step16Idx = static_cast<uint32_t>(step16Scaled);
    const uint8_t step16 = static_cast<uint8_t>(step16Idx & 15u);
    const float step16Frac = step16Scaled - static_cast<float>(step16Idx);

    // Pure PING-PONG alternating stereo bounce (decoupled from SHUFFLE timing groove!)
    const float panTarget =
        (pingPong > 1.0e-4f) ? (((step16 & 1u) != 0u ? 0.78f : -0.78f) * pingPong) : 0.0f;
    rs.swingPanSmoother.setTarget(panTarget);
    out.swingPanOffset = rs.swingPanSmoother.nextN(stride);

    // Gate duty: 50% standard -> 6% pinpoint click with SHORT (or 42% crisp ratchet on ROLL)
    const float baseDuty = 0.50f - 0.44f * shrt;
    const float rawEffDuty = (shrt > 0.02f) ? baseDuty : (baseDuty + 0.38f * pluck);
    const float effDuty =
        hasRoll ? clampf(rawEffDuty * (1.0f - 0.32f * roll), 0.12f, 0.65f) : rawEffDuty;
    const float rollCycles = (roll >= 0.72f) ? 64.0f : ((roll >= 0.38f) ? 32.0f : 16.0f);
    const float rollScaled = bar01 * rollCycles;
    const float rollSubFrac = rollScaled - static_cast<float>(static_cast<uint32_t>(rollScaled));

    // Optional CHASE step index (16th-note chase below 55% pressure, 32nd-note chase above 55%)
    const float chaseScaled = bar01 * ((chase >= 0.55f) ? 32.0f : 16.0f);
    const auto chaseStepIdx = static_cast<uint32_t>(chaseScaled);
    const uint8_t chaseVoice = static_cast<uint8_t>(chaseStepIdx & 3u);
    const float chaseFrac = chaseScaled - static_cast<float>(chaseStepIdx);

    // Optional PUMP sidechain gain (4-on-the-floor, or 8/bar double-time above 72% pressure)
    float pumpGain = 1.0f;
    bool pumpDucked = false;
    if (hasPump) {
        const float pumpScaled = bar01 * ((rs.pumpDouble || pump >= 0.72f) ? 8.0f : 4.0f);
        const float pumpFrac = pumpScaled - static_cast<float>(static_cast<uint32_t>(pumpScaled));
        const float swell = smoothstep01(pumpFrac * 1.22f);
        pumpGain = 1.0f - (0.95f * pump) * (1.0f - swell);
        pumpDucked = ((1.0f - swell) * pump > 0.52f);
    }

    for (uint8_t v = 0u; v < kNumOscillators; ++v) {
        auto mode = static_cast<VoiceRhythmMode>(rs.voiceMode[v]);
        const float rawStutDepth = clampf(stutterDepths[v], 0.0f, 1.0f);
        if (mode == VoiceRhythmMode::Off && !hasChase && !hasPump && !soloTopPulse &&
            rawStutDepth > 1.0e-4f) {
            mode = VoiceRhythmMode::Stutter;
        }
        bool hasGate = false;
        bool stepActive = true;
        const float gateDepth = rawStutDepth;
        float subFrac = 0.0f;

        if (mode == VoiceRhythmMode::Stutter) {
            hasGate = true;
            if (!stasisFreeze && stride > 0u) {
                const auto inc = static_cast<uint32_t>(stutterRatesHz[v] * hzToBasePhaseU32 + 0.5f);
                stutterPhases[v] += inc * stride;
            }
            subFrac = static_cast<float>(stutterPhases[v]) * (1.0f / 4294967296.0f);
        } else {
            stutterPhases[v] = 0x80000000u;
            if (mode == VoiceRhythmMode::Divide) {
                hasGate = true;
                const float cyc = kClockDivCyclesPerBar[rs.voiceParam[v] % kNumClockDivisions];
                const float divScaled = bar01 * cyc;
                subFrac = divScaled - static_cast<float>(static_cast<uint32_t>(divScaled));
            } else if (mode == VoiceRhythmMode::Euclid) {
                hasGate = true;
                const uint16_t mask16 = voiceEuclidMask16(v, rs.voiceParam[v]);
                stepActive = (((mask16 >> step16) & 1u) != 0u);
                subFrac = step16Frac;
            }
        }

        if (hasChase) {
            if (hasGate) {
                stepActive = stepActive && (chaseVoice == v);
            } else {
                hasGate = true;
                stepActive = (chaseVoice == v);
                subFrac = chaseFrac;
            }
        } else if (!hasGate && soloTopPulse) {
            hasGate = true;
            stepActive = true;
            subFrac = step16Frac;
        }
        if (hasRoll && hasGate) {
            subFrac = rollSubFrac;
        }

        float voiceGate = 1.0f;
        if (hasGate) {
            const bool gateOpen = stepActive && (subFrac < effDuty);
            if (!gateOpen) {
                out.gateMask &= static_cast<uint8_t>(~(1u << v));
                voiceGate = 1.0f - gateDepth;
            } else if (pluck > 1.0e-4f) {
                const float env = fastExpNeg(subFrac * (3.0f + 6.5f * pluck));
                out.pluckEnv01[v] = env;
                voiceGate = (1.0f - 0.88f * pluck) + 0.88f * pluck * env;
            }
        } else if (pumpDucked) {
            out.gateMask &= static_cast<uint8_t>(~(1u << v));
        }

        out.vcaGateTarget[v] = clampf(voiceGate * pumpGain, 0.0f, 1.0f);
    }

    return out;
}

inline RhythmFrameResult stepRhythmFrame(RhythmClockState& rs,
                                         std::array<uint32_t, kNumOscillators>& stutterPhases,
                                         const std::array<float, kNumOscillators>& stutterRatesHz,
                                         const std::array<float, kNumOscillators>& stutterDepths,
                                         float hzToBasePhaseU32, bool stasisFreeze) noexcept {
    return stepRhythmSubBlock(rs, stutterPhases, stutterRatesHz, stutterDepths, hzToBasePhaseU32,
                              stasisFreeze, 1u);
}

} // namespace ruido
