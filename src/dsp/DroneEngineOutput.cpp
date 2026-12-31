#include "core/DspMath.h"
#include "dsp/DroneEngine.h"

namespace ruido {

RUIDO_NOINLINE void DroneEngineCore::drainInFlightSpan() noexcept {
    if (hasInFlightSpan_) {
        InFlightFilterSpan& tail = spanMeta_[inFlightMetaIdx_ & 1u];
        finishInFlightFilterStage(tail);
        tail.valid = false;
        hasInFlightSpan_ = false;
    }
    streamSpanSlot_ = 0u;
}

RUIDO_NOINLINE void DroneEngineCore::finishInFlightFilterStage(InFlightFilterSpan& span) noexcept {
    if (!span.valid) {
        return;
    }
    if (span.coProcHandled && coProc_ != nullptr) {
        auto& spanSub = spanSub_[span.bufIdx & 1u];
        const auto& coeffs = spanCoeffs_[span.bufIdx & 1u];
        coProc_->finishBalanced4x(spanSub, filters_, coeffs);
    }
}

RUIDO_NOINLINE void
DroneEngineCore::launchSpanFilters(size_t bufIdx, size_t chunk,
                                   const std::array<float, kNumOscillators>& startGainL,
                                   const std::array<float, kNumOscillators>& endGainL,
                                   const std::array<float, kNumOscillators>& startGainR,
                                   const std::array<float, kNumOscillators>& endGainR,
                                   const std::array<float, kNumOscillators>& startScope,
                                   const std::array<float, kNumOscillators>& endScope,
                                   uint8_t c1LoadTier, bool& outCoProcHandled) noexcept {
    auto& spanSub = spanSub_[bufIdx & 1u];
    const auto& coeffs = spanCoeffs_[bufIdx & 1u];

    uint8_t activeMask = 0u;
    for (size_t v = 0u; v < kNumOscillators; ++v) {
        const uint8_t vBit = static_cast<uint8_t>(1u << v);
        const bool voiceActive = (endGainL[v] != 0.0f) || (endGainR[v] != 0.0f) ||
                                 (startGainL[v] != 0.0f) || (startGainR[v] != 0.0f) ||
                                 (endScope[v] != 0.0f) || (startScope[v] != 0.0f);
        if (voiceActive) {
            activeMask |= vBit;
            silentFilterMask_ = static_cast<uint8_t>(silentFilterMask_ & ~vBit);
        } else {
            if ((silentFilterMask_ & vBit) == 0u) {
                filters_[v].reset();
                silentFilterMask_ |= vBit;
            }
            for (size_t k = 0u; k < chunk; ++k) {
                spanSub[v][k] = {0.0f, 0.0f, 0.0f, 0.0f};
            }
        }
    }

    const bool coProcHandled =
        (activeMask != 0u) && (coProc_ != nullptr) && (chunk >= 4u) &&
        coProc_->beginBalanced4x(spanSub, chunk, filters_, coeffs, activeMask, c1LoadTier);
    outCoProcHandled = coProcHandled;
    if (activeMask != 0u && !coProcHandled) {
#if !(defined(RUIDO_TARGET_PI32V2) || defined(__Pi32__) || defined(__pi32v2__))
        if (activeMask == 0x0Fu) {
            std::array<std::array<float, kOversampleFactor>, kNumOscillators> quadSub{};
            for (size_t k = 0u; k < chunk; ++k) {
                for (size_t v = 0u; v < kNumOscillators; ++v) {
                    quadSub[v] = spanSub[v][k];
                }
                Ms20DualFilter::processQuadBank4x(filters_, quadSub, coeffs);
                for (size_t v = 0u; v < kNumOscillators; ++v) {
                    spanSub[v][k] = quadSub[v];
                }
            }
        } else
#endif
        {
            for (size_t v = 0u; v < kNumOscillators; ++v) {
                if ((activeMask & static_cast<uint8_t>(1u << v)) != 0u) {
                    filters_[v].processSpan4x(spanSub[v].data(), chunk, coeffs[v]);
                }
            }
        }
    }
}

RUIDO_NOINLINE void
DroneEngineCore::mixAndFlushCompletedSpan(const InFlightFilterSpan& span, EngineSharedBuses& buses,
                                          float* outLeft, float* outRight,
                                          std::array<float, kNumOscillators>& blockVoicePeak,
                                          float& blockPeakL, float& blockPeakR) noexcept {
    if (!span.valid) {
        return;
    }
    const size_t chunk = span.chunk;
    const float invChunk = span.invChunk;
    const bool chunkExactMono = span.chunkExactMono;
    auto& spanSub = spanSub_[span.bufIdx & 1u];
    if (span.anyCrush) {
        applySpanCrushPostFilter4x(spanSub, chunk, span.crushDepths, hzToOversampledPhaseU32_,
                                   crushStates_);
    } else {
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            crushStates_[v].snhPhase = 0u;
            const float rest = sanitizeState(spanSub[v][chunk - 1u][kOversampleFactor - 1u]);
            crushStates_[v].heldSample = rest;
            crushStates_[v].capSample = rest;
        }
    }
    auto& osStereoSpan = osStereoSpan_;

    std::array<float, kNumOscillators> curGainL = span.startGainL, curGainR = span.startGainR;
    std::array<float, kNumOscillators> curScopeQ13 = {
        span.startScope[0] * 8192.0f,
        span.startScope[1] * 8192.0f,
        span.startScope[2] * 8192.0f,
        span.startScope[3] * 8192.0f,
    };
    std::array<float, kNumOscillators> stepGainL{}, stepGainR{}, stepScopeQ13{};
    bool stationaryGains = (span.startRun == span.endRun);
    for (size_t i = 0u; i < kNumOscillators; ++i) {
        if (span.startGainL[i] != span.endGainL[i] || span.startGainR[i] != span.endGainR[i] ||
            span.startScope[i] != span.endScope[i]) {
            stationaryGains = false;
            break;
        }
    }
    if (!stationaryGains) {
        for (size_t i = 0u; i < kNumOscillators; ++i) {
            stepGainL[i] = (span.endGainL[i] - span.startGainL[i]) * invChunk;
            stepGainR[i] = (span.endGainR[i] - span.startGainR[i]) * invChunk;
            stepScopeQ13[i] = (span.endScope[i] - span.startScope[i]) * (8192.0f * invChunk);
        }
    }
    float curRun = span.startRun;
    const float stepRun = stationaryGains ? 0.0f : ((span.endRun - span.startRun) * invChunk);
    const bool unityRun = stationaryGains && (curRun == 1.0f);

    std::array<std::array<int16_t, kNumOscillators>, kMaxFilterSpanFrames> voiceQ13{};
    std::array<float, kNumOscillators> chunkRawPeak{0.0f, 0.0f, 0.0f, 0.0f};
    const auto clampScopeQ13 = [](float scaled) noexcept -> int16_t {
        return static_cast<int16_t>(static_cast<int32_t>(clampf(scaled, -28672.0f, 28672.0f)));
    };

    for (size_t k = 0u; k < chunk; ++k) {
        if (!stationaryGains) {
            if (k + 1u == chunk) {
                curGainL = span.endGainL;
                curGainR = span.endGainR;
                for (size_t i = 0u; i < kNumOscillators; ++i) {
                    curScopeQ13[i] = span.endScope[i] * 8192.0f;
                }
                curRun = span.endRun;
            } else {
                for (size_t i = 0u; i < kNumOscillators; ++i) {
                    curGainL[i] += stepGainL[i];
                    curGainR[i] += stepGainR[i];
                    curScopeQ13[i] += stepScopeQ13[i];
                }
                curRun += stepRun;
            }
        }
        const float gL0 = curGainL[0], gL1 = curGainL[1], gL2 = curGainL[2], gL3 = curGainL[3];
        const auto s0 = spanSub[0][k], s1 = spanSub[1][k], s2 = spanSub[2][k], s3 = spanSub[3][k];
        auto& osStereo = osStereoSpan[k];

        if (chunkExactMono) {
            if (unityRun) {
                for (size_t sub = 0u; sub < kOversampleFactor; ++sub) {
                    const float busL = masterBusSoftClip(s0[sub] * gL0 + s1[sub] * gL1 +
                                                         s2[sub] * gL2 + s3[sub] * gL3);
                    osStereo[sub] = {busL, busL};
                }
            } else {
                for (size_t sub = 0u; sub < kOversampleFactor; ++sub) {
                    const float busL = masterBusSoftClip(s0[sub] * gL0 + s1[sub] * gL1 +
                                                         s2[sub] * gL2 + s3[sub] * gL3) *
                                       curRun;
                    osStereo[sub] = {busL, busL};
                }
            }
        } else if (unityRun) {
            const float gR0 = curGainR[0], gR1 = curGainR[1], gR2 = curGainR[2], gR3 = curGainR[3];
            for (size_t sub = 0u; sub < kOversampleFactor; ++sub) {
                const float sumL = s0[sub] * gL0 + s1[sub] * gL1 + s2[sub] * gL2 + s3[sub] * gL3;
                const float sumR = s0[sub] * gR0 + s1[sub] * gR1 + s2[sub] * gR2 + s3[sub] * gR3;
                osStereo[sub] = {masterBusSoftClip(sumL), masterBusSoftClip(sumR)};
            }
        } else {
            const float gR0 = curGainR[0], gR1 = curGainR[1], gR2 = curGainR[2], gR3 = curGainR[3];
            for (size_t sub = 0u; sub < kOversampleFactor; ++sub) {
                const float sumL = s0[sub] * gL0 + s1[sub] * gL1 + s2[sub] * gL2 + s3[sub] * gL3;
                const float sumR = s0[sub] * gR0 + s1[sub] * gR1 + s2[sub] * gR2 + s3[sub] * gR3;
                osStereo[sub] = {masterBusSoftClip(sumL) * curRun,
                                 masterBusSoftClip(sumR) * curRun};
            }
        }

        const float vAcc0 = s0[0] + s0[1] + s0[2] + s0[3];
        const float vAcc1 = s1[0] + s1[1] + s1[2] + s1[3];
        const float vAcc2 = s2[0] + s2[1] + s2[2] + s2[3];
        const float vAcc3 = s3[0] + s3[1] + s3[2] + s3[3];
        const float vAbs0 = absf(vAcc0), vAbs1 = absf(vAcc1);
        const float vAbs2 = absf(vAcc2), vAbs3 = absf(vAcc3);
        chunkRawPeak[0] = (vAbs0 > chunkRawPeak[0]) ? vAbs0 : chunkRawPeak[0];
        chunkRawPeak[1] = (vAbs1 > chunkRawPeak[1]) ? vAbs1 : chunkRawPeak[1];
        chunkRawPeak[2] = (vAbs2 > chunkRawPeak[2]) ? vAbs2 : chunkRawPeak[2];
        chunkRawPeak[3] = (vAbs3 > chunkRawPeak[3]) ? vAbs3 : chunkRawPeak[3];
        voiceQ13[k] = {
            clampScopeQ13(vAcc0 * curScopeQ13[0]),
            clampScopeQ13(vAcc1 * curScopeQ13[1]),
            clampScopeQ13(vAcc2 * curScopeQ13[2]),
            clampScopeQ13(vAcc3 * curScopeQ13[3]),
        };
    }
    for (size_t i = 0u; i < kNumOscillators; ++i) {
        const float scaledPeak = chunkRawPeak[i] * 0.25f * span.vcaGates[i] * span.endRun;
        blockVoicePeak[i] = (scaledPeak > blockVoicePeak[i]) ? scaledPeak : blockVoicePeak[i];
    }

    StereoFrame* decimatedSpan = osStereoSpan[0].data();
    decimator_.processSpan4x(osStereoSpan.data(), decimatedSpan, chunk, chunkExactMono);

    size_t scopeWritePos = 0u;
    const size_t scopeAvail = buses.scopeBuffer.beginPushSpan(chunk, scopeWritePos);
    float curTrim = span.startTrim;
    const float stepTrim = (span.endTrim - span.startTrim) * invChunk;
    float peakL = blockPeakL, peakR = blockPeakR;
    uint32_t delaySlot = voiceScopeDelayWrite_;
    for (size_t k = 0u; k < chunk; ++k) {
        const size_t frame = span.baseFrame + k;
        curTrim = (k + 1u == chunk) ? span.endTrim : (curTrim + stepTrim);

        const float rawL = sanitizeState(decimatedSpan[k].left);
        const float rawR = sanitizeState(decimatedSpan[k].right);
        const float outL = dacSafetyClip(rawL * curTrim);
        const float outR = dacSafetyClip(rawR * curTrim);
        outLeft[frame] = outL;
        outRight[frame] = outR;

        const float absL = absf(outL), absR = absf(outR);
        peakL = (absL > peakL) ? absL : peakL;
        peakR = (absR > peakR) ? absR : peakR;

        voiceScopeDelay_[delaySlot] = voiceQ13[k];
        voiceRisingMaskDelay_[delaySlot] = span.rising[k];
        delaySlot = (delaySlot + 1u < kScopeAlignDelaySlots) ? (delaySlot + 1u) : 0u;
        if (k < scopeAvail) {
            ScopeFrame& dst = buses.scopeBuffer.slotAt(scopeWritePos + k);
            dst.leftQ13 = quantizeVoiceScopeQ13(dacSafetyClip(rawL));
            dst.rightQ13 = quantizeVoiceScopeQ13(dacSafetyClip(rawR));
            dst.voiceQ13 = voiceScopeDelay_[delaySlot];
            dst.voiceRisingMask = voiceRisingMaskDelay_[delaySlot];
        }
    }
    voiceScopeDelayWrite_ = delaySlot;
    blockPeakL = peakL;
    blockPeakR = peakR;
    if (scopeAvail > 0u) {
        buses.scopeBuffer.commitPushSpan(scopeWritePos + scopeAvail);
    }
}

} // namespace ruido
