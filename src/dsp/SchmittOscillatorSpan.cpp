#include "core/DspMath.h"
#include "dsp/SchmittOscillatorBank.h"

namespace ruido {

void SchmittOscillatorBank::initSpanVoiceTables(size_t i, float sHz, float eHz, float sPw,
                                                float ePw, float driftAmt, float maxPullScale,
                                                float invSpan, float maxSafePeakHz,
                                                float& outCurBaseScale, float& outHalfInvHigh,
                                                float& outHalfInvLow, float& outStepInvHigh,
                                                float& outStepInvLow, bool& ioAnyPwSweep) noexcept {
    VoiceState& v = voices_[i];
    (void)driftAmt;
    outCurBaseScale = v.cachedDriftRatio * hzToPhaseU32_;

    const float rawMaxHz = (eHz > sHz) ? eHz : sHz;
    const float peakHz = clampf((rawMaxHz > maxSafePeakHz ? rawMaxHz : maxSafePeakHz) *
                                    v.cachedDriftRatio * maxPullScale,
                                0.005f, 21200.0f);
    const float minSafeDuty =
        clampf((peakHz * hzToPhaseU32_) * (0.5f / static_cast<float>(kMaxPhaseInc)), kPulseWidthMin,
               0.49f);

    const auto evalDutyInv = [&](float pw, float& hOut, float& lOut) noexcept {
        if (pw != v.cachedPw || minSafeDuty != v.cachedMinSafeDuty) {
            v.cachedPw = pw;
            v.cachedMinSafeDuty = minSafeDuty;
            const float pwClamped = clampf(pw, kPulseWidthMin, kPulseWidthMax);
            const float trimWeight = clampf(1.0f - absf(2.0f * pwClamped - 1.0f), 0.0f, 1.0f);
            const float effDuty = clampf(pwClamped + kInverterDutyTrim[i] * trimWeight, minSafeDuty,
                                         1.0f - minSafeDuty);
            v.cachedHalfInvHigh = 0.5f * fastRecipPos(effDuty);
            v.cachedHalfInvLow = 0.5f * fastRecipPos(1.0f - effDuty);
        }
        hOut = v.cachedHalfInvHigh;
        lOut = v.cachedHalfInvLow;
    };

    evalDutyInv(sPw, outHalfInvHigh, outHalfInvLow);
    outStepInvHigh = 0.0f;
    outStepInvLow = 0.0f;
    if (ePw != sPw) {
        ioAnyPwSweep = true;
        const float h0 = outHalfInvHigh;
        const float l0 = outHalfInvLow;
        float h1 = h0;
        float l1 = l0;
        evalDutyInv(ePw, h1, l1);
        outStepInvHigh = (h1 - h0) * invSpan;
        outStepInvLow = (l1 - l0) * invSpan;
        outHalfInvHigh = h0;
        outHalfInvLow = l0;
    }
}

RUIDO_NOINLINE uint32_t SchmittOscillatorBank::stepVoiceFast4x(
    VoiceState& __restrict v, float* __restrict dst4, float* __restrict optCap4, uint32_t incHigh,
    uint32_t incLow, float rcPole, float rcLpAlpha, bool doRcTilt) noexcept {
    uint32_t phase = v.phase;
    float level = v.currentLevel;
    uint32_t blepPending = v.blepPending;

    if (blepPending == 0u) {
        const bool isHigh = (phase < kHalfPhase);
        const uint32_t inc = isHigh ? incHigh : incLow;
        const uint32_t maxSafeInc = ((isHigh ? (kHalfPhase - 1u) : 0xFFFFFFFFu) - phase) >> 2u;
        if (inc <= maxSafeInc) {
            const uint32_t p0 = phase + inc;
            const uint32_t p1 = p0 + inc;
            const uint32_t p2 = p1 + inc;
            const uint32_t p3 = p2 + inc;
            v.phase = p3;
            if (optCap4 != nullptr) {
                const float c0 = phaseToCapRamp(p0);
                const float stepCap = static_cast<float>(inc) * kHalfPhaseToBipolar;
                const float dCap = isHigh ? stepCap : -stepCap;
                optCap4[0] = c0;
                optCap4[1] = c0 + dCap;
                optCap4[2] = c0 + 2.0f * dCap;
                optCap4[3] = c0 + 3.0f * dCap;
            }
            if (doRcTilt) {
                float rcCap = v.rcCapState;
                float rcPrev = v.rcPrevInput;
                float rcLp = v.rcLpState;
                rcCap = rcPole * (rcCap + (level - rcPrev));
                rcLp += rcLpAlpha * (rcCap - rcLp);
                dst4[0] = rcLp;
                rcCap *= rcPole;
                rcLp += rcLpAlpha * (rcCap - rcLp);
                dst4[1] = rcLp;
                rcCap *= rcPole;
                rcLp += rcLpAlpha * (rcCap - rcLp);
                dst4[2] = rcLp;
                rcCap *= rcPole;
                rcLp += rcLpAlpha * (rcCap - rcLp);
                dst4[3] = rcLp;
                v.rcCapState = rcCap;
                v.rcPrevInput = level;
                v.rcLpState = rcLp;
            } else {
                dst4[0] = level;
                dst4[1] = level;
                dst4[2] = level;
                dst4[3] = level;
            }
            return 0u;
        }
    }

    float naiveD1 = v.naiveD1;
    float naiveD2 = v.naiveD2;
    float rcCap = v.rcCapState;
    float rcPrev = v.rcPrevInput;
    float rcLp = v.rcLpState;
    uint32_t riseSubMask = 0u;
    uint32_t riseCount = 0u;

    for (size_t sub = 0u; sub < 4u; ++sub) {
        if (phase < kHalfPhase) {
            const uint32_t remToHalf = kHalfPhase - phase;
            if (incHigh < remToHalf) {
                phase += incHigh;
            } else {
                phase = fastFallingEdge(v, incHigh - remToHalf, incHigh, incLow);
                blepPending = 4u;
                level = -1.0f;
            }
        } else {
            const uint32_t remToWrap = 0u - phase;
            if (incLow < remToWrap) {
                phase += incLow;
            } else {
                phase = fastRisingEdge(v, incLow - remToWrap, incLow, incHigh);
                blepPending = 4u;
                level = 1.0f;
                riseSubMask |= (1u << sub);
                ++riseCount;
            }
        }
        if (optCap4 != nullptr) {
            optCap4[sub] = phaseToCapRamp(phase);
        }

        float sq = naiveD2;
        if (blepPending != 0u) {
            sq += v.blepResidual[0];
            v.blepResidual[0] = v.blepResidual[1];
            v.blepResidual[1] = v.blepResidual[2];
            v.blepResidual[2] = v.blepResidual[3];
            v.blepResidual[3] = 0.0f;
            --blepPending;
        }
        naiveD2 = naiveD1;
        naiveD1 = level;
        if (doRcTilt) {
            rcCap = rcPole * (rcCap + sq - rcPrev);
            rcPrev = sq;
            rcLp += rcLpAlpha * (rcCap - rcLp);
            sq = rcLp;
        }
        dst4[sub] = sq;
    }

    v.phase = phase;
    v.currentLevel = level;
    v.naiveD1 = naiveD1;
    v.naiveD2 = naiveD2;
    v.rcCapState = rcCap;
    v.rcPrevInput = rcPrev;
    v.rcLpState = rcLp;
    v.blepPending = static_cast<uint8_t>(blepPending);
    return (riseCount << 4u) | riseSubMask;
}

RUIDO_NOINLINE void SchmittOscillatorBank::stepVoiceSync4x(
    VoiceState& __restrict v, size_t voiceIdx, float* __restrict dst4, float* __restrict optCap4,
    uint32_t incHigh, uint32_t incLow, float rcPole, float rcLpAlpha, bool doRcTilt,
    bool syncActive, uint32_t hardSyncThreshold, bool chaosSync, uint32_t syncCapturePhase,
    const std::array<uint8_t, 4>& prevFrameRise, std::array<uint8_t, 4>& curFrameRise,
    uint8_t& osc0WrapMask, std::array<float, 4>& osc0WrapD, uint8_t& ioTotalRising) noexcept {
    uint32_t phase = v.phase;
    float level = v.currentLevel;
    float naiveD1 = v.naiveD1;
    float naiveD2 = v.naiveD2;
    float rcCap = v.rcCapState;
    float rcPrev = v.rcPrevInput;
    float rcLp = v.rcLpState;
    uint32_t blepPending = v.blepPending;
    const uint8_t vBit = static_cast<uint8_t>(1u << voiceIdx);

    for (size_t sub = 0u; sub < 4u; ++sub) {
        const uint8_t subBit = static_cast<uint8_t>(1u << sub);
        const uint8_t prevR =
            (sub == 0u) ? prevFrameRise[3]
                        : static_cast<uint8_t>(curFrameRise[sub - 1u] | prevFrameRise[sub]);
        const uint8_t neighborRose =
            static_cast<uint8_t>((prevR | curFrameRise[sub]) & static_cast<uint8_t>(~vBit));

        if (voiceIdx > 0u && syncActive && ((osc0WrapMask & subBit) != 0u) &&
            phase >= hardSyncThreshold) {
            v.phase = phase;
            v.currentLevel = level;
            v.blepPending = static_cast<uint8_t>(blepPending);
            applyMasterHardSync(v, incHigh, incLow, osc0WrapD[sub]);
            phase = v.phase;
            level = 1.0f;
            blepPending = v.blepPending;
            curFrameRise[sub] |= vBit;
            ++ioTotalRising;
        } else if (chaosSync && neighborRose != 0u && level < 0.0f && phase >= syncCapturePhase) {
            phase = (incHigh >> 1u);
            blepPending = 4u;
            v.blepResidual[0] += (1.0f / 192.0f);
            v.blepResidual[1] += (77.0f / 192.0f);
            v.blepResidual[2] -= (77.0f / 192.0f);
            v.blepResidual[3] -= (1.0f / 192.0f);
            v.lastEdgePulse += 0.22f;
            level = 1.0f;
            curFrameRise[sub] |= vBit;
            ++ioTotalRising;
            if (voiceIdx == 0u && syncActive) {
                osc0WrapMask |= subBit;
                osc0WrapD[sub] = 0.5f;
            }
        } else if (phase < kHalfPhase) {
            const uint32_t remToHalf = kHalfPhase - phase;
            if (incHigh < remToHalf) {
                phase += incHigh;
            } else {
                phase = fastFallingEdge(v, incHigh - remToHalf, incHigh, incLow);
                blepPending = 4u;
                level = -1.0f;
            }
        } else {
            const uint32_t remToWrap = 0u - phase;
            if (incLow < remToWrap) {
                phase += incLow;
            } else {
                const uint32_t overLow = incLow - remToWrap;
                if (voiceIdx == 0u && syncActive) {
                    osc0WrapMask |= subBit;
                    osc0WrapD[sub] =
                        static_cast<float>(overLow) * fastRecipPos(static_cast<float>(incLow));
                }
                phase = fastRisingEdge(v, overLow, incLow, incHigh);
                blepPending = 4u;
                level = 1.0f;
                curFrameRise[sub] |= vBit;
                ++ioTotalRising;
            }
        }
        if (optCap4 != nullptr) {
            optCap4[sub] = phaseToCapRamp(phase);
        }

        float sq = naiveD2;
        if (blepPending != 0u) {
            sq += v.blepResidual[0];
            v.blepResidual[0] = v.blepResidual[1];
            v.blepResidual[1] = v.blepResidual[2];
            v.blepResidual[2] = v.blepResidual[3];
            v.blepResidual[3] = 0.0f;
            --blepPending;
        }
        naiveD2 = naiveD1;
        naiveD1 = level;
        if (doRcTilt) {
            rcCap = rcPole * (rcCap + sq - rcPrev);
            rcPrev = sq;
            rcLp += rcLpAlpha * (rcCap - rcLp);
            sq = rcLp;
        }
        dst4[sub] = sq;
    }

    v.phase = phase;
    v.currentLevel = level;
    v.naiveD1 = naiveD1;
    v.naiveD2 = naiveD2;
    v.rcCapState = rcCap;
    v.rcPrevInput = rcPrev;
    v.rcLpState = rcLp;
    v.blepPending = static_cast<uint8_t>(blepPending);
}

RUIDO_NOINLINE void SchmittOscillatorBank::processFastDroneSpan4x(
    std::array<std::array<float, kOversampleFactor>, kMaxFilterSpanFrames>* __restrict spanSub,
    uint8_t* __restrict spanRising, std::array<uint8_t, kNumOscillators>& totalRisingCounts,
    size_t numFrames, float invSpan,
    const std::array<float, kNumOscillators>& __restrict startFreqHz,
    const std::array<float, kNumOscillators>& __restrict endFreqHz,
    const std::array<float, kNumOscillators>& __restrict startPw,
    const std::array<float, kNumOscillators>& __restrict endPw,
    const std::array<float, kNumOscillators>& __restrict drift, float couplingGain, float minPull,
    float maxPull, bool freezeDrift) noexcept {
    const float hzToPhase = hzToPhaseU32_;
    const float rcPole = rcHighpassPole_;
    const float rcLpAlpha = rcLowpassAlpha_;
    const float railDecay4 = railDecayCoeff4x_;
    const bool doRcTilt = enableRcTilt_;
    const CouplingParams cp{0.0f, couplingGain, minPull, maxPull, 0xFFFFFFFFu};
    const float pullBound = (couplingGain > 0.0f) ? maxPull : 1.0f;

    std::array<float, kNumOscillators> curFreq{}, freqStep{}, curBaseScale{};
    std::array<float, kNumOscillators> halfInvHigh{}, halfInvLow{}, stepInvHigh{}, stepInvLow{};
    std::array<float, kNumOscillators> dAmtClamped{};
    bool anyPwSweep = false;
    for (size_t i = 0u; i < kNumOscillators; ++i) {
        const float stepHz = (endFreqHz[i] - startFreqHz[i]) * invSpan;
        freqStep[i] = stepHz;
        curFreq[i] = startFreqHz[i] - 0.375f * stepHz;
        dAmtClamped[i] = clampf(drift[i], 0.0f, 1.0f);
        initSpanVoiceTables(i, startFreqHz[i], endFreqHz[i], startPw[i], endPw[i], dAmtClamped[i],
                            pullBound, invSpan, 0.0f, curBaseScale[i], halfInvHigh[i],
                            halfInvLow[i], stepInvHigh[i], stepInvLow[i], anyPwSweep);
    }

    const float maxBaseInc = 21200.0f * hzToPhase;
    uint8_t lastSubRising = prevRisingMask_;
    for (size_t k = 0u; k < numFrames; ++k) {
        if (!freezeDrift) {
            for (size_t i = 0u; i < kNumOscillators; ++i) {
                VoiceState& v = voices_[i];
                const uint32_t prevDc = v.driftCounter;
                v.driftCounter = prevDc + 4u;
                if (((prevDc & 63u) == 0u) || (((prevDc & 63u) + 4u) > 64u)) {
                    stepVoiceThermalDrift(v, dAmtClamped[i], enableDrift_);
                    curBaseScale[i] = v.cachedDriftRatio * hzToPhase;
                }
            }
        }
        if (anyPwSweep) {
            for (size_t i = 0u; i < kNumOscillators; ++i) {
                halfInvHigh[i] += stepInvHigh[i];
                halfInvLow[i] += stepInvLow[i];
            }
        }

        float totalRailSag = 0.0f;
        if (couplingGain > 0.0f) {
            for (size_t i = 0u; i < kNumOscillators; ++i) {
                voiceRailSag_[i] = voiceRailSag_[i] * railDecay4 + voices_[i].lastEdgePulse;
                voices_[i].lastEdgePulse = 0.0f;
                totalRailSag += voiceRailSag_[i];
            }
        } else {
            for (size_t i = 0u; i < kNumOscillators; ++i) {
                voices_[i].lastEdgePulse = 0.0f;
                voiceRailSag_[i] = 0.0f;
            }
        }

        uint8_t frameRising = 0u;
        uint8_t sub3Rising = 0u;
        for (size_t i = 0u; i < kNumOscillators; ++i) {
            VoiceState& v = voices_[i];
            curFreq[i] += freqStep[i];
            const float railPullRatio =
                (couplingGain > 0.0f)
                    ? computeVoiceRailPull<false>(v.phase, v.currentLevel,
                                                  totalRailSag - voiceRailSag_[i], 0.0f, cp)
                    : 1.0f;
            const float rawBaseInc = curFreq[i] * curBaseScale[i] * railPullRatio;
            const float baseInc =
                (rawBaseInc > maxBaseInc) ? maxBaseInc : ((rawBaseInc > 1.0f) ? rawBaseInc : 1.0f);
            const auto incHigh = static_cast<uint32_t>(
                static_cast<int32_t>(clampf(baseInc * halfInvHigh[i], 1.0f, kMaxPhaseIncFloat)));
            const auto incLow = static_cast<uint32_t>(
                static_cast<int32_t>(clampf(baseInc * halfInvLow[i], 1.0f, kMaxPhaseIncFloat)));

            const uint32_t rPack = stepVoiceFast4x(v, spanSub[i][k].data(), nullptr, incHigh,
                                                   incLow, rcPole, rcLpAlpha, doRcTilt);
            if (rPack != 0u) {
                const uint8_t vBit = static_cast<uint8_t>(1u << i);
                frameRising |= vBit;
                if ((rPack & 0x08u) != 0u) {
                    sub3Rising |= vBit;
                }
                totalRisingCounts[i] =
                    static_cast<uint8_t>(totalRisingCounts[i] + static_cast<uint8_t>(rPack >> 4u));
            }
        }
        spanRising[k] = frameRising;
        lastSubRising = sub3Rising;
    }
    prevRisingMask_ = lastSubRising;
}

RUIDO_NOINLINE void SchmittOscillatorBank::processCoupledSyncSpan4x(
    std::array<std::array<float, kOversampleFactor>, kMaxFilterSpanFrames>* __restrict spanSub,
    uint8_t* __restrict spanRising, std::array<uint8_t, kNumOscillators>& totalRisingCounts,
    size_t numFrames, float invSpan,
    const std::array<float, kNumOscillators>& __restrict startFreqHz,
    const std::array<float, kNumOscillators>& __restrict endFreqHz,
    const std::array<float, kNumOscillators>& __restrict startPw,
    const std::array<float, kNumOscillators>& __restrict endPw,
    const std::array<float, kNumOscillators>& __restrict drift, const CouplingParams& cp,
    bool freezeDrift, bool syncActive, uint32_t hardSyncThreshold,
    uint16_t* __restrict optSubRising4x, const std::array<float, kNumOscillators>* optXmodOctSpan,
    uint8_t xmodVoiceMask, CapRampSpan* __restrict optCapRamp, uint8_t needCapRampMask) noexcept {
    const float hzToPhase = hzToPhaseU32_;
    const float rcPole = rcHighpassPole_;
    const float rcLpAlpha = rcLowpassAlpha_;
    const float railDecay4 = railDecayCoeff4x_;
    const bool doRcTilt = enableRcTilt_;
    const bool hasCoupling = (cp.couplingGain > 0.0f);
    const bool hasChaosLoad = (cp.chaos > 0.0f);
    const bool chaosSync = (cp.chaos > 0.02f);
    const float maxBaseInc = 21200.0f * hzToPhase;
    const uint8_t effCapMask = (optCapRamp != nullptr) ? needCapRampMask : 0u;
    const bool hasXmod = (xmodVoiceMask != 0u && optXmodOctSpan != nullptr);
    const float pullBound = hasCoupling ? cp.maxPull : 1.0f;

    std::array<float, kNumOscillators> curFreq{}, freqStep{}, curBaseScale{};
    std::array<float, kNumOscillators> halfInvHigh{}, halfInvLow{}, stepInvHigh{}, stepInvLow{};
    std::array<float, kNumOscillators> dAmtClamped{};
    bool anyPwSweep = false;
    for (size_t i = 0u; i < kNumOscillators; ++i) {
        const float stepHz = (endFreqHz[i] - startFreqHz[i]) * invSpan;
        freqStep[i] = stepHz;
        curFreq[i] = startFreqHz[i] - 0.375f * stepHz;
        dAmtClamped[i] = clampf(drift[i], 0.0f, 1.0f);
        // Cross-Pin FM peak bound for the PWM BLEP-safety duty clamp: the real exponential FM
        // excursion (|modWave| <= 0.72 * 1.0 + 0.28 * 1.25 = 1.07, margin to 1.10) instead of the
        // 21.2 kHz worst case, which pinned every Cross-Pin voice to a ~49-51% square.
        float xmodPeakHz = 0.0f;
        if (hasXmod && (xmodVoiceMask & static_cast<uint8_t>(1u << i)) != 0u) {
            const float rawMaxHz = (endFreqHz[i] > startFreqHz[i]) ? endFreqHz[i] : startFreqHz[i];
            xmodPeakHz = rawMaxHz * fastExp2(1.10f * absf((*optXmodOctSpan)[i]));
        }
        initSpanVoiceTables(i, startFreqHz[i], endFreqHz[i], startPw[i], endPw[i], dAmtClamped[i],
                            pullBound, invSpan, xmodPeakHz, curBaseScale[i], halfInvHigh[i],
                            halfInvLow[i], stepInvHigh[i], stepInvLow[i], anyPwSweep);
    }

    std::array<uint8_t, 4> prevFrameRise{0u, 0u, 0u, prevRisingMask_};
    for (size_t k = 0u; k < numFrames; ++k) {
        if (!freezeDrift) {
            for (size_t i = 0u; i < kNumOscillators; ++i) {
                VoiceState& v = voices_[i];
                const uint32_t prevDc = v.driftCounter;
                v.driftCounter = prevDc + 4u;
                if (((prevDc & 63u) == 0u) || (((prevDc & 63u) + 4u) > 64u)) {
                    stepVoiceThermalDrift(v, dAmtClamped[i], enableDrift_);
                    curBaseScale[i] = v.cachedDriftRatio * hzToPhase;
                }
            }
        }
        if (anyPwSweep) {
            for (size_t i = 0u; i < kNumOscillators; ++i) {
                halfInvHigh[i] += stepInvHigh[i];
                halfInvLow[i] += stepInvLow[i];
            }
        }

        float totalRailSag = 0.0f;
        float totalGateLoad = 0.0f;
        if (hasCoupling) {
            for (size_t i = 0u; i < kNumOscillators; ++i) {
                voiceRailSag_[i] = voiceRailSag_[i] * railDecay4 + voices_[i].lastEdgePulse;
                voices_[i].lastEdgePulse = 0.0f;
                totalRailSag += voiceRailSag_[i];
                totalGateLoad += voices_[i].currentLevel;
            }
        } else {
            for (size_t i = 0u; i < kNumOscillators; ++i) {
                voices_[i].lastEdgePulse = 0.0f;
                voiceRailSag_[i] = 0.0f;
            }
        }

        std::array<float, kNumOscillators> xmodMul{1.0f, 1.0f, 1.0f, 1.0f};
        if (hasXmod) {
            for (size_t i = 0u; i < kNumOscillators; ++i) {
                if ((xmodVoiceMask & static_cast<uint8_t>(1u << i)) != 0u) {
                    const float nbrCap = phaseToCapRamp(voices_[(i + 1u) & 3u].phase);
                    const float modWave =
                        0.72f * nbrCap + 0.28f * clampf(voices_[i].rcLpState, -1.25f, 1.25f);
                    xmodMul[i] = fastExp2((*optXmodOctSpan)[i] * modWave);
                }
            }
        }

        std::array<uint8_t, 4> curFrameRise{0u, 0u, 0u, 0u};
        std::array<float, 4> osc0WrapD{0.0f, 0.0f, 0.0f, 0.0f};
        uint8_t osc0WrapMask = 0u;
        const uint8_t prevRiseUnion =
            static_cast<uint8_t>(prevFrameRise[1] | prevFrameRise[2] | prevFrameRise[3]);

        for (size_t i = 0u; i < kNumOscillators; ++i) {
            VoiceState& v = voices_[i];
            curFreq[i] += freqStep[i];
            const uint32_t phase = v.phase;
            const float sagOther = totalRailSag - voiceRailSag_[i];
            const float railPullRatio =
                !hasCoupling
                    ? 1.0f
                    : (hasChaosLoad ? computeVoiceRailPull<true>(phase, v.currentLevel, sagOther,
                                                                 totalGateLoad, cp)
                                    : computeVoiceRailPull<false>(phase, v.currentLevel, sagOther,
                                                                  0.0f, cp));
            const float effHz = hasXmod ? (curFreq[i] * xmodMul[i]) : curFreq[i];
            const float rawBaseInc = effHz * curBaseScale[i] * railPullRatio;
            const float baseInc =
                (rawBaseInc > maxBaseInc) ? maxBaseInc : ((rawBaseInc > 1.0f) ? rawBaseInc : 1.0f);
            const auto incHigh = static_cast<uint32_t>(
                static_cast<int32_t>(clampf(baseInc * halfInvHigh[i], 1.0f, kMaxPhaseIncFloat)));
            const auto incLow = static_cast<uint32_t>(
                static_cast<int32_t>(clampf(baseInc * halfInvLow[i], 1.0f, kMaxPhaseIncFloat)));

            const uint8_t vBit = static_cast<uint8_t>(1u << i);
            float* const capDst4 = ((effCapMask & vBit) != 0u) ? optCapRamp[i][k].data() : nullptr;
            const uint8_t anyNbrRise =
                static_cast<uint8_t>((prevRiseUnion | curFrameRise[0] | curFrameRise[1] |
                                      curFrameRise[2] | curFrameRise[3]) &
                                     static_cast<uint8_t>(~vBit));
            const bool mayHardSync = (i > 0u) && syncActive && (osc0WrapMask != 0u);
            const bool mayChaosSync = chaosSync && (anyNbrRise != 0u);
            const bool isOsc0Sync = (i == 0u) && syncActive;
            const bool safeNoEdge4x =
                (v.blepPending == 0u) &&
                ((phase < kHalfPhase) ? (incHigh <= ((kHalfPhase - 1u - phase) >> 2u))
                                      : (incLow <= ((0xFFFFFFFFu - phase) >> 2u)));

            if (!mayHardSync && !mayChaosSync && (!isOsc0Sync || safeNoEdge4x)) {
                const uint32_t rPack = stepVoiceFast4x(v, spanSub[i][k].data(), capDst4, incHigh,
                                                       incLow, rcPole, rcLpAlpha, doRcTilt);
                if (rPack != 0u) {
                    for (size_t s = 0u; s < 4u; ++s) {
                        if ((rPack & (1u << s)) != 0u) {
                            curFrameRise[s] |= vBit;
                        }
                    }
                    totalRisingCounts[i] = static_cast<uint8_t>(totalRisingCounts[i] +
                                                                static_cast<uint8_t>(rPack >> 4u));
                }
            } else {
                stepVoiceSync4x(v, i, spanSub[i][k].data(), capDst4, incHigh, incLow, rcPole,
                                rcLpAlpha, doRcTilt, syncActive, hardSyncThreshold, chaosSync,
                                cp.syncCapturePhase, prevFrameRise, curFrameRise, osc0WrapMask,
                                osc0WrapD, totalRisingCounts[i]);
            }
        }

        spanRising[k] = static_cast<uint8_t>(curFrameRise[0] | curFrameRise[1] | curFrameRise[2] |
                                             curFrameRise[3]);
        if (optSubRising4x != nullptr) {
            optSubRising4x[k] = static_cast<uint16_t>(
                static_cast<uint16_t>(curFrameRise[0]) |
                static_cast<uint16_t>(static_cast<uint16_t>(curFrameRise[1]) << 4u) |
                static_cast<uint16_t>(static_cast<uint16_t>(curFrameRise[2]) << 8u) |
                static_cast<uint16_t>(static_cast<uint16_t>(curFrameRise[3]) << 12u));
        }
        prevFrameRise = curFrameRise;
    }
    prevRisingMask_ = prevFrameRise[3];
}

void SchmittOscillatorBank::finishPatchedSpan(
    std::array<float, kNumOscillators>* optGateHigh,
    std::array<float, kNumOscillators>* optDriftNorm) noexcept {
    for (size_t i = 0u; i < kNumOscillators; ++i) {
        voiceRailSag_[i] = sanitizeState(voiceRailSag_[i]);
        voices_[i].rcCapState = sanitizeState(voices_[i].rcCapState);
        voices_[i].rcLpState = sanitizeState(voices_[i].rcLpState);
    }
    if (optGateHigh != nullptr) {
        for (size_t i = 0u; i < kNumOscillators; ++i) {
            (*optGateHigh)[i] = (voices_[i].currentLevel > 0.0f) ? 1.0f : 0.0f;
        }
    }
    if (optDriftNorm != nullptr) {
        for (size_t i = 0u; i < kNumOscillators; ++i) {
            (*optDriftNorm)[i] = voices_[i].cachedDriftNorm;
        }
    }
}

void SchmittOscillatorBank::processSpan4x(
    std::array<std::array<float, kOversampleFactor>, kMaxFilterSpanFrames>* __restrict spanSub,
    uint8_t* __restrict spanRising, std::array<uint8_t, kNumOscillators>& totalRisingCounts,
    size_t numFrames, const std::array<float, kNumOscillators>& __restrict startFreqHz,
    const std::array<float, kNumOscillators>& __restrict endFreqHz,
    const std::array<float, kNumOscillators>& __restrict startPw,
    const std::array<float, kNumOscillators>& __restrict endPw,
    const std::array<float, kNumOscillators>& __restrict drift, float circuitCoupling,
    bool freezeDrift, float hardSync, std::array<float, kNumOscillators>* optGateHigh,
    std::array<float, kNumOscillators>* optDriftNorm, uint16_t* __restrict optSubRising4x,
    const std::array<float, kNumOscillators>* optXmodOctSpan, uint8_t xmodVoiceMask,
    CapRampSpan* __restrict optCapRamp, uint8_t needCapRampMask) noexcept {
    static_assert(kOversampleFactor == 4u, "processSpan4x expects 4x oversampling");
    totalRisingCounts = {0u, 0u, 0u, 0u};
    if (numFrames == 0u || numFrames > kMaxFilterSpanFrames) {
        return;
    }

    const float invSpan =
        (numFrames == 32u)
            ? 0.03125f
            : ((numFrames == 16u)
                   ? 0.0625f
                   : ((numFrames == 8u) ? 0.125f : (1.0f / static_cast<float>(numFrames))));
    const CouplingParams cp = computeCouplingParams(circuitCoupling);
    const float syncAmt = clampf(hardSync, 0.0f, 1.0f);
    const bool syncActive = (syncAmt > 1.0e-4f);

    bool safeMinHz = true;
    for (size_t i = 0u; i < kNumOscillators; ++i) {
        const float minHz = (endFreqHz[i] < startFreqHz[i]) ? endFreqHz[i] : startFreqHz[i];
        if (minHz < 0.05f) {
            safeMinHz = false;
            break;
        }
    }

    if (safeMinHz) {
        const bool pureFast = !syncActive && cp.chaos == 0.0f && optSubRising4x == nullptr &&
                              xmodVoiceMask == 0u &&
                              (optCapRamp == nullptr || needCapRampMask == 0u);
        if (pureFast) {
            processFastDroneSpan4x(spanSub, spanRising, totalRisingCounts, numFrames, invSpan,
                                   startFreqHz, endFreqHz, startPw, endPw, drift, cp.couplingGain,
                                   cp.minPull, cp.maxPull, freezeDrift);
        } else {
            processCoupledSyncSpan4x(spanSub, spanRising, totalRisingCounts, numFrames, invSpan,
                                     startFreqHz, endFreqHz, startPw, endPw, drift, cp, freezeDrift,
                                     syncActive, computeHardSyncThreshold(syncAmt), optSubRising4x,
                                     optXmodOctSpan, xmodVoiceMask, optCapRamp, needCapRampMask);
        }
    } else {
        const float invSpan4x = 0.25f * invSpan;
        std::array<float, kNumOscillators> curFreq{}, freqStep4x{}, curPw{}, pwStep{};
        for (size_t i = 0u; i < kNumOscillators; ++i) {
            curFreq[i] = startFreqHz[i];
            freqStep4x[i] = (endFreqHz[i] - startFreqHz[i]) * invSpan4x;
            curPw[i] = startPw[i];
            pwStep[i] = (endPw[i] - startPw[i]) * invSpan;
        }
        OscillatorBankOutput subOut{};
        for (size_t k = 0u; k < numFrames; ++k) {
            for (size_t i = 0u; i < kNumOscillators; ++i) {
                curPw[i] += pwStep[i];
            }
            uint8_t frameRising = 0u;
            uint16_t frameSubRising = 0u;
            for (size_t sub = 0u; sub < 4u; ++sub) {
                std::array<float, kNumOscillators> subFreq{};
                for (size_t i = 0u; i < kNumOscillators; ++i) {
                    curFreq[i] += freqStep4x[i];
                    subFreq[i] = curFreq[i];
                }
                if (xmodVoiceMask != 0u && optXmodOctSpan != nullptr) {
                    for (size_t i = 0u; i < kNumOscillators; ++i) {
                        if ((xmodVoiceMask & static_cast<uint8_t>(1u << i)) != 0u) {
                            const float nbrCap = phaseToCapRamp(voices_[(i + 1u) & 3u].phase);
                            const float modWave =
                                0.72f * nbrCap +
                                0.28f * clampf(voices_[i].rcLpState, -1.25f, 1.25f);
                            subFreq[i] =
                                clampf(subFreq[i] * fastExp2((*optXmodOctSpan)[i] * modWave),
                                       0.005f, 21200.0f);
                        }
                    }
                }
                processSample(subOut, subFreq, curPw, drift, circuitCoupling, freezeDrift,
                              hardSync);
                frameRising |= subOut.risingMask;
                frameSubRising |=
                    static_cast<uint16_t>(static_cast<uint16_t>(subOut.risingMask) << (sub * 4u));
                for (size_t i = 0u; i < kNumOscillators; ++i) {
                    spanSub[i][k][sub] = subOut.samples[i];
                    if (optCapRamp != nullptr &&
                        ((needCapRampMask & static_cast<uint8_t>(1u << i)) != 0u)) {
                        optCapRamp[i][k][sub] = phaseToCapRamp(voices_[i].phase);
                    }
                    if ((subOut.risingMask & static_cast<uint8_t>(1u << i)) != 0u) {
                        ++totalRisingCounts[i];
                    }
                }
            }
            spanRising[k] = frameRising;
            if (optSubRising4x != nullptr) {
                optSubRising4x[k] = frameSubRising;
            }
        }
    }
    finishPatchedSpan(optGateHigh, optDriftNorm);
}

} // namespace ruido
