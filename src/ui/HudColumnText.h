#pragma once

#include "core/ControlSurface.h"
#include "core/DspMath.h"
#include "core/FilterModMath.h"
#include "core/KeyPunchSpec.h"
#include "core/LfoMath.h"
#include "core/VoiceCircuit.h"
#include "ui/HudFormat.h"
#include "ui/HudGlobalViews.h"
#include "ui/HudGraphs.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace ruido {

struct GlobalColumnSummary {
    float posSigned = 0.0f;
    std::array<float, kNumOscillators> voiceSigned{0.0f, 0.0f, 0.0f, 0.0f};
    bool bipolar = false;
    bool disabled = false;
    bool hasVoiceSpread = false;
    float primaryValue = 0.0f;
};

inline GlobalColumnSummary evaluateGlobalFilterColumn(uint8_t knobIdx,
                                                      const EngineControlState& control,
                                                      const LfoSignalArray& lfoOutput,
                                                      uint8_t stutterGateMask = 0x0Fu) noexcept {
    GlobalColumnSummary s{};
    const uint8_t k = knobIdx & 3u;
    constexpr float kFltLogLo = cxLog2Pos(kFilterCutoffMinHz);
    constexpr float kInvFltLogRange = 1.0f / (cxLog2Pos(kFilterCutoffMaxHz) - kFltLogLo);
    float sumVal = 0.0f;
    float edgeHz = (k == 0u) ? kFilterCutoffMaxHz : kFilterCutoffMinHz;
    float lo = 1.0f;
    float hi = -1.0f;
    for (size_t i = 0u; i < kNumOscillators; ++i) {
        const VoiceParams& vp = control.voices[i];
        const float pluckEnv = (((stutterGateMask >> i) & 1u) != 0u) ? 0.55f : 0.0f;
        const float midiMod = clampf(control.midi.voiceFilterMod[i], 0.0f, 1.0f);
        const float effPress =
            (control.voicePressure[i] > midiMod) ? control.voicePressure[i] : midiMod;
        const ModulatedFilterParams mod =
            computeLiveVoiceFilter(vp, effPress, lfoOutput[i], lfoOutput[4u + i],
                                   FilterMacroContext::fromControl(control, pluckEnv));
        float vNorm = 0.0f;
        if (k == 0u) {
            if (mod.hpCutoffHz < edgeHz) {
                edgeHz = mod.hpCutoffHz;
            }
            vNorm = clampf((fastLog2(mod.hpCutoffHz) - kFltLogLo) * kInvFltLogRange, 0.0f, 1.0f);
        } else if (k == 1u) {
            sumVal += mod.hpResonance;
            vNorm = clampf(mod.hpResonance, 0.0f, 1.0f);
        } else if (k == 2u) {
            if (mod.lpCutoffHz > edgeHz) {
                edgeHz = mod.lpCutoffHz;
            }
            vNorm = clampf((fastLog2(mod.lpCutoffHz) - kFltLogLo) * kInvFltLogRange, 0.0f, 1.0f);
        } else {
            sumVal += mod.lpResonance;
            vNorm = clampf(mod.lpResonance, 0.0f, 1.0f);
        }
        const float vs = 2.0f * vNorm - 1.0f;
        s.voiceSigned[i] = vs;
        if (vs < lo) {
            lo = vs;
        }
        if (vs > hi) {
            hi = vs;
        }
    }
    if (k == 0u || k == 2u) {
        s.primaryValue = clampf(edgeHz, kFilterCutoffMinHz, kFilterCutoffMaxHz);
        const float norm =
            clampf((fastLog2(s.primaryValue) - kFltLogLo) * kInvFltLogRange, 0.0f, 1.0f);
        s.posSigned = 2.0f * norm - 1.0f;
    } else {
        s.primaryValue = clampf(sumVal * 0.25f, 0.0f, 1.0f);
        s.posSigned = 2.0f * s.primaryValue - 1.0f;
    }
    s.hasVoiceSpread = (hi - lo) > 0.045f;
    return s;
}

constexpr bool isColumnSpotlightMode(const HudState& hud) noexcept {
    return hud.mode == HudMode::VoiceFrequency || hud.mode == HudMode::PulseWidth ||
           hud.mode == HudMode::VoiceDrift || hud.mode == HudMode::VoiceFilter ||
           hud.mode == HudMode::Amplitude || hud.mode == HudMode::Panning ||
           hud.mode == HudMode::VoiceLfo || hud.mode == HudMode::MidiSeq ||
           hud.mode == HudMode::KeyLoop ||
           (hud.mode == HudMode::KeyboardPlay &&
            (isPerOscKnobBank(hud.knobBank) || hud.knobBank == KnobBankMode::GlobalFilter));
}

inline void formatHeaderDriveValue(float ampVal, char* rightText, size_t rightCap) noexcept {
    if (ampVal > kCleanAmpKnee + 0.003f) {
        const VoiceChannelGain cg = computeVoiceChannelGain(ampVal);
        char multBuf[12]{};
        formatMultiplierX(multBuf, sizeof(multBuf), cg.preDrive);
        size_t rp = appendStr(rightText, 0u, rightCap, "DRIVE ");
        appendStr(rightText, rp, rightCap, multBuf);
    } else {
        appendStr(rightText, 0u, rightCap, "CLEAN VCA");
    }
}

inline void formatHeaderEnsembleDrive(const EngineControlState& control,
                                      const LfoSignalArray& lfoOutput, uint8_t stutterGateMask,
                                      char* rightText, size_t rightCap) noexcept {
    bool anyActive = false;
    float maxAmp = 0.0f;
    for (size_t vi = 0u; vi < kNumOscillators; ++vi) {
        if (!evaluateVoiceCircuit(control, vi, stutterGateMask).isMuted) {
            anyActive = true;
            const float la =
                evaluateLiveOscAmplitude(control, vi, lfoOutput[lfoBankIndex(vi, 0u)],
                                         lfoOutput[lfoBankIndex(vi, 1u)], stutterGateMask);
            if (la > maxAmp) {
                maxAmp = la;
            }
        }
    }
    if (!anyActive) {
        appendStr(rightText, 0u, rightCap, "MUTED");
    } else {
        formatHeaderDriveValue(maxAmp, rightText, rightCap);
    }
}

inline void formatSnapshotHeader(const HudState& hud, char* leftMain, size_t leftMainCap,
                                 char* leftSuffix, size_t suffixCap, char* rightText,
                                 size_t rightCap, bool& outShowBar, float& outBarNorm,
                                 bool* outShowSceneDots = nullptr) noexcept {
    outShowBar = false;
    outBarNorm = 0.0f;
    if (outShowSceneDots != nullptr) {
        *outShowSceneDots = false;
    }
    if (leftMainCap > 0u) {
        leftMain[0] = '\0';
    }
    if (suffixCap > 0u) {
        leftSuffix[0] = '\0';
    }
    if (rightCap > 0u) {
        rightText[0] = '\0';
    }
    if (hud.mode == HudMode::SaveArmed) {
        const char* title = (hud.savePageMode == SavePageMode::Delete) ? "DELETE SCENE"
                            : (hud.savePageMode == SavePageMode::Init) ? "INIT SCENE"
                                                                       : "SAVE SCENE";
        const char* step = (hud.savePageMode == SavePageMode::Delete) ? "2 / 3"
                           : (hud.savePageMode == SavePageMode::Init) ? "3 / 3"
                                                                      : "1 / 3";
        appendStr(leftMain, 0u, leftMainCap, title);
        appendStr(rightText, 0u, rightCap, step);
        return;
    }
    appendStr(leftMain, 0u, leftMainCap, "SCENE");
    const bool isKeyRecall =
        ((hud.mode == HudMode::KeyboardPlay || hud.mode == HudMode::ShiftMap) &&
         hud.activePunch == KeyPunchKind::SnapshotRecall);
    if (hud.snapshotOccupiedMask == 0u && !isKeyRecall &&
        hud.snapshotToast != SnapshotToastKind::Deleted) {
        appendStr(rightText, 0u, rightCap, "ALL EMPTY");
        return;
    }

    uint8_t activeWeights = 0u;
    for (uint8_t s = 0u; s < kNumSnapshots; ++s) {
        if (((hud.snapshotOccupiedMask & (1u << s)) != 0u) && hud.snapshotWeights[s] > 0.01f) {
            ++activeWeights;
        }
    }

    const uint8_t activeSlot = hud.snapshotSlot & 3u;
    const bool activeOcc = (hud.snapshotOccupiedMask & (1u << activeSlot)) != 0u;
    const uint8_t dispSlot =
        isKeyRecall ? (hud.activePunchVoice & 3u)
                    : ((hasSnapshotResultToast(hud) || !activeOcc) ? (hud.snapshotToastSlot & 3u)
                                                                   : activeSlot);
    const bool dispOcc = (hud.snapshotOccupiedMask & (1u << dispSlot)) != 0u;

    if (hud.snapshotToast != SnapshotToastKind::None) {
        size_t sp = appendStr(leftSuffix, 0u, suffixCap, " ");
        appendUInt(leftSuffix, sp, suffixCap, static_cast<uint32_t>(dispSlot + 1u));
        const char* toastStr = (hud.snapshotToast == SnapshotToastKind::Deleted) ? "DELETED"
                               : (hud.snapshotToast == SnapshotToastKind::Initialized)
                                   ? "INITIALIZED"
                                   : "SAVED";
        appendStr(rightText, 0u, rightCap, toastStr);
        return;
    }
    if (!dispOcc && (isKeyRecall || activeWeights == 0u)) {
        size_t sp = appendStr(leftSuffix, 0u, suffixCap, " ");
        appendUInt(leftSuffix, sp, suffixCap, static_cast<uint32_t>(dispSlot + 1u));
        appendStr(rightText, 0u, rightCap, "EMPTY");
        return;
    }

    if (outShowSceneDots != nullptr) {
        *outShowSceneDots = true;
    }
}

inline void formatHeaderPanMode(const EngineControlState& control, const HudState& hud,
                                uint8_t stutterGateMask, char* leftSuffix, size_t suffixCap,
                                char* rightText, size_t rightCap) noexcept {
    if (!control.global.monoCollapse && hud.focusedKnob < kNumOscillators) {
        const uint8_t kv = hud.focusedKnob & 3u;
        size_t lp = appendStr(leftSuffix, 0u, suffixCap, " OSC ");
        appendUInt(leftSuffix, lp, suffixCap, static_cast<uint32_t>(kv + 1u));
        const bool muted = evaluateVoiceCircuit(control, kv, stutterGateMask).isMuted;
        appendStr(rightText, 0u, rightCap, muted ? "MUTED" : "STEREO");
        return;
    }
    appendStr(rightText, 0u, rightCap, control.global.monoCollapse ? "MONO" : "STEREO");
}

inline void formatDriftMaxCents(float drift01, char* dst, size_t cap) noexcept {
    const float d = clampf(drift01, 0.0f, 1.0f);
    if (d <= 0.004f) {
        appendStr(dst, 0u, cap, "LOCKED");
        return;
    }
    uint32_t cents = static_cast<uint32_t>(d * (0.018f + 0.082f * d * d) * 1200.0f + 0.5f);
    if (cents == 0u) {
        cents = 1u;
    }
    size_t p = appendStr(dst, 0u, cap, "+/-");
    p = appendUInt(dst, p, cap, cents);
    appendStr(dst, p, cap, (cents == 1u) ? " CENT" : " CENTS");
}

inline void formatHeaderDutyOrDrift(const EngineControlState& control, const HudState& hud,
                                    const LfoSignalArray& lfoOutput, uint8_t stutterGateMask,
                                    bool isDrift, char* leftMain, size_t mainCap, char* leftSuffix,
                                    size_t suffixCap, char* rightText, size_t rightCap) noexcept {
    appendStr(leftMain, 0u, mainCap, isDrift ? "DRIFT" : "DUTY");
    const auto livePwAt = [&](size_t vi) noexcept {
        return computeLiveVoicePulseWidth(control.voices[vi], lfoOutput[lfoBankIndex(vi, 0u)],
                                          lfoOutput[lfoBankIndex(vi, 1u)],
                                          control.keyMod.voicePwDelta[vi]);
    };
    if (hud.focusedKnob < kNumOscillators) {
        const uint8_t kv = hud.focusedKnob & 3u;
        size_t lp = appendStr(leftSuffix, 0u, suffixCap, " OSC ");
        appendUInt(leftSuffix, lp, suffixCap, static_cast<uint32_t>(kv + 1u));
        const bool voiceMuted =
            isDrift ? (evaluateVoiceSteadyMuteDim(control, kv) >= 0.98f)
                    : (evaluateVoiceCircuit(control, kv, stutterGateMask).muteBlend >= 0.999f);
        if (voiceMuted) {
            appendStr(rightText, 0u, rightCap, "MUTED");
        } else if (isDrift) {
            formatDriftMaxCents(effectiveVoiceDrift01(control, kv), rightText, rightCap);
        } else {
            appendStr(rightText, 0u, rightCap,
                      (absf(livePwAt(kv) - 0.50f) <= 0.015f) ? "SQUARE" : "PULSE");
        }
        return;
    }
    if (hud.freqPageOpen) {
        appendStr(rightText, 0u, rightCap, isDrift ? "3 / 3" : "2 / 3");
        return;
    }
    bool anyActive = false;
    bool anyEngaged = false;
    float maxDrift = 0.0f;
    for (size_t vi = 0u; vi < kNumOscillators; ++vi) {
        const bool voiceActive =
            isDrift ? (evaluateVoiceSteadyMuteDim(control, vi) < 0.98f)
                    : (evaluateVoiceCircuit(control, vi, stutterGateMask).muteBlend < 0.999f);
        if (voiceActive) {
            anyActive = true;
            const float effDr = effectiveVoiceDrift01(control, vi);
            if (effDr > maxDrift) {
                maxDrift = effDr;
            }
            const bool eng = isDrift ? (effDr > 0.004f) : (absf(livePwAt(vi) - 0.50f) > 0.015f);
            if (eng) {
                anyEngaged = true;
            }
        }
    }
    if (!anyActive) {
        appendStr(rightText, 0u, rightCap, "MUTED");
    } else if (isDrift) {
        formatDriftMaxCents(maxDrift, rightText, rightCap);
    } else {
        appendStr(rightText, 0u, rightCap, anyEngaged ? "PULSE" : "SQUARE");
    }
}

inline void formatHeaderFilterStatus(const HudState& hud, char* leftMain, size_t mainCap,
                                     char* leftSuffix, size_t suffixCap, char* rightText,
                                     size_t rightCap, bool& outIsStepBadge) noexcept {
    const uint8_t fv = hud.fxVoiceFocus & 3u;
    appendStr(leftMain, 0u, mainCap, "FILTER");
    size_t p = appendStr(leftSuffix, 0u, suffixCap, " OSC ");
    appendUInt(leftSuffix, p, suffixCap, static_cast<uint32_t>(fv + 1u));
    outIsStepBadge = true;
    size_t rp = appendUInt(rightText, 0u, rightCap, static_cast<uint32_t>(fv + 1u));
    rp = appendStr(rightText, rp, rightCap, " / ");
    appendUInt(rightText, rp, rightCap, static_cast<uint32_t>(kNumOscillators));
}

inline void formatColumnRoleAndValue(const EngineControlState& control, const HudState& hud,
                                     const LfoSignalArray& lfoOutput, uint8_t stutterGateMask,
                                     uint8_t k, char* roleLbl, size_t roleCap, char* valStr,
                                     size_t valCap, GlobalColumnSummary& outGlobal) noexcept {
    outGlobal = {};

    if (hud.knobBank == KnobBankMode::GlobalFilter) {
        outGlobal = evaluateGlobalFilterColumn(k, control, lfoOutput, stutterGateMask);
        if (k == 0u) {
            appendStr(roleLbl, 0u, roleCap, "HPF");
            formatCompactHz(valStr, valCap, outGlobal.primaryValue);
        } else if (k == 1u) {
            appendStr(roleLbl, 0u, roleCap, "HP RES");
            formatPercent(valStr, valCap, outGlobal.primaryValue);
        } else if (k == 2u) {
            appendStr(roleLbl, 0u, roleCap, "LPF");
            formatCompactHz(valStr, valCap, outGlobal.primaryValue);
        } else {
            appendStr(roleLbl, 0u, roleCap, "LP RES");
            formatPercent(valStr, valCap, outGlobal.primaryValue);
        }
        return;
    }

    const float lfoA = lfoOutput[lfoBankIndex(k, 0u)];
    const float lfoB = lfoOutput[lfoBankIndex(k, 1u)];

    switch (hud.knobBank) {
    case KnobBankMode::Frequency: {
        const VoiceParams& vp = control.voices[k];
        const float midiHz = control.midi.voiceFreqHz[k];
        const float liveHz = clampf(computeLiveVoicePitchHz(vp, lfoA, lfoB, midiHz) *
                                        control.keyMod.voicePitchMul[k],
                                    0.005f, kAudioFreqMaxHz * 4.0f);
        if (midiHz > 0.0f) {
            char noteBuf[8]{};
            formatMidiNoteFromHz(noteBuf, sizeof(noteBuf), midiHz);
            size_t p = appendUInt(roleLbl, 0u, roleCap, static_cast<uint32_t>(k + 1u));
            p = appendStr(roleLbl, p, roleCap, " ");
            appendStr(roleLbl, p, roleCap, noteBuf);
        } else {
            size_t p = appendStr(roleLbl, 0u, roleCap, "OSC ");
            appendUInt(roleLbl, p, roleCap, static_cast<uint32_t>(k + 1u));
        }
        formatCompactHz(valStr, valCap, liveHz);
        break;
    }
    case KnobBankMode::PulseWidth: {
        const VoiceParams& vp = control.voices[k];
        size_t p = appendStr(roleLbl, 0u, roleCap, "OSC ");
        appendUInt(roleLbl, p, roleCap, static_cast<uint32_t>(k + 1u));
        outGlobal.bipolar = true;
        formatPercent(
            valStr, valCap,
            clampf(computeLiveVoicePulseWidth(vp, lfoA, lfoB, control.keyMod.voicePwDelta[k]),
                   kPulseWidthMin, kPulseWidthMax));
        break;
    }
    case KnobBankMode::VoiceDrift: {
        size_t p = appendStr(roleLbl, 0u, roleCap, "OSC ");
        appendUInt(roleLbl, p, roleCap, static_cast<uint32_t>(k + 1u));
        formatPercent(valStr, valCap, effectiveVoiceDrift01(control, k));
        break;
    }
    case KnobBankMode::VoiceFilter: {
        const uint8_t refV = resolveFilterViewVoice(hud);
        const ModulatedFilterParams mod = computeLiveVoiceFilter(
            control.voices[refV], control.voicePressure[refV], lfoOutput[lfoBankIndex(refV, 0u)],
            lfoOutput[lfoBankIndex(refV, 1u)], FilterMacroContext::fromControl(control));
        if (k == 0u) {
            appendStr(roleLbl, 0u, roleCap, "HPF");
            formatCompactHz(valStr, valCap, mod.hpCutoffHz);
        } else if (k == 1u) {
            appendStr(roleLbl, 0u, roleCap, "HP RES");
            formatPercent(valStr, valCap, clampf(mod.hpResonance, 0.0f, 1.0f));
        } else if (k == 2u) {
            appendStr(roleLbl, 0u, roleCap, "LPF");
            formatCompactHz(valStr, valCap, mod.lpCutoffHz);
        } else {
            appendStr(roleLbl, 0u, roleCap, "LP RES");
            formatPercent(valStr, valCap, clampf(mod.lpResonance, 0.0f, 1.0f));
        }
        break;
    }
    case KnobBankMode::Amplitude: {
        size_t p = appendStr(roleLbl, 0u, roleCap, "OSC ");
        appendUInt(roleLbl, p, roleCap, static_cast<uint32_t>(k + 1u));
        formatPercent(valStr, valCap,
                      evaluateLiveOscAmplitude(control, k, lfoA, lfoB, stutterGateMask));
        break;
    }
    case KnobBankMode::Panning: {
        const VoiceParams& vp = control.voices[k];
        size_t p = appendStr(roleLbl, 0u, roleCap, "OSC ");
        appendUInt(roleLbl, p, roleCap, static_cast<uint32_t>(k + 1u));
        if (control.global.monoCollapse && control.keyMod.spatialFocus <= 0.001f) {
            outGlobal.disabled = true;
            appendStr(valStr, 0u, valCap, "LOCKED");
        } else {
            outGlobal.bipolar = true;
            const float effPan =
                applySpatialFocusPan(computeLiveVoicePan(vp, lfoA, lfoB), k,
                                     control.global.monoCollapse, control.keyMod.spatialFocus);
            formatPanValue(valStr, valCap, effPan);
        }
        break;
    }
    case KnobBankMode::Lfo: {
        const uint8_t slot = hud.lfoVoiceFocus & 7u;
        const uint8_t lv = lfoFocusVoice(slot);
        const uint8_t sub = lfoFocusSub(slot);
        const VoiceParams& vp = control.voices[lv];
        const float lfoBRaw = lfoOutput[lfoBankIndex(lv, 1u)];
        if (k == 0u) {
            appendStr(roleLbl, 0u, roleCap, "TARGET");
            const LfoTarget tgt = lfoSlotTarget(vp, sub);
            if (tgt == LfoTarget::LfoARate || tgt == LfoTarget::LfoADepth) {
                valStr[0] = 'A';
                valStr[1] = static_cast<char>('1' + (lv & 3u));
                appendStr(valStr, 2u, valCap, (tgt == LfoTarget::LfoARate) ? " RATE" : " DEPTH");
            } else {
                appendStr(valStr, 0u, valCap, lfoTargetName(tgt));
            }
        } else if (k == 1u) {
            appendStr(roleLbl, 0u, roleCap, "SHAPE");
            appendStr(valStr, 0u, valCap, lfoShapeLabel(lfoSlotShape(vp, sub)));
        } else if (k == 2u) {
            appendStr(roleLbl, 0u, roleCap, "RATE");
            const float liveRate = (sub == 0u) ? computeLiveLfoARateHz(vp, lfoBRaw) : vp.lfoBRateHz;
            formatCompactHz(valStr, valCap, liveRate);
        } else {
            appendStr(roleLbl, 0u, roleCap, "DEPTH");
            const float liveDepth = (sub == 0u) ? computeLiveLfoADepth(vp, lfoBRaw) : vp.lfoBDepth;
            formatPercent(valStr, valCap, liveDepth);
        }
        break;
    }
    case KnobBankMode::MidiSeq: {
        const MidiNoteMode nm = hud.config.midiNoteMode;
        const bool lpgActive = (nm == MidiNoteMode::FourChGate || nm == MidiNoteMode::ChordGate ||
                                nm == MidiNoteMode::PolyHocket || nm == MidiNoteMode::PingVoices);
        if (k == 0u) {
            appendStr(roleLbl, 0u, roleCap, "TAIL");
            if (!lpgActive) {
                outGlobal.disabled = true;
                appendStr(valStr, 0u, valCap, "OPEN");
            } else {
                formatDecayMs(valStr, valCap, midiLpgDecayCc72ToSec(hud.config.midiLpgDecayCc72));
            }
        } else if (k == 1u) {
            appendStr(roleLbl, 0u, roleCap, "CH");
            if (nm == MidiNoteMode::ClockOnly) {
                outGlobal.disabled = true;
                appendStr(valStr, 0u, valCap, "--");
            } else {
                const uint8_t ch = (hud.config.midiChannel <= 16u) ? hud.config.midiChannel : 0u;
                if (nm == MidiNoteMode::FourChGate) {
                    const uint32_t baseCh = (ch == 0u) ? 1u : static_cast<uint32_t>(ch);
                    const uint32_t endCh = ((baseCh + 2u) % 16u) + 1u;
                    size_t p = appendUInt(valStr, 0u, valCap, baseCh);
                    p = appendStr(valStr, p, valCap, "-");
                    appendUInt(valStr, p, valCap, endCh);
                } else {
                    appendStr(valStr, 0u, valCap, kMidiChannelLabels[ch]);
                }
            }
        } else if (k == 2u) {
            appendStr(roleLbl, 0u, roleCap, "CLOCK");
            appendStr(valStr, 0u, valCap,
                      (hud.config.clockSync == ClockSyncMode::Internal) ? "OFF" : "AUTO");
        } else {
            appendStr(roleLbl, 0u, roleCap, "RUN/STOP");
            appendStr(valStr, 0u, valCap, midiTransportShortLabel(hud.config.midiTransport));
        }
        break;
    }
    case KnobBankMode::KeyLoop: {
        if (k == 0u) {
            appendStr(roleLbl, 0u, roleCap, "START");
            formatKeyLoopPointSec(valStr, valCap, hud.keyLoopStartMs);
        } else if (k == 1u) {
            appendStr(roleLbl, 0u, roleCap, "SPEED");
            outGlobal.bipolar = true;
            formatKeyLoopSpeed(valStr, valCap, hud.keyLoopClockSynced, hud.keyLoopSpeedU8);
        } else if (k == 2u) {
            appendStr(roleLbl, 0u, roleCap, "QUANTIZE");
            formatPercent(valStr, valCap, static_cast<float>(hud.keyLoopQuantPct) * 0.01f);
        } else {
            appendStr(roleLbl, 0u, roleCap, "END");
            formatKeyLoopPointSec(valStr, valCap, hud.keyLoopEndMs);
        }
        break;
    }
    default:
        break;
    }
}

} // namespace ruido
