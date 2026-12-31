#include "ui/HudChrome.h"

#include "core/DspMath.h"
#include "core/FilterModMath.h"
#include "core/KeyPunchSpec.h"
#include "core/LfoMath.h"
#include "core/VoiceCircuit.h"
#include "ui/GraphStyle.h"
#include "ui/HudColumnText.h"
#include "ui/HudGraphs.h"
#include "ui/TypographyStyle.h"

namespace ruido {

HudGaugeTargets computeHudGaugeTargets(const EngineControlState& control, const HudState& hud,
                                       const LfoSignalArray& lfoOutput,
                                       uint8_t stutterGateMask) noexcept {
    HudGaugeTargets out{};

    switch (hud.mode) {
    case HudMode::MasterLevel:
        out.headerBarNorm = clampf(control.global.masterTrim, 0.0f, 1.0f);
        out.hasHeaderBar = true;
        break;
    case HudMode::RailCoupling:
        out.headerBarNorm = clampf(control.global.circuitCoupling, 0.0f, 1.0f);
        out.hasHeaderBar = true;
        break;
    case HudMode::MasterTempo:
        out.headerBarNorm = normalizeClockBpmLog01(hud.effectiveClockBpm);
        out.hasHeaderBar = true;
        break;
    case HudMode::ScopeTimebase:
        out.headerBarNorm = scopeTimebaseNorm01(hud.scopeTimebase);
        out.hasHeaderBar = true;
        break;
    case HudMode::KeyboardPlay:
        out.hasHeaderBar = evalKeyPunchHeaderBar(hud, out.headerBarNorm);
        break;
    case HudMode::ShiftMap:
        if (hud.shiftFocus == ShiftFocus::Tempo) {
            out.headerBarNorm = normalizeClockBpmLog01(hud.effectiveClockBpm);
            out.hasHeaderBar = true;
        } else {
            out.hasHeaderBar = evalKeyPunchHeaderBar(hud, out.headerBarNorm);
        }
        break;
    default:
        break;
    }

    if (hud.knobBank == KnobBankMode::None || HudGlobalViews::isRailCouplingActive(hud)) {
        return out;
    }

    ModulatedFilterParams voiceFlt{};
    if (hud.knobBank == KnobBankMode::VoiceFilter) {
        const uint8_t refV = resolveFilterViewVoice(hud);
        voiceFlt = computeLiveVoiceFilter(
            control.voices[refV], control.voicePressure[refV], lfoOutput[lfoBankIndex(refV, 0u)],
            lfoOutput[lfoBankIndex(refV, 1u)], FilterMacroContext::fromKeyMod(control.keyMod));
    }

    for (uint8_t k = 0u; k < 4u; ++k) {
        out.focused[k] = isHudColumnFocused(hud, k) && isColumnSpotlightMode(hud);

        if (hud.knobBank == KnobBankMode::GlobalFilter) {
            const GlobalColumnSummary gs =
                evaluateGlobalFilterColumn(k, control, lfoOutput, stutterGateMask);
            out.posSigned[k] = gs.posSigned;
            out.dimAmount[k] = 0.0f;
            continue;
        }
        if (hud.knobBank == KnobBankMode::Panning && control.global.monoCollapse &&
            control.keyMod.spatialFocus <= 0.001f) {
            out.focused[k] = false;
        }

        const VoiceCircuitState vc = isPerOscKnobBank(hud.knobBank)
                                         ? evaluateVoiceCircuit(control, k, stutterGateMask)
                                         : VoiceCircuitState{};
        const float lfoA = lfoOutput[lfoBankIndex(k, 0u)];
        const float lfoB = lfoOutput[lfoBankIndex(k, 1u)];
        float tgtSigned = 0.0f;
        switch (hud.knobBank) {
        case KnobBankMode::Frequency: {
            const VoiceParams& vp = control.voices[k];
            const float lfoHz =
                computeLiveVoicePitchHz(vp, lfoA, lfoB, control.midi.voiceFreqHz[k]);
            const float norm = normalizeOscFreqIndicator01(lfoHz * control.keyMod.voicePitchMul[k]);
            tgtSigned = 2.0f * norm - 1.0f;
            break;
        }
        case KnobBankMode::PulseWidth: {
            const VoiceParams& vp = control.voices[k];
            const float livePw =
                computeLiveVoicePulseWidth(vp, lfoA, lfoB, control.keyMod.voicePwDelta[k]);
            tgtSigned = clampf((livePw - 0.50f) * (1.0f / 0.45f), -1.0f, 1.0f);
            break;
        }
        case KnobBankMode::VoiceDrift: {
            tgtSigned = 2.0f * effectiveVoiceDrift01(control, k) - 1.0f;
            break;
        }
        case KnobBankMode::VoiceFilter: {
            float norm = 0.0f;
            if (k == 0u) {
                norm = clampf((fastLog2(voiceFlt.hpCutoffHz) - kFilterLogMin) *
                                  (1.0f / kFilterLogSpan),
                              0.0f, 1.0f);
            } else if (k == 1u) {
                norm = clampf(voiceFlt.hpResonance, 0.0f, 1.0f);
            } else if (k == 2u) {
                norm = clampf((fastLog2(voiceFlt.lpCutoffHz) - kFilterLogMin) *
                                  (1.0f / kFilterLogSpan),
                              0.0f, 1.0f);
            } else {
                norm = clampf(voiceFlt.lpResonance, 0.0f, 1.0f);
            }
            tgtSigned = 2.0f * norm - 1.0f;
            break;
        }
        case KnobBankMode::Amplitude: {
            const float norm = evaluateLiveOscAmplitude(control, k, lfoA, lfoB, stutterGateMask);
            tgtSigned = 2.0f * norm - 1.0f;
            break;
        }
        case KnobBankMode::Panning: {
            const VoiceParams& vp = control.voices[k];
            tgtSigned =
                applySpatialFocusPan(computeLiveVoicePan(vp, lfoA, lfoB), k,
                                     control.global.monoCollapse, control.keyMod.spatialFocus);
            break;
        }
        case KnobBankMode::Lfo: {
            const uint8_t slot = hud.lfoVoiceFocus & 7u;
            const uint8_t lv = lfoFocusVoice(slot);
            const uint8_t sub = lfoFocusSub(slot);
            const VoiceParams& vp = control.voices[lv];
            const float lfoBRaw = lfoOutput[lfoBankIndex(lv, 1u)];
            const float maxTgt =
                static_cast<float>((sub == 0u ? kNumLfoATargets : kNumLfoBTargets) - 1u);
            float norm = 0.0f;
            if (k == 0u) {
                norm = clampf(static_cast<float>(static_cast<uint8_t>(lfoSlotTarget(vp, sub))) /
                                  maxTgt,
                              0.0f, 1.0f);
            } else if (k == 1u) {
                norm = clampf(lfoSlotShape(vp, sub), 0.0f, 1.0f);
            } else if (k == 2u) {
                const float liveRate =
                    (sub == 0u) ? computeLiveLfoARateHz(vp, lfoBRaw) : vp.lfoBRateHz;
                norm = clampf((fastLog2(liveRate) - kLfoLogMin) * (1.0f / kLfoLogSpan), 0.0f, 1.0f);
            } else {
                const float liveDepth =
                    (sub == 0u) ? computeLiveLfoADepth(vp, lfoBRaw) : vp.lfoBDepth;
                norm = clampf(liveDepth, 0.0f, 1.0f);
            }
            tgtSigned = 2.0f * norm - 1.0f;
            break;
        }
        case KnobBankMode::MidiSeq: {
            float norm = 0.0f;
            const MidiNoteMode nm = hud.config.midiNoteMode;
            const bool lpgActive =
                (nm == MidiNoteMode::FourChGate || nm == MidiNoteMode::ChordGate ||
                 nm == MidiNoteMode::PolyHocket || nm == MidiNoteMode::PingVoices);
            const bool chActive = (nm != MidiNoteMode::ClockOnly);
            if (k == 0u) {
                norm = static_cast<float>(hud.config.midiLpgDecayCc72 & 0x7Fu) * (1.0f / 127.0f);
                if (!lpgActive) {
                    out.focused[k] = false;
                }
            } else if (k == 1u) {
                norm = static_cast<float>(hud.config.midiChannel) * (1.0f / 16.0f);
                if (!chActive) {
                    out.focused[k] = false;
                }
            } else if (k == 2u) {
                norm = (hud.config.clockSync == ClockSyncMode::Auto) ? 1.0f : 0.0f;
            } else {
                norm = static_cast<float>(static_cast<uint8_t>(hud.config.midiTransport)) * 0.5f;
            }
            tgtSigned = 2.0f * clampf(norm, 0.0f, 1.0f) - 1.0f;
            out.posSigned[k] = tgtSigned;
            out.dimAmount[k] = ((k == 0u && !lpgActive) || (k == 1u && !chActive)) ? 1.0f : 0.0f;
            continue;
        }
        case KnobBankMode::KeyLoop: {
            float signedPos = 0.0f;
            if (k == 0u) {
                signedPos = 2.0f * clampf(keyLoopStartNorm01(hud), 0.0f, 1.0f) - 1.0f;
            } else if (k == 1u) {
                signedPos =
                    clampf((static_cast<float>(hud.keyLoopSpeedU8) - 120.0f) * (1.0f / 120.0f),
                           -1.0f, 1.0f);
            } else if (k == 2u) {
                const float qNorm =
                    clampf(static_cast<float>(hud.keyLoopQuantPct) * 0.01f, 0.0f, 1.0f);
                signedPos = 2.0f * qNorm - 1.0f;
            } else {
                signedPos = 2.0f * clampf(keyLoopEndNorm01(hud), 0.0f, 1.0f) - 1.0f;
            }
            out.posSigned[k] = signedPos;
            out.dimAmount[k] = 0.0f;
            continue;
        }
        default:
            break;
        }

        out.posSigned[k] = tgtSigned;
        out.dimAmount[k] = (hud.knobBank == KnobBankMode::VoiceDrift)
                               ? evaluateVoiceSteadyMuteDim(control, k)
                               : vc.inaudibleDim;
    }

    return out;
}

namespace {

constexpr bool shouldShowOscModRow(const HudState& hud) noexcept {
    return (hud.freqPageOpen || hud.editPageOpen || hud.panPageOpen) &&
           isPerOscKnobBank(hud.knobBank) && hud.mode != HudMode::KeyboardPlay;
}

constexpr bool doesLfoTargetKnobBank(LfoTarget tgt, KnobBankMode bank) noexcept {
    switch (bank) {
    case KnobBankMode::Frequency:
        return tgt == LfoTarget::Pitch;
    case KnobBankMode::PulseWidth:
        return tgt == LfoTarget::PulseWidth;
    case KnobBankMode::Amplitude:
        return tgt == LfoTarget::Amplitude;
    case KnobBankMode::Panning:
        return tgt == LfoTarget::Pan;
    default:
        return false;
    }
}

} // namespace

void prepareHudChrome(PreparedHudChrome& out, const EngineControlState& control,
                      const HudState& hud, const LfoSignalArray& lfoOutput,
                      uint8_t stutterGateMask) noexcept {
    if (hud.knobBank == KnobBankMode::None || HudGlobalViews::isRailCouplingActive(hud)) {
        return;
    }
    if (hud.knobBank == KnobBankMode::Panning && control.global.monoCollapse &&
        control.keyMod.spatialFocus <= 0.001f) {
        return;
    }
    if (hud.knobBank == KnobBankMode::MidiSeq && !isMidiSeqActive(hud)) {
        return;
    }
    if (hud.knobBank == KnobBankMode::KeyLoop && !isKeyLoopLoaded(hud.keyLoopState)) {
        return;
    }
    const bool showOscModRow = shouldShowOscModRow(hud);
    const FilterMacroContext fltMacros = FilterMacroContext::fromKeyMod(control.keyMod);

    for (uint8_t k = 0u; k < 4u; ++k) {
        PreparedHudColumn& col = out.cols[k];
        col = PreparedHudColumn{};
        GlobalColumnSummary gs{};
        formatColumnRoleAndValue(control, hud, lfoOutput, stutterGateMask, k, col.roleLbl,
                                 sizeof(col.roleLbl), col.valStr, sizeof(col.valStr), gs);
        for (size_t vi = 0u; vi < kNumOscillators; ++vi) {
            const float vs = clampf(gs.voiceSigned[vi], -1.0f, 1.0f);
            col.voiceSignedQ7[vi] =
                static_cast<int8_t>(vs * 127.0f + ((vs >= 0.0f) ? 0.5f : -0.5f));
        }
        col.bipolar = gs.bipolar;
        col.disabled = gs.disabled;
        col.hasVoiceSpread = gs.hasVoiceSpread;
        if (!col.disabled) {
            col.valTrk = (measureSansText(kTypoDataFont, col.valStr, 0) > 58) ? -1 : 0;
            if (showOscModRow) {
                const VoiceParams& vp = control.voices[k];
                const float lfoARaw = lfoOutput[lfoBankIndex(k, 0u)];
                const float lfoBRaw = lfoOutput[lfoBankIndex(k, 1u)];
                const float p = clampf(control.voicePressure[k], 0.0f, 1.0f);
                const ModulatedFilterParams flt =
                    computeLiveVoiceFilter(vp, p, lfoARaw, lfoBRaw, fltMacros);
                constexpr float kHpMinOct = cxLog2Pos(kFilterCutoffMinHz);
                constexpr float kLpMaxOct = cxLog2Pos(kFilterCutoffMaxHz);
                const float hpEng =
                    (flt.hpCutoffHz > 2.05f)
                        ? clampf((fastLog2(flt.hpCutoffHz) - kHpMinOct) * (1.0f / 11.0f), 0.0f,
                                 1.0f)
                        : 0.0f;
                const float lpEng =
                    (flt.lpCutoffHz < 27900.0f)
                        ? clampf((kLpMaxOct - fastLog2(flt.lpCutoffHz)) * (1.0f / 11.0f), 0.0f,
                                 1.0f)
                        : 0.0f;
                const float cutEng = (hpEng > lpEng) ? hpEng : lpEng;
                const float resEng =
                    clampf((flt.hpResonance > flt.lpResonance) ? flt.hpResonance : flt.lpResonance,
                           0.0f, 1.0f);
                const float fltEng = clampf((cutEng > resEng) ? (cutEng + 0.35f * resEng)
                                                              : (resEng + 0.35f * cutEng),
                                            0.0f, 1.0f);
                col.fxOn = isVoiceFilterActive(vp, p) || (fltEng > 1.0e-3f);
                col.fxLevel01 = col.fxOn ? clampf(0.28f + 0.72f * fltEng, 0.0f, 1.0f) : 0.0f;

                const float liveDepthA = computeLiveLfoADepth(vp, lfoBRaw);
                col.lfoAOn = doesLfoTargetKnobBank(vp.lfoTarget, hud.knobBank) &&
                             ((vp.lfoDepth > 0.002f) || (liveDepthA > 0.002f));
                if (col.lfoAOn && control.global.masterRun) {
                    const float waveA01 = 0.5f * (clampf(lfoARaw, -1.0f, 1.0f) + 1.0f);
                    col.lfoALevel01 = waveA01 * (0.35f + 0.65f * clampf(liveDepthA, 0.0f, 1.0f));
                }
                col.lfoBOn =
                    doesLfoTargetKnobBank(vp.lfoBTarget, hud.knobBank) && (vp.lfoBDepth > 0.002f);
                if (col.lfoBOn && control.global.masterRun) {
                    const float waveB01 = 0.5f * (clampf(lfoBRaw, -1.0f, 1.0f) + 1.0f);
                    col.lfoBLevel01 = waveB01 * (0.35f + 0.65f * clampf(vp.lfoBDepth, 0.0f, 1.0f));
                }
            }
        }
    }
}

void compositeBottomKnobStrip(const MonoStripCanvas& cv, const PreparedHudChrome& prep,
                              const EngineControlState& control, const HudState& hud,
                              const std::array<float, kNumOscillators>& knobPosSignedSmooth,
                              const std::array<float, kNumOscillators>& knobDimSmooth,
                              const std::array<float, kNumOscillators>& knobFocusSmooth) noexcept {
    if (cv.y1 <= 188) {
        return;
    }
    if (HudGlobalViews::isRailCouplingActive(hud)) {
        const float effCoupling =
            clampf(control.global.circuitCoupling + control.keyMod.overloadSurge, 0.0f, 1.0f);
        const char* leftPart = (effCoupling <= 0.005f)  ? "ISOLATED"
                               : (effCoupling <= 0.45f) ? "SHARED POWER"
                                                        : "STARVED POWER";
        const char* rightPart = (effCoupling <= 0.005f)  ? "FREE RUNNING"
                                : (effCoupling <= 0.45f) ? "SOFT PULL"
                                                         : "HARD SYNC";
        const int leftW = measureSansText(kTypoSubtitleFont, leftPart, 1);
        const int rightW = measureSansText(kTypoSubtitleFont, rightPart, 1);
        constexpr int kDotGapPx = 14;
        const int totalW = leftW + kDotGapPx + rightW;
        const int startX = 120 - (totalW / 2);
        cv.drawSans(kTypoSubtitleFont, startX, kTypoFooterSingleY, leftPart, kTypoSubtitleLum, 1);
        cv.drawOpticalBead(static_cast<float>(startX + leftW + (kDotGapPx / 2)), 211.2f, 0.48f,
                           0.92f);
        cv.drawSans(kTypoSubtitleFont, startX + leftW + kDotGapPx, kTypoFooterSingleY, rightPart,
                    kTypoSubtitleLum, 1);
        return;
    }
    if (hud.knobBank == KnobBankMode::None) {
        return;
    }
    if (hud.knobBank == KnobBankMode::Panning && control.global.monoCollapse &&
        control.keyMod.spatialFocus <= 0.001f) {
        cv.drawSansCentered(kTypoSubtitleFont, 120, 205, "OUTPUT ROUTING SET TO MONO",
                            kTypoSubtitleLum, 1);
        return;
    }
    if (hud.knobBank == KnobBankMode::MidiSeq && !isMidiSeqActive(hud)) {
        return;
    }
    if (hud.knobBank == KnobBankMode::KeyLoop && !isKeyLoopLoaded(hud.keyLoopState)) {
        return;
    }

    const bool showOscModRow = shouldShowOscModRow(hud);

    for (uint8_t k = 0u; k < 4u; ++k) {
        const int cx = hudColumnCenterX(k);
        const PreparedHudColumn& col = prep.cols[k];
        const bool bipolar = col.bipolar;

        const float dim = clampf(knobDimSmooth[k], 0.0f, 1.0f);
        if (col.disabled) {
            const auto disLbl = static_cast<uint8_t>(
                static_cast<float>(kTypoMutedFloorLum) * (1.0f - 0.20f * dim) + 0.5f);
            const auto disVal = static_cast<uint8_t>(
                static_cast<float>(kTypoDisabledValueLum) * (1.0f - 0.20f * dim) + 0.5f);
            cv.drawSansCentered(kTypoLabelFont, cx, kHudBotLabelY, col.roleLbl, disLbl, 1);
            cv.drawHorizontalFilament(static_cast<float>(cx) - 20.0f,
                                      static_cast<float>(cx) + 20.0f, kHudBotTrackY,
                                      kHudTrackDimLum, kHudTrackHalfSigma, true);
            cv.drawSansCentered(kTypoLabelFont, cx, kHudBotDisabledValueY, col.valStr, disVal, 0);
            continue;
        }
        const float foc = clampf(knobFocusSmooth[k], 0.0f, 1.0f);
        const float effFoc = foc * (1.0f - dim);
        const float posSigned = clampf(knobPosSignedSmooth[k], -1.0f, 1.0f);

        const float baseLbl =
            static_cast<float>(kTypoSubtitleLum) +
            (static_cast<float>(kTypoMutedFloorLum) - static_cast<float>(kTypoSubtitleLum)) * dim;
        const auto lblGray = static_cast<uint8_t>(
            baseLbl + (static_cast<float>(kTypoActiveLum) - baseLbl) * effFoc + 0.5f);
        cv.drawSansCentered(kTypoLabelFont, cx, kHudBotLabelY, col.roleLbl, lblGray, 1);

        const float cxF = static_cast<float>(cx);
        const float bxf = cxF - 20.0f;
        const float bwf = 40.0f;
        const float byf = kHudBotTrackY;
        const float trackLum = kHudTrackIdleLum + (kHudTrackDimLum - kHudTrackIdleLum) * dim;
        const float unfocLum = 178.0f + (64.0f - 178.0f) * dim;
        const float activeLum = unfocLum + (235.0f - unfocLum) * effFoc;
        const float targetX = cxF + posSigned * 20.0f;

        cv.drawHorizontalFilament(bxf, bxf + bwf, byf, trackLum, kHudTrackHalfSigma, true);
        if (col.hasVoiceSpread) {
            for (size_t vi = 0u; vi < kNumOscillators; ++vi) {
                const float vx = cxF + static_cast<float>(col.voiceSignedQ7[vi]) * (20.0f / 127.0f);
                cv.drawOpticalBead(vx, byf, 0.44f, 1.15f);
            }
        }
        if (bipolar) {
            cv.drawVerticalSlit(cxF, byf - 2.2f, byf + 2.2f, 85.0f + (42.0f - 85.0f) * dim);
            if (absf(targetX - cxF) > 0.4f) {
                cv.drawHorizontalFilament(cxF, targetX, byf, activeLum, kHudTrackFillHalfSigma,
                                          false);
            }
            if (hud.pickupAlphaQ8[k] > 0u) {
                const float pNorm = static_cast<float>(hud.pickupPos7[k] & 0x7Fu) * (1.0f / 127.0f);
                drawPickupFocusDot(cv, bxf + pNorm * bwf, byf, hud.pickupAlphaQ8[k],
                                   hud.pickupTightQ8[k]);
            }
            const float beadIntUnfoc = 0.82f + (0.30f - 0.82f) * dim;
            const float beadInt = beadIntUnfoc + (1.0f - beadIntUnfoc) * effFoc;
            const float beadRad = 1.90f + (2.25f - 1.90f) * effFoc;
            cv.drawOpticalBead(targetX, byf, beadInt, beadRad);
        } else {
            if (targetX - bxf > 0.32f) {
                cv.drawHorizontalFilament(bxf, targetX, byf, activeLum, kHudTrackFillHalfSigma,
                                          false);
            }
            if (hud.pickupAlphaQ8[k] > 0u) {
                const float pNorm = static_cast<float>(hud.pickupPos7[k] & 0x7Fu) * (1.0f / 127.0f);
                drawPickupFocusDot(cv, bxf + pNorm * bwf, byf, hud.pickupAlphaQ8[k],
                                   hud.pickupTightQ8[k]);
            }
            const float beadIntUnfoc = 0.80f + (0.28f - 0.80f) * dim;
            const float beadInt = beadIntUnfoc + (1.0f - beadIntUnfoc) * effFoc;
            const float beadRad = 1.85f + (2.30f - 1.85f) * effFoc;
            cv.drawOpticalBead(targetX, byf, beadInt, beadRad);
        }

        const float baseVal = static_cast<float>(kTypoSectionHeadingLum) +
                              (static_cast<float>(kTypoDisabledValueLum) -
                               static_cast<float>(kTypoSectionHeadingLum)) *
                                  dim;
        const auto valGray = static_cast<uint8_t>(
            baseVal + (static_cast<float>(kTypoActiveLum) - baseVal) * effFoc + 0.5f);
        cv.drawSansCentered(kTypoDataFont, cx, kHudBotValueY, col.valStr, valGray, col.valTrk);

        if (showOscModRow) {
            constexpr int kTotalSpan = kHudHomeFxLfoGapPx + kHudHomeLfoPairGapPx;
            const int fxX = cx - (kTotalSpan / 2);
            const int lfoAX = fxX + kHudHomeFxLfoGapPx;
            const int lfoBX = lfoAX + kHudHomeLfoPairGapPx;
            cv.drawModulatorSlot(fxX, kHudHomeModRowY, col.fxOn, col.fxLevel01, dim);
            cv.drawModulatorSlot(lfoAX, kHudHomeModRowY, col.lfoAOn, col.lfoALevel01, dim);
            cv.drawModulatorSlot(lfoBX, kHudHomeModRowY, col.lfoBOn, col.lfoBLevel01, dim);
        }
    }
}

} // namespace ruido
