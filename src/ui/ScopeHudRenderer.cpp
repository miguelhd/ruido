#include "ui/ScopeHudRenderer.h"

#include "core/DspMath.h"
#include "core/HudEnvelope.h"
#include "core/KeyboardModelSpec.h"
#include "core/LfoMath.h"
#include "ui/GraphStyle.h"
#include "ui/HudChrome.h"
#include "ui/HudHeader.h"
#include "ui/HudKeybedInspector.h"
#include "ui/MonoCanvas.h"

namespace ruido {

ScopeHudRenderer::ScopeHudRenderer() noexcept {
    reset();
}

void ScopeHudRenderer::reset() noexcept {
    bootIntro_.reset();
    traceEngine_.reset();
    graphs_.reset();
    ampGraph_.reset();
    globalViews_.reset();
    keybedView_.reset();
    midiSeqView_.reset();
    sceneView_.reset();
    headerFocusTrans_.reset();
    screenTrans_.reset();

    frameControl_ = EngineControlState::makeDefault();
    for (size_t v = 0u; v < kNumOscillators; ++v) {
        prevVoiceFreqHz_[v] = frameControl_.voices[v].frequencyHz;
    }
    frameHud_ = prevRawHud_ = releaseLatchHud_ = {};
    preparedHeader_ = {};
    preparedChrome_ = {};
    frameLfoOutput_.fill(0.0f);
    frameLfoPhase_ = {0.0f, 0.25f, 0.50f, 0.75f, 0.50f, 0.75f, 0.125f, 0.375f};
    frameLfoDriftPacked_.fill(0u);
    frameVoicePeak_.fill(0.0f);
    frameVoiceDrift_.fill(0.0f);
    knobPosSignedSmooth_.fill(0.0f);
    knobDimSmooth_.fill(0.0f);
    knobFocusSmooth_.fill(0.0f);
    sceneDotsSmooth_.fill(0.0f);
    headerBarSmooth_ = fineOverlayPhase_ = coarseOverlayPhase_ = audioRunPhase_ = 0.0f;
    bgScopePhase_ = 1.0f;
    sceneDialPhaseSmooth_ = renderedOpacityLevel_ = frameRhythmPhase_ = 0.0f;
    smoothedPeakL_ = smoothedPeakR_ = syncRecoilEnv_ = syncRecoilPhase_ = 0.0f;
    prevHeaderBarMode_ = HudMode::None;
    prevKnobBank_ = KnobBankMode::Frequency;
    frameBgKeepQ8_ = 256u;
    frameStutterGateMask_ = 0x0Fu;
    lastPhantomSeq_ = phantomPin_ = 0u;
    wasShowingSceneDots_ = releaseLatchActive_ = hudGaugesPrimed_ = audioRunPrimed_ = false;
}

void ScopeHudRenderer::ingestScopeRing(ScopeRingBuffer& ring,
                                       void (*coProcYield)() noexcept) noexcept {
    traceEngine_.ingestScopeRing(ring, frameHud_.scopeFrozen, coProcYield);
}

void ScopeHudRenderer::pushScopeSamples(const ScopeFrame* frames, size_t count) noexcept {
    traceEngine_.pushScopeSamples(frames, count, frameHud_.scopeFrozen);
}

bool ScopeHudRenderer::hasAnyResidualSubView() const noexcept {
    return bgScopePhase_ < 0.999f || graphs_.hasResidualPhase() || ampGraph_.hasResidualPhase() ||
           globalViews_.hasResidualPhase() || keybedView_.hasResidualPhase() ||
           midiSeqView_.hasResidualPhase() || sceneView_.hasResidualPhase();
}

bool ScopeHudRenderer::hasDedicatedCenterView(const HudState& raw) const noexcept {
    if (raw.mode == HudMode::None || raw.opacity <= 0.001f) {
        return false;
    }
    HudState h = raw;
    h.opacity = 1.0f;
    if (keybedView_.isShiftActive(h) || keybedView_.isActive(h) || midiSeqView_.isActive(h) ||
        sceneView_.isSaveActive(h) || sceneView_.isPresetSceneActive(h) ||
        sceneView_.isAutoPatchActive(h) || sceneView_.isKeyLoopActive(h) ||
        globalViews_.anyActiveTarget(h) || (!h.shiftHeld && h.mode == HudMode::GlobalConfig) ||
        HudAmpGraph::isLevelViewActive(h) || HudAmpGraph::isWidthViewActive(h) ||
        HudAmpGraph::isDriftViewActive(h)) {
        return true;
    }
    if (h.shiftHeld || HudGlobalViews::isRailCouplingActive(h)) {
        return false;
    }
    const bool filterActive =
        (h.knobBank == KnobBankMode::VoiceFilter || h.knobBank == KnobBankMode::GlobalFilter);
    const bool lfoActive =
        (h.lfoPageOpen || (!hasPinnedPageOpen(h) && h.mode == HudMode::VoiceLfo)) &&
        (h.knobBank == KnobBankMode::Lfo);
    return filterActive || lfoActive;
}

uint32_t ScopeHudRenderer::computeFrameBgKeepQ8() const noexcept {
    const float scopeVis = bootIntro_.scopeVisibility01();
    const float keep01 = smoothstep01(clampf(bgScopePhase_, 0.0f, 1.0f)) *
                         computeAudioVizGain(audioRunPhase_) * scopeVis;
    return static_cast<uint32_t>(keep01 * 256.0f + 0.5f);
}

void ScopeHudRenderer::updateTraceForFrame(float dtSec, const EngineControlState& control,
                                           const HudState& hud,
                                           void (*coProcYield)() noexcept) noexcept {
    frameBgKeepQ8_ = computeFrameBgKeepQ8();
    if (frameBgKeepQ8_ > 0u) {
        traceEngine_.buildWaveformTrace(dtSec, control, hud.scopeFrozen, frameStutterGateMask_,
                                        hud.scopeTimebase, false, coProcYield);
    } else {
        traceEngine_.notifyScopeHidden(hud.scopeFrozen);
        if (HudAmpGraph::isLevelViewActive(hud) || ampGraph_.levelPhase() > 0.002f) {
            traceEngine_.refreshOverdriveHair(control, hud.scopeFrozen);
        }
    }
    ampGraph_.prepareOverdriveHair(traceEngine_.overdriveHair());
}

void ScopeHudRenderer::updateHudGauges(float dtClamped, bool snapImmediate) noexcept {
    const float alphaGauge =
        snapImmediate ? 1.0f : (1.0f - fastExpNeg(dtClamped * (1.0f / 0.022f)));
    const float alphaFocusOut =
        snapImmediate ? 1.0f : (1.0f - fastExpNeg(dtClamped * (1.0f / 0.042f)));
    const float alphaChop = snapImmediate ? 1.0f : (1.0f - fastExpNeg(dtClamped * (1.0f / 0.004f)));
    const HudGaugeTargets tgt =
        computeHudGaugeTargets(frameControl_, frameHud_, frameLfoOutput_, frameStutterGateMask_);

    if (tgt.hasHeaderBar) {
        const bool snapHeader = snapImmediate || (prevHeaderBarMode_ != frameHud_.mode);
        headerBarSmooth_ = snapHeader ? tgt.headerBarNorm
                                      : slewScalar(headerBarSmooth_, tgt.headerBarNorm, alphaGauge);
        prevHeaderBarMode_ = frameHud_.mode;
    } else {
        prevHeaderBarMode_ = HudMode::None;
    }

    const bool snapBank = snapImmediate || (prevKnobBank_ != frameHud_.knobBank);
    prevKnobBank_ = frameHud_.knobBank;
    const bool perOscBank = isPerOscKnobBank(frameHud_.knobBank);
    for (uint8_t k = 0u; k < 4u; ++k) {
        if (snapBank) {
            knobPosSignedSmooth_[k] = tgt.posSigned[k];
            knobDimSmooth_[k] = tgt.dimAmount[k];
            knobFocusSmooth_[k] = tgt.focused[k] ? 1.0f : 0.0f;
        } else {
            const bool oscChop = perOscBank && (frameControl_.keyMod.stutterDepth[k] > 1.0e-4f);
            const bool posChop = oscChop && frameHud_.knobBank == KnobBankMode::Amplitude;
            knobPosSignedSmooth_[k] = slewScalar(knobPosSignedSmooth_[k], tgt.posSigned[k],
                                                 posChop ? alphaChop : alphaGauge);
            knobDimSmooth_[k] =
                slewScalar(knobDimSmooth_[k], tgt.dimAmount[k], oscChop ? alphaChop : alphaGauge);
            knobFocusSmooth_[k] = slewScalar(knobFocusSmooth_[k], tgt.focused[k] ? 1.0f : 0.0f,
                                             tgt.focused[k] ? alphaGauge : alphaFocusOut);
        }
    }
}

void ScopeHudRenderer::prepareFrame(float dtSec, const EngineControlState& control,
                                    const HudState& hud, const EngineTelemetry& telemetry,
                                    void (*coProcYield)() noexcept) noexcept {
    frameControl_ = control;
    frameHud_.scopeFrozen = hud.scopeFrozen;

    const float dtClamped = clampf(dtSec, 0.001f, 0.250f);
    stepAudioRunPhase(audioRunPhase_, audioRunPrimed_, control.global.masterRun, dtSec, dtClamped);
    if (bootIntro_.isActive()) {
        const bool hudActive = (hud.mode != HudMode::None) || (hud.opacity > 0.001f);
        bootIntro_.step(dtClamped, hudActive);
    }
    traceEngine_.advanceWatchdog(dtClamped, hud.scopeFrozen);
    const bool streamStalled =
        traceEngine_.isStreamStalled(hud.scopeFrozen) || !control.global.masterRun;
    if (!control.global.masterRun) {
        frameStutterGateMask_ = 0x0Fu;
        frameLfoOutput_.fill(0.0f);
        frameVoicePeak_.fill(0.0f);
        frameVoiceDrift_.fill(0.0f);
    } else if (!hud.scopeFrozen) {
        frameStutterGateMask_ = telemetry.stutterGateMask.load(std::memory_order_relaxed);
        frameRhythmPhase_ = telemetry.rhythmPhase.load(std::memory_order_relaxed);
        for (size_t i = 0u; i < kNumVoiceLfos; ++i) {
            frameLfoOutput_[i] = telemetry.lfoOutput[i].load(std::memory_order_relaxed);
            frameLfoPhase_[i] =
                wrapLfoPhase01(telemetry.lfoPhase[i].load(std::memory_order_relaxed));
            frameLfoDriftPacked_[i] = telemetry.lfoDriftPacked[i].load(std::memory_order_relaxed);
        }
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            frameVoicePeak_[v] =
                streamStalled ? 0.0f : telemetry.voicePeak[v].load(std::memory_order_relaxed);
            frameVoiceDrift_[v] = telemetry.voiceDriftNorm[v].load(std::memory_order_relaxed);
        }
    }
    ampGraph_.recordDriftStep(dtClamped, control, hud.scopeFrozen, frameVoiceDrift_);
    const float pL = streamStalled ? 0.0f : telemetry.peakLeft.load(std::memory_order_relaxed);
    const float pR = streamStalled ? 0.0f : telemetry.peakRight.load(std::memory_order_relaxed);
    const float alphaPeakAtk = 1.0f - fastExpNeg(dtClamped * (1.0f / 0.028f));
    const float alphaPeakRel = 1.0f - fastExpNeg(dtClamped * (1.0f / 0.155f));
    smoothedPeakL_ =
        slewScalar(smoothedPeakL_, pL, (pL >= smoothedPeakL_) ? alphaPeakAtk : alphaPeakRel);
    smoothedPeakR_ =
        slewScalar(smoothedPeakR_, pR, (pR >= smoothedPeakR_) ? alphaPeakAtk : alphaPeakRel);

    if (hud.phantomPinSeq != lastPhantomSeq_) {
        lastPhantomSeq_ = hud.phantomPinSeq;
        phantomPin_ = static_cast<uint8_t>(hud.phantomPinIndex & 3u);
        syncRecoilEnv_ = 1.0f;
        syncRecoilPhase_ = 0.0f;
    } else if (syncRecoilEnv_ > 0.0f) {
        syncRecoilEnv_ *= fastExpNeg(dtClamped * (1.0f / 0.056f));
        if (syncRecoilEnv_ < 0.004f) {
            syncRecoilEnv_ = 0.0f;
            syncRecoilPhase_ = 0.0f;
        } else {
            syncRecoilPhase_ = wrapLfoPhase01(syncRecoilPhase_ + dtClamped * 24.0f);
        }
    }

    bool freqChanged = false;
    for (size_t v = 0u; v < kNumOscillators; ++v) {
        if (absf(control.voices[v].frequencyHz - prevVoiceFreqHz_[v]) > 1.0e-4f) {
            freqChanged = true;
        }
        prevVoiceFreqHz_[v] = control.voices[v].frequencyHz;
    }

    if (hud.mode == HudMode::None && hud.opacity <= 0.001f) {
        const bool syntheticInstantHide = (prevRawHud_.opacity > 0.25f);
        releaseLatchActive_ = false;
        screenTrans_.reset();
        prevRawHud_ = hud;
        if (dtSec <= 0.0f || syntheticInstantHide ||
            (renderedOpacityLevel_ <= 0.002f && !hasAnyResidualSubView())) {
            frameHud_ = hud;
            renderedOpacityLevel_ = 0.0f;
            bgScopePhase_ = 1.0f;
            fineOverlayPhase_ = 0.0f;
            coarseOverlayPhase_ = 0.0f;
            wasShowingSceneDots_ = false;
            graphs_.clearImmediate();
            ampGraph_.clearImmediate();
            globalViews_.clearImmediate();
            keybedView_.clearImmediate();
            midiSeqView_.clearImmediate();
            sceneView_.clearImmediate();
            headerFocusTrans_.reset();
            hudGaugesPrimed_ = false;
            updateTraceForFrame(dtSec, control, hud, coProcYield);
            return;
        }

        renderedOpacityLevel_ = stepHudFadeLinear(renderedOpacityLevel_, false, dtClamped);
        bgScopePhase_ = stepHudFadeLinear(bgScopePhase_, true, dtClamped);
        graphs_.stepFadeOut(dtClamped);
        ampGraph_.stepFadeOut(dtClamped);
        globalViews_.update(dtClamped, control, hud, frameLfoOutput_, frameVoicePeak_,
                            frameVoiceDrift_, frameStutterGateMask_, traceEngine_, coProcYield);
        keybedView_.update(dtClamped, control, hud);
        midiSeqView_.update(dtClamped, hud, frameRhythmPhase_);
        sceneView_.update(dtClamped, control, hud);
        frameHud_.capsuleToast = hud.capsuleToast;
        frameHud_.capsuleAlphaQ8 = hud.capsuleAlphaQ8;
        frameHud_.opacity = smoothstep01(renderedOpacityLevel_);
        if (renderedOpacityLevel_ <= 0.001f && !hasAnyResidualSubView()) {
            renderedOpacityLevel_ = 0.0f;
            bgScopePhase_ = 1.0f;
            fineOverlayPhase_ = 0.0f;
            coarseOverlayPhase_ = 0.0f;
            wasShowingSceneDots_ = false;
            frameHud_.mode = HudMode::None;
            frameHud_.opacity = 0.0f;
            headerFocusTrans_.reset();
            hudGaugesPrimed_ = false;
        } else if (frameHud_.opacity > 0.001f && frameHud_.mode != HudMode::None) {
            headerFocusTrans_.prepareHold(preparedHeader_, frameControl_, frameHud_,
                                          frameLfoOutput_, frameStutterGateMask_, fineOverlayPhase_,
                                          coarseOverlayPhase_);
            preparedHeader_.sceneDotWeights = sceneDotsSmooth_;
            preparedHeader_.sceneDialPhase = sceneDialPhaseSmooth_;
            prepareHudChrome(preparedChrome_, frameControl_, frameHud_, frameLfoOutput_,
                             frameStutterGateMask_);
        }
        updateTraceForFrame(dtSec, control, hud, coProcYield);
        return;
    }

    const bool nowKeyHeld = (hud.heldBlackMask != 0u) || (hud.heldWhiteMask != 0u);
    const bool prevKeyHeld = (prevRawHud_.heldBlackMask != 0u) || (prevRawHud_.heldWhiteMask != 0u);
    const bool nowPinnedOrOpen =
        hud.shiftHeld || hud.modifierHeld || nowKeyHeld || hasPinnedPageOpen(hud) || hud.saveArmed;
    const bool prevWasPinnedOrOpen = prevRawHud_.shiftHeld || prevRawHud_.modifierHeld ||
                                     prevKeyHeld || hasPinnedPageOpen(prevRawHud_) ||
                                     prevRawHud_.saveArmed;
    const bool fadingSameMode = !nowPinnedOrOpen && !freqChanged && (hud.opacity > 0.001f) &&
                                ((prevWasPinnedOrOpen && hud.mode == prevRawHud_.mode &&
                                  hud.opacity <= prevRawHud_.opacity + 0.002f) ||
                                 (releaseLatchActive_ && hud.mode == releaseLatchHud_.mode &&
                                  hud.opacity <= prevRawHud_.opacity + 0.002f));

    if (fadingSameMode) {
        if (!releaseLatchActive_) {
            releaseLatchActive_ = true;
            releaseLatchHud_ = prevRawHud_;
        }
    } else {
        releaseLatchActive_ = false;
    }

    const bool rawFadingToIdle = !nowPinnedOrOpen && (hud.opacity + 0.002f < prevRawHud_.opacity);

    bool switchedAtZero = false;
    float subViewDt = dtClamped;
    const HudState effectiveHud = screenTrans_.step(dtSec, dtClamped, hud, releaseLatchActive_,
                                                    releaseLatchHud_, switchedAtZero, subViewDt);
    if (switchedAtZero) {
        graphs_.clearImmediate();
        ampGraph_.clearImmediate();
        globalViews_.clearImmediate();
        keybedView_.clearImmediate();
        midiSeqView_.clearImmediate();
        sceneView_.clearImmediate();
        wasShowingSceneDots_ = false;
        hudGaugesPrimed_ = false;
    }

    const bool fadingToIdle = releaseLatchActive_ || rawFadingToIdle;
    const bool shownHidesScope = hasDedicatedCenterView(effectiveHud);
    const bool destHidesScope = !fadingToIdle && hasDedicatedCenterView(hud);
    const bool wantScope = fadingToIdle || !(shownHidesScope || destHidesScope);
    if (dtSec <= 0.0f) {
        bgScopePhase_ = wantScope ? 1.0f : 0.0f;
    } else if (!wantScope && switchedAtZero) {
        bgScopePhase_ = 0.0f;
    } else {
        const float scopeFadeDt = fadingToIdle                    ? dtClamped
                                  : screenTrans_.isSwitchingOut() ? (2.0f * dtClamped)
                                                                  : subViewDt;
        bgScopePhase_ = stepHudFadeLinear(bgScopePhase_, wantScope, scopeFadeDt);
    }

    frameHud_ = effectiveHud;
    renderedOpacityLevel_ = clampf(effectiveHud.opacity, 0.0f, 1.0f);
    prevRawHud_ = hud;
    if (control.global.masterRun && !hud.scopeFrozen) {
        frameRhythmPhase_ = telemetry.rhythmPhase.load(std::memory_order_relaxed);
    }

    const bool snapGauges = !hudGaugesPrimed_;
    const bool wantFine = effectiveHud.rateHoldActive && (effectiveHud.knobRate == KnobRate::Fine);
    const bool wantCoarse =
        effectiveHud.rateHoldActive && (effectiveHud.knobRate == KnobRate::Coarse);
    if (snapGauges) {
        fineOverlayPhase_ = wantFine ? 1.0f : 0.0f;
        coarseOverlayPhase_ = wantCoarse ? 1.0f : 0.0f;
    } else {
        fineOverlayPhase_ = stepHudFadeLinear(fineOverlayPhase_, wantFine, dtClamped);
        coarseOverlayPhase_ = stepHudFadeLinear(coarseOverlayPhase_, wantCoarse, dtClamped);
    }

    hudGaugesPrimed_ = (effectiveHud.opacity > 0.004f);
    if (hudGaugesPrimed_) {
        updateHudGauges(dtClamped, snapGauges);
    }
    if (frameHud_.opacity > 0.001f && frameHud_.mode != HudMode::None) {
        headerFocusTrans_.prepare(preparedHeader_, dtSec, dtClamped, snapGauges, frameControl_,
                                  frameHud_, frameLfoOutput_, frameStutterGateMask_,
                                  fineOverlayPhase_, coarseOverlayPhase_);
        if (preparedHeader_.showSceneDots) {
            const bool snapScene = snapGauges || !wasShowingSceneDots_;
            wasShowingSceneDots_ = true;
            const bool liveMorph = isSceneLiveMorphActive(frameHud_);
            const float dotAlpha =
                snapScene ? 1.0f : (1.0f - fastExpNeg(dtClamped * (1.0f / 0.036f)));
            const float tgtDial =
                liveMorph
                    ? wrapCircularPhase(frameHud_.snapshotLoopPhase, 4.0f)
                    : static_cast<float>((frameHud_.activePunch == KeyPunchKind::SnapshotRecall)
                                             ? (frameHud_.activePunchVoice & 3u)
                                             : (frameHud_.snapshotSlot & 3u));
            if (snapScene) {
                sceneDialPhaseSmooth_ = tgtDial;
            } else {
                float diff = tgtDial - sceneDialPhaseSmooth_;
                if (diff > 2.0f) {
                    diff -= 4.0f;
                } else if (diff < -2.0f) {
                    diff += 4.0f;
                }
                sceneDialPhaseSmooth_ =
                    (absf(diff) <= 0.001f)
                        ? tgtDial
                        : wrapCircularPhase(sceneDialPhaseSmooth_ + diff * dotAlpha, 4.0f);
            }
            for (size_t s = 0u; s < kNumSnapshots; ++s) {
                const bool occ = (frameHud_.snapshotOccupiedMask & (1u << s)) != 0u;
                const float tgtW =
                    !occ ? 0.0f
                         : (liveMorph ? clampf(frameHud_.snapshotWeights[s], 0.0f, 1.0f)
                                      : (((frameHud_.snapshotSlot & 3u) == s) ? 1.0f : 0.0f));
                sceneDotsSmooth_[s] = slewScalar(sceneDotsSmooth_[s], tgtW, dotAlpha, 0.001f);
            }
            preparedHeader_.sceneDotWeights = sceneDotsSmooth_;
            preparedHeader_.sceneDialPhase = sceneDialPhaseSmooth_;
        } else {
            wasShowingSceneDots_ = false;
        }
        prepareHudChrome(preparedChrome_, frameControl_, frameHud_, frameLfoOutput_,
                         frameStutterGateMask_);
        if (coProcYield != nullptr) {
            coProcYield();
        }
    }

    globalViews_.update(subViewDt, control, effectiveHud, frameLfoOutput_, frameVoicePeak_,
                        frameVoiceDrift_, frameStutterGateMask_, traceEngine_, coProcYield);
    keybedView_.update(subViewDt, control, effectiveHud, frameRhythmPhase_);
    midiSeqView_.update(subViewDt, effectiveHud, frameRhythmPhase_);
    sceneView_.update(subViewDt, control, effectiveHud);
    ampGraph_.update(subViewDt, control, effectiveHud, frameLfoOutput_, frameStutterGateMask_);
    if (coProcYield != nullptr) {
        coProcYield();
    }
    HudState graphsRawHud = effectiveHud;
    if (HudGlobalViews::isRailCouplingActive(effectiveHud)) {
        graphsRawHud.knobBank = KnobBankMode::None;
        graphsRawHud.lfoPageOpen = false;
    }
    graphs_.update(subViewDt, control, graphsRawHud, effectiveHud, frameLfoOutput_,
                   frameLfoDriftPacked_, frameRhythmPhase_, frameStutterGateMask_, coProcYield);
    if (coProcYield != nullptr) {
        coProcYield();
    }
    updateTraceForFrame(dtSec, control, effectiveHud, coProcYield);
}

int ScopeHudRenderer::computeScanlineSyncShift(int py) const noexcept {
    if (syncRecoilEnv_ <= 0.0f) {
        return 0;
    }
    const float y01 = static_cast<float>(py) * (1.0f / 239.0f);
    const float pinF = static_cast<float>(phantomPin_ & 3u);
    const float spring = fastSinPhase01(wrapLfoPhase01(syncRecoilPhase_ + 0.25f));
    const float shear = fastSinPhase01(
        wrapLfoPhase01(y01 * (1.15f + 0.35f * pinF) + syncRecoilPhase_ * 1.4f + 0.14f * pinF));
    const float tear =
        fastSinPhase01(wrapLfoPhase01(y01 * 5.2f - syncRecoilPhase_ * 2.3f + 0.29f * pinF));
    const float dir = ((phantomPin_ & 1u) != 0u) ? -1.0f : 1.0f;
    const float shiftF = dir * syncRecoilEnv_ * (9.5f * spring + 2.8f * shear + 1.2f * tear);
    return static_cast<int>(shiftF + ((shiftF >= 0.0f) ? 0.5f : -0.5f));
}

void ScopeHudRenderer::renderStrip(uint16_t yStart, uint16_t stripHeight, uint16_t* rgb565Out,
                                   bool bigEndianRgb565,
                                   void (*coProcYield)() noexcept) const noexcept {
    if (rgb565Out == nullptr || yStart >= kDisplayHeight || stripHeight == 0u) {
        return;
    }

    const uint16_t totalEnd = (yStart + stripHeight > kDisplayHeight)
                                  ? kDisplayHeight
                                  : static_cast<uint16_t>(yStart + stripHeight);

    const float scopeVis = bootIntro_.scopeVisibility01();
    const float hudAlpha01 = clampf(frameHud_.opacity, 0.0f, 1.0f);
    const uint32_t bgKeepQ8 = (scopeVis <= 0.001f) ? 0u : frameBgKeepQ8_;
    const uint8_t hudAlpha8 = static_cast<uint8_t>(hudAlpha01 * 255.0f + 0.5f);

    auto& linBuf = stripLinScratch_;
    auto& lumBuf = stripLumScratch_;
    uint16_t curY = yStart;

    while (curY < totalEnd) {
        const uint16_t chunkH = (totalEnd - curY > kSubStripRows)
                                    ? kSubStripRows
                                    : static_cast<uint16_t>(totalEnd - curY);
        const int y0 = static_cast<int>(curY);
        const int y1 = y0 + static_cast<int>(chunkH);

        if (scopeVis <= 0.001f) {
            bootIntro_.compositeStripChunk(y0, chunkH, lumBuf.data(), false);
        } else {
            traceEngine_.renderBackgroundChunk(y0, chunkH, bgKeepQ8, linBuf.data(), lumBuf.data(),
                                               coProcYield);

            const uint8_t rawHudGate8 =
                static_cast<uint8_t>(clampf(prevRawHud_.opacity, 0.0f, 1.0f) * 255.0f + 0.5f);
            const uint8_t peakGate8 = (hudAlpha8 > rawHudGate8) ? hudAlpha8 : rawHudGate8;
            if (peakGate8 < 255u && y0 < 18 && y1 > 4) {
                const uint8_t idleAlpha8 =
                    static_cast<uint8_t>(static_cast<float>(255u - peakGate8) * scopeVis + 0.5f);
                if (idleAlpha8 > 0u) {
                    const MonoStripCanvas idleCv{lumBuf.data(), y0, y1, idleAlpha8};
                    compositeIdlePeakMeters(idleCv, smoothedPeakL_, smoothedPeakR_);
                }
            }
            if (bootIntro_.isActive()) {
                bootIntro_.compositeStripChunk(y0, chunkH, lumBuf.data(), true);
            }
        }

        if (coProcYield != nullptr) {
            coProcYield();
        }
        if (hudAlpha8 > 0u && frameHud_.mode != HudMode::None) {
            compositeHudStrip(curY, chunkH, lumBuf.data(), linBuf.data(), hudAlpha8, coProcYield);
            if (coProcYield != nullptr) {
                coProcYield();
            }
        }
        if (!bootIntro_.isActive() && frameHud_.capsuleAlphaQ8 > 0u &&
            frameHud_.capsuleToast != CapsuleToastKind::None && y0 < 135 && y1 > 105) {
            const uint8_t capAlpha8 = static_cast<uint8_t>(
                static_cast<float>(frameHud_.capsuleAlphaQ8) * scopeVis + 0.5f);
            if (capAlpha8 > 0u) {
                const MonoStripCanvas capCv{lumBuf.data(), y0, y1, capAlpha8};
                compositeCapsuleToastStrip(capCv, frameHud_.capsuleToast);
            }
        }

        uint16_t* dstBase = rgb565Out + static_cast<size_t>(curY - yStart) * kDisplayWidth;
        const bool recoiling = (syncRecoilEnv_ > 0.0f);
        const uint32_t surgeQ8 =
            recoiling ? static_cast<uint32_t>(256.0f + 48.0f * syncRecoilEnv_ + 0.5f) : 256u;
        for (uint16_t r = 0u; r < chunkH; ++r) {
            const int py = y0 + static_cast<int>(r);
            const uint8_t* srcRow = lumBuf.data() + static_cast<size_t>(r) * kDisplayWidth;
            uint16_t* dstRow = dstBase + static_cast<size_t>(r) * kDisplayWidth;
            if (!recoiling) {
                for (size_t x = 0u; x < kDisplayWidth; ++x) {
                    const uint16_t px =
                        packNeutralGrayRgb565<false>(srcRow[x], static_cast<int>(x), py);
                    dstRow[x] =
                        bigEndianRgb565 ? static_cast<uint16_t>((px << 8u) | (px >> 8u)) : px;
                }
            } else {
                const int shiftPx = computeScanlineSyncShift(py);
                for (size_t x = 0u; x < kDisplayWidth; ++x) {
                    const int sx = static_cast<int>(x) - shiftPx;
                    if (sx < 0 || sx >= static_cast<int>(kDisplayWidth)) {
                        dstRow[x] = 0x0000u;
                    } else {
                        const uint32_t boosted =
                            (static_cast<uint32_t>(srcRow[static_cast<size_t>(sx)]) * surgeQ8) >>
                            8u;
                        const uint8_t lum = static_cast<uint8_t>((boosted > 255u) ? 255u : boosted);
                        const uint16_t px =
                            packNeutralGrayRgb565<false>(lum, static_cast<int>(x), py);
                        dstRow[x] =
                            bigEndianRgb565 ? static_cast<uint16_t>((px << 8u) | (px >> 8u)) : px;
                    }
                }
            }
            if (coProcYield != nullptr && (r & 1u) != 0u) {
                coProcYield();
            }
        }

        curY = static_cast<uint16_t>(curY + chunkH);
    }
}

void ScopeHudRenderer::compositeHudStrip(uint16_t yStart, uint16_t stripHeight, uint8_t* lumBuf,
                                         uint16_t* linScratch, uint8_t hudAlpha8,
                                         void (*coProcYield)() noexcept) const noexcept {
    const int y0 = static_cast<int>(yStart);
    const int y1 = y0 + static_cast<int>(stripHeight);
    const MonoStripCanvas cv{lumBuf, y0, y1, hudAlpha8};

    const float hudAlpha01 = static_cast<float>(hudAlpha8) * (1.0f / 255.0f);
    const float vizGain01 = computeAudioVizGain(audioRunPhase_);

    float effFilterAlpha01 = 0.0f;
    float effLfoAlpha01 = 0.0f;
    float effEditGraphAlpha01 = 0.0f;
    float effPanAlpha01 = 0.0f;
    float effCouplingAlpha01 = 0.0f;
    float dummy01 = 0.0f;
    const uint8_t filterAlpha8 =
        resolveVizSubViewAlpha(graphs_.filterGraphPhase(), hudAlpha01, vizGain01, effFilterAlpha01);
    const uint8_t filterUiAlpha8 =
        resolveSubViewAlpha(graphs_.filterGraphPhase(), hudAlpha01, dummy01);
    const uint8_t lfoAlpha8 =
        resolveVizSubViewAlpha(graphs_.lfoGraphPhase(), hudAlpha01, vizGain01, effLfoAlpha01);
    (void)resolveVizSubViewAlpha(ampGraph_.maxPhase(), hudAlpha01, vizGain01, effEditGraphAlpha01);
    const uint8_t editUiAlpha8 = resolveSubViewAlpha(ampGraph_.maxPhase(), hudAlpha01, dummy01);
    const uint8_t panAlpha8 =
        resolveVizSubViewAlpha(globalViews_.panPhase(), hudAlpha01, vizGain01, effPanAlpha01);
    const uint8_t panUiAlpha8 = resolveSubViewAlpha(globalViews_.panPhase(), hudAlpha01, dummy01);
    const uint8_t couplingAlpha8 = resolveVizSubViewAlpha(globalViews_.couplingPhase(), hudAlpha01,
                                                          vizGain01, effCouplingAlpha01);
    const uint8_t cfgAlpha8 = resolveSubViewAlpha(globalViews_.configPhase(), hudAlpha01, dummy01);
    const uint8_t keybedAlpha8 = resolveSubViewAlpha(keybedView_.phase(), hudAlpha01, dummy01);
    const uint8_t shiftAlpha8 = resolveSubViewAlpha(keybedView_.shiftPhase(), hudAlpha01, dummy01);
    const uint8_t seqAlpha8 = resolveSubViewAlpha(midiSeqView_.phase(), hudAlpha01, dummy01);
    const bool showBotStrip = (frameHud_.knobBank != KnobBankMode::None) ||
                              HudGlobalViews::isRailCouplingActive(frameHud_);

    if (frameBgKeepQ8_ > 0u || bootIntro_.isActive()) {
        cv.applyVerticalScrim(0, 34, 0.80f, true);
        if (showBotStrip) {
            const float graphEnvMax =
                maxGraphEnv5(effFilterAlpha01, effLfoAlpha01, effEditGraphAlpha01, effPanAlpha01,
                             effCouplingAlpha01);
            const int botScrimTop = 178 - static_cast<int>(8.0f * graphEnvMax + 0.5f);
            cv.applyVerticalScrim(botScrimTop, 240, 0.90f, false);
        }
    }

    if (lfoAlpha8 > 0u) {
        graphs_.compositeLfoStrip(y0, y1, stripHeight, lumBuf, linScratch, effLfoAlpha01, lfoAlpha8,
                                  frameControl_, frameHud_, frameLfoPhase_, coProcYield);
        if (coProcYield != nullptr) {
            coProcYield();
        }
    }
    if (filterAlpha8 > 0u || filterUiAlpha8 > 0u) {
        graphs_.compositeFilterStrip(y0, y1, stripHeight, lumBuf, linScratch, effFilterAlpha01,
                                     filterAlpha8, filterUiAlpha8, frameHud_, coProcYield);
        if (coProcYield != nullptr) {
            coProcYield();
        }
    }
    if (effEditGraphAlpha01 > 0.0f || editUiAlpha8 > 0u) {
        ampGraph_.compositeStrip(y0, y1, stripHeight, lumBuf, linScratch, hudAlpha01, vizGain01,
                                 frameHud_, traceEngine_.overdriveHair(), coProcYield);
        if (coProcYield != nullptr) {
            coProcYield();
        }
    }
    if (panAlpha8 > 0u || panUiAlpha8 > 0u) {
        globalViews_.compositePanStageStrip(y0, y1, stripHeight, lumBuf, linScratch, effPanAlpha01,
                                            panAlpha8, panUiAlpha8, frameHud_, coProcYield);
        if (coProcYield != nullptr) {
            coProcYield();
        }
    }
    if (couplingAlpha8 > 0u) {
        globalViews_.compositeRailCouplingStrip(y0, y1, stripHeight, lumBuf, linScratch,
                                                effCouplingAlpha01, couplingAlpha8, coProcYield);
        if (coProcYield != nullptr) {
            coProcYield();
        }
    }
    if (cfgAlpha8 > 0u) {
        globalViews_.compositeGlobalConfigStrip(y0, y1, lumBuf, cfgAlpha8, frameControl_, frameHud_,
                                                coProcYield);
        if (coProcYield != nullptr) {
            coProcYield();
        }
    }
    if (keybedAlpha8 > 0u) {
        keybedView_.compositeStrip(y0, y1, lumBuf, keybedAlpha8, frameHud_, coProcYield);
        if (coProcYield != nullptr) {
            coProcYield();
        }
    }
    if (shiftAlpha8 > 0u) {
        keybedView_.compositeShiftStrip(y0, y1, lumBuf, shiftAlpha8, frameControl_, frameHud_,
                                        coProcYield);
        if (coProcYield != nullptr) {
            coProcYield();
        }
    }
    if (seqAlpha8 > 0u) {
        midiSeqView_.compositeStrip(y0, y1, lumBuf, seqAlpha8, scaleAlpha8(seqAlpha8, vizGain01),
                                    frameHud_, coProcYield);
        if (coProcYield != nullptr) {
            coProcYield();
        }
    }
    sceneView_.compositeAllStrips(y0, y1, stripHeight, lumBuf, linScratch, hudAlpha01, vizGain01,
                                  frameControl_, frameHud_, coProcYield);
    if (coProcYield != nullptr) {
        coProcYield();
    }
    if (y0 < 26) {
        compositeTopHeaderStrip(cv, preparedHeader_, frameHud_, headerBarSmooth_, fineOverlayPhase_,
                                coarseOverlayPhase_);
    }
    if (y1 > 188 && showBotStrip) {
        compositeBottomKnobStrip(cv, preparedChrome_, frameControl_, frameHud_,
                                 knobPosSignedSmooth_, knobDimSmooth_, knobFocusSmooth_);
    }
}

} // namespace ruido
