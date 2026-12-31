#include "core/RuidoController.h"

#include "core/DspMath.h"
#include "core/EncoderMath.h"
#include "core/LedEngine.h"
#include "core/LfoMath.h"
#include "core/VoiceCircuit.h"

namespace ruido {

RuidoController::RuidoController() noexcept {
    reset();
}

void RuidoController::reset() noexcept {
    state_ = EngineControlState::makeDefault();
    masterPot_ = state_.global.masterTrim;
    masterPotHudAnchor_ = masterPot_;
    hud_ = {};
    leds_ = {};
    keyboard_.reset();
    keyboard_.syncConfig(hud_.config);
    looper_.reset();
    snapshots_.reset();
    applyPatchFrame(decodePatchSnapshot(snapshots_.slotBinary(0u)), state_);
    snapshots_.syncHud(hud_);
    autoPatch_.reset();
    arpTickCounter_ = 0u;
    midiClock_.reset();
    midiNotes_.reset();
    midiNotes_.syncConfig(hud_.config);
    resetMidiControlState();
    (void)syncClockState();
    keys_.reset();
    env_.reset();
    ledSmooth_.reset(state_);
    knobTurnedDuringRateHold_ = false;
    dismissedByHome_ = false;
    arpRollPristine_ = false;
    settingsDirty_ = false;
    livePatchDirty_ = false;
    saveSwallowedWhiteMask_ = 0u;
    saveSwallowedBlackMask_ = 0u;
    savedSlotMask_ = 0u;
    latchedHudMode_ = HudMode::None;
    latchedButton_ = ButtonId::Count;
    capsuleTimerTenthsMs_ = 0u;
    shiftRecHoldTenthsMs_ = 0u;
    midiSilenceSec_ = 0.0f;
    midiPressPlayQuietSec_ = 0.0f;
    midiPressPlayArmed_ = false;
    selectTickAccum_ = targetTickAccum_ = lfoRateTickAccum_ = configTickAccum_ = 0;
    freqTickAccum_.fill(0);
    seqKnobTickAccum_.fill(0);
    shiftBlinkPhaseQ8_ = 64u;
    knobFocusMask_ = 0u;
    macroAdjustHoldQ8_ = 0u;
    liveStutterMask_ = 0x0Fu;
    liveLfoQ7_.fill(0);
    knobTurnHoldQ8_.fill(0u);
    midiCcAdjustHoldQ8_.fill(0u);

    evaluateCombinedKeybed();
    syncFocusedColumnMask();
    EngineTelemetry zeroTel{};
    updateLeds(0.0f, zeroTel);
    publishState();
}

void RuidoController::publishState() noexcept {
    if (hud_.midiActivitySeen) {
        midiNotes_.apply(state_);
        applyFxMorphResetToMidi();
        midiNotes_.fillHudNotes(state_, hud_.midiVoiceNote, hud_.midiVoiceVel7,
                                hud_.midiVoiceHeldMask, hud_.midiVoiceStrikeSeq);
    } else {
        state_.midi = {};
        hud_.midiVoiceNote.fill(-1);
        hud_.midiVoiceVel7.fill(0u);
        hud_.midiVoiceHeldMask = 0u;
    }
    stateDirty_ = true;
    if (controlBus_ != nullptr) {
        controlBus_->publish(state_);
    }
}

bool RuidoController::syncClockState() noexcept {
    const float nextBpm = midiClock_.bpm(hud_.config.clockSync);
    const bool nextSync = midiClock_.isExternalSynced(hud_.config.clockSync);
    const uint8_t nextSeq = midiClock_.resetSeq();
    const float nextPhase = midiClock_.clockPhase01();
    const uint16_t nextTickSeq = midiClock_.clockTickSeq();
    hud_.effectiveClockBpm = nextBpm;
    hud_.midiClockSynced = nextSync;
    keyboard_.setMidiClockSynced(nextSync);
    if (absf(state_.global.clockBpm - nextBpm) > 1.0e-4f ||
        state_.global.clockResetSeq != nextSeq || state_.global.midiClockTickSeq != nextTickSeq) {
        state_.global.clockBpm = nextBpm;
        state_.global.clockResetSeq = nextSeq;
        state_.global.midiClockPhase01 = nextPhase;
        state_.global.midiClockTickSeq = nextTickSeq;
        return true;
    }
    return false;
}

constexpr float kShiftModelPulseHz = 0.50f;

void RuidoController::snapShiftBlinkToPeak() noexcept {
    const float basePh = wrapLfoPhase01(ledSmooth_.animPhase * kShiftModelPulseHz);
    shiftBlinkPhaseQ8_ = static_cast<uint8_t>(
        static_cast<uint32_t>(wrapLfoPhase01(1.25f - basePh) * 256.0f) & 0xFFu);
}

void RuidoController::triggerUnassignedFeedback(uint8_t channel) noexcept {
    hud_.phantomPinIndex = channel;
    ++hud_.phantomPinSeq;
}

void RuidoController::applyKeyboardModel(KeyboardModel nextModel) noexcept {
    const KeyboardModel prevModel = keyboard_.model();
    keyboard_.setModel(nextModel);
    if (keyboard_.model() != prevModel) {
        midiKeybed_.onLatchStateChanged(keyboard_.isKeyHoldLatched());
        looper_.onKeyboardModelChanged();
        settingsDirty_ = true;
    }
    snapshots_.cancelMomentaryIfActive(state_);
    snapshots_.syncHud(hud_);
    hud_.selPageOpen = true;
    ++hud_.selWakeSeq;
    evaluateCombinedKeybed();
    hud_.knobBank = KnobBankMode::None;
    latchSwitchHud(HudMode::KeyboardModel, ButtonId::Sel);
    publishState();
}

void RuidoController::applyKeyboardPerformanceChange() noexcept {
    keys_.anyPerfKeyHeld =
        keyboard_.anyKeyHeld() || keyboard_.isPhysicalShiftHeld() || midiKeybed_.anyNoteHeld();
    if (keyboard_.isShiftHeld() && hud_.saveArmed) {
        hud_.saveArmed = false;
        hud_.savePageMode = SavePageMode::Store;
        if (latchedHudMode_ == HudMode::SaveArmed) {
            setLatchedPage(HudMode::None, ButtonId::Count);
        }
    }

    const int16_t unassCh = keyboard_.consumeUnassignedChannelEvent();
    if (unassCh >= 0) {
        triggerUnassignedFeedback(static_cast<uint8_t>(unassCh));
    }

    const int8_t shiftModel = keyboard_.consumeShiftModelEvent();
    if (shiftModel >= 0) {
        const KeyboardModel prevModel = keyboard_.model();
        keyboard_.setModel(static_cast<KeyboardModel>(shiftModel));
        if (keyboard_.model() != prevModel) {
            midiKeybed_.onLatchStateChanged(keyboard_.isKeyHoldLatched());
            looper_.onKeyboardModelChanged();
            settingsDirty_ = true;
        }
        snapShiftBlinkToPeak();
        hud_.shiftFocus = ShiftFocus::Model;
        snapshots_.cancelMomentaryIfActive(state_);
        snapshots_.syncHud(hud_);
        if (hud_.selPageOpen) {
            ++hud_.selWakeSeq;
        }
    }

    const uint8_t prevSlot = snapshots_.activeSlot();
    const bool prevDirty = snapshots_.isDirty();
    std::array<bool, kNumSnapshots> sHeld{};
    std::array<float, kNumSnapshots> sPress{};
    effectiveSnapKeys(sHeld, sPress);
    snapshots_.onSnapKeysChanged(sHeld, sPress, hud_.config.snapMode, state_);
    if (hud_.config.snapMode == KeySwitchMode::Latching) {
        if (snapshots_.activeSlot() != prevSlot) {
            settingsDirty_ = true;
        }
        if (snapshots_.isDirty() != prevDirty || snapshots_.isDirty()) {
            livePatchDirty_ = true;
        }
    }
    if (sHeld[0] || sHeld[1] || sHeld[2] || sHeld[3]) {
        uncatchPatchMidiCcs();
        bool occupiedRecall = false;
        for (size_t s = 0u; s < kNumSnapshots; ++s) {
            if (sHeld[s] && snapshots_.isSlotOccupied(static_cast<uint8_t>(s))) {
                occupiedRecall = true;
            }
        }
        if (occupiedRecall) {
            clearAutoPatchHistory();
        } else if (hud_.arpPageOpen) {
            closeAutoPatchPage();
        }
        hud_.snapshotToast = SnapshotToastKind::None;
        hud_.shiftFocus = ShiftFocus::Scene;
    }
    snapshots_.syncHud(hud_);

    if (keyboard_.consumeTapTempoEvent()) {
        if (midiClock_.onTapTempo(hud_.config.clockSync)) {
            settingsDirty_ = true;
        }
        (void)syncClockState();
        triggerCapsuleToast(CapsuleToastKind::TapTempo);
        if (!isMidiHudWakeBlocked() && !hud_.selPageOpen && !hud_.recPageOpen) {
            dismissedByHome_ = false;
            hud_.knobBank = anyPageOpen() ? baseKnobBank() : KnobBankMode::None;
            hud_.mode = HudMode::MasterTempo;
            env_.triggerToast();
        }
    }
    if (keyboard_.consumeHoldToggledEvent()) {
        midiKeybed_.onLatchStateChanged(keyboard_.isKeyHoldLatched());
        triggerCapsuleToast(keyboard_.isKeyHoldLatched() ? CapsuleToastKind::LatchOn
                                                         : CapsuleToastKind::LatchOff);
    }

    checkKeyLoopTouchStart();
    const uint16_t prevModBlack = static_cast<uint16_t>(hud_.heldBlackMask & 0x00FFu);
    const uint16_t prevModWhite = static_cast<uint16_t>(hud_.heldWhiteMask & 0x0FFFu);
    evaluateCombinedKeybed();
    if (!keyboard_.anyKeyHeld() && !midiKeybed_.anyNoteHeld() &&
        !anyMidiConsoleHudHoldActive(true) && midiPunchToastHold_ && env_.holdRemainingSec > 0.0f) {
        const uint8_t pv = savedMidiPunchVoice_ & 3u;
        if (savedMidiPunchKind_ == KeyPunchKind::VoiceCut) {
            const bool muted = (((keyboard_.activeMuteSwitchMask() >> pv) & 1u) != 0u);
            savedMidiPunchVal_ = muted ? 1.0f : 0.0f;
        } else if (savedMidiPunchKind_ == KeyPunchKind::SpotlightSolo) {
            savedMidiPunchVal_ = (((keyboard_.activeSoloLedMask() >> pv) & 1u) != 0u) ? 1.0f : 0.0f;
        }
        hud_.activePunch = savedMidiPunchKind_;
        hud_.activePunchVoice = pv;
        hud_.activePunchValue = savedMidiPunchVal_;
    }
    const bool keepHoldInPerfMask =
        hud_.selPageOpen ||
        (hud_.configPageOpen && hud_.configSubView == ConfigSubView::List &&
         hud_.configCursor == static_cast<uint8_t>(ConfigItemId::PressureTouch));
    const uint16_t newModBlack = static_cast<uint16_t>((hud_.heldBlackMask & 0x00FFu) &
                                                       static_cast<uint16_t>(~prevModBlack));
    const uint16_t newModWhite = static_cast<uint16_t>((hud_.heldWhiteMask & 0x0FFFu) &
                                                       static_cast<uint16_t>(~prevModWhite));
    if (!state_.global.masterRun && !keyboard_.isShiftHeld() && !keepHoldInPerfMask &&
        !hud_.saveArmed && (newModBlack != 0u || newModWhite != 0u)) {
        triggerCapsuleToast(CapsuleToastKind::PressPlay);
    }
    const uint16_t hudBlackMask =
        keepHoldInPerfMask ? hud_.heldBlackMask
                           : static_cast<uint16_t>(hud_.heldBlackMask &
                                                   ~static_cast<uint16_t>(1u << kHoldBlackKeyIdx));
    keys_.anyPerfKeyHeld = (hudBlackMask != 0u) || (hud_.heldWhiteMask != 0u) ||
                           keyboard_.isPhysicalShiftHeld() || midiKeybed_.anyHudHoldActive() ||
                           anyMidiConsoleHudHoldActive(keepHoldInPerfMask);
    if (!hud_.shiftHeld) {
        hud_.shiftFocus = ShiftFocus::Idle;
    } else if (hud_.activePunch == KeyPunchKind::SpotlightSolo) {
        hud_.shiftFocus = ShiftFocus::Idle;
    }
    if (hud_.lastBlackKey != BlackKeyId::Mono || keepHoldInPerfMask || keys_.anyPerfKeyHeld) {
        syncModifierHud();
    }
    syncFocusedColumnMask();
    publishState();
}

bool RuidoController::tryInterceptSaveBlackKey(BlackKeyId key, bool active) noexcept {
    const size_t idx = static_cast<size_t>(key);
    if (idx >= kNumBlackKeys || idx == kShiftBlackKeyIdx) {
        return false;
    }
    const uint16_t bBit = static_cast<uint16_t>(1u << idx);
    if ((saveSwallowedBlackMask_ & bBit) != 0u) {
        if (!active) {
            saveSwallowedBlackMask_ &= static_cast<uint16_t>(~bBit);
        }
        return true;
    }
    if (!active || !hud_.saveArmed || (hud_.heldBlackMask & bBit) != 0u) {
        return false;
    }
    saveSwallowedBlackMask_ |= bBit;
    triggerUnassignedFeedback(phantomBlackKeyChannel(idx));
    return true;
}

void RuidoController::commitOrDeferKeyboardChange() noexcept {
    if (keyBatchActive_) {
        keyBatchDirty_ = true;
        return;
    }
    applyKeyboardPerformanceChange();
}

void RuidoController::endKeyBatch() noexcept {
    keyBatchActive_ = false;
    if (keyBatchDirty_) {
        keyBatchDirty_ = false;
        applyKeyboardPerformanceChange();
    }
}

void RuidoController::onBlackKeyEvent(BlackKeyId key, bool pressed) noexcept {
    if (static_cast<size_t>(key) >= kNumBlackKeys || tryInterceptSaveBlackKey(key, pressed)) {
        return;
    }
    if (pressed) {
        clearMidiAdjustHolds();
        midiPunchToastHold_ = false;
        savedMidiPunchKind_ = KeyPunchKind::None;
    }
    if (key == BlackKeyId::ScopeFreezeKey && pressed && !keyboard_.isShiftHeld()) {
        snapShiftBlinkToPeak();
        hud_.shiftFocus = ShiftFocus::Idle;
        triggerCapsuleToast(CapsuleToastKind::None);
    }
    keyboard_.setBlackGate(key, pressed);
    hud_.lastBlackKey = key;
    commitOrDeferKeyboardChange();
}

void RuidoController::onBlackKeyPressure(BlackKeyId key, float pressure) noexcept {
    if (static_cast<size_t>(key) >= kNumBlackKeys ||
        tryInterceptSaveBlackKey(key, pressure > 0.001f)) {
        return;
    }
    if (pressure > 0.001f) {
        midiPunchToastHold_ = false;
        savedMidiPunchKind_ = KeyPunchKind::None;
    }
    if (key == BlackKeyId::ScopeFreezeKey && pressure > 0.001f && !keyboard_.isShiftHeld()) {
        snapShiftBlinkToPeak();
        hud_.shiftFocus = ShiftFocus::Idle;
        triggerCapsuleToast(CapsuleToastKind::None);
    }
    keyboard_.setBlackPressure(key, pressure);
    hud_.lastBlackKey = key;
    commitOrDeferKeyboardChange();
}

bool RuidoController::tryInterceptSnapSaveKey(uint8_t whiteKeyIndex, bool active) noexcept {
    if (whiteKeyIndex >= kNumWhiteKeys) {
        return false;
    }
    const uint16_t wBit = static_cast<uint16_t>(1u << whiteKeyIndex);
    if ((saveSwallowedWhiteMask_ & wBit) != 0u) {
        if (!active) {
            saveSwallowedWhiteMask_ &= static_cast<uint16_t>(~wBit);
        }
        return true;
    }
    if (!active || !hud_.saveArmed) {
        return false;
    }
    if (whiteKeyIndex < kSceneWhiteKeyBase || whiteKeyIndex >= kSceneWhiteKeyBase + kNumSnapshots) {
        if ((hud_.heldWhiteMask & wBit) != 0u) {
            return false;
        }
        saveSwallowedWhiteMask_ |= wBit;
        triggerUnassignedFeedback(phantomWhiteKeyChannel(whiteKeyIndex));
        return true;
    }
    const uint8_t slot = static_cast<uint8_t>(whiteKeyIndex - kSceneWhiteKeyBase);
    const uint8_t sBit = static_cast<uint8_t>(1u << slot);
    saveSwallowedWhiteMask_ |= wBit;
    const SavePageMode pageMode = hud_.savePageMode;
    if (pageMode == SavePageMode::Delete && !snapshots_.isSlotOccupied(slot)) {
        // Unassigned feedback (CRT ripple + 120 ms 15% glint) on 0%-dark EMPTY slot in DELETE SCENE
        triggerUnassignedFeedback(phantomWhiteKeyChannel(whiteKeyIndex));
        return true;
    }
    hud_.saveArmed = false;
    hud_.savePageMode = SavePageMode::Store;
    setLatchedPage(HudMode::None, ButtonId::Count);
    hud_.snapshotToastSlot = slot;
    if (pageMode == SavePageMode::Delete) {
        const bool deleted = snapshots_.deleteSlot(slot, state_);
        hud_.snapshotToast = deleted ? SnapshotToastKind::Deleted : SnapshotToastKind::None;
        if (deleted) {
            savedSlotMask_ |= sBit;
            settingsDirty_ = true;
            livePatchDirty_ = true;
        }
    } else if (pageMode == SavePageMode::Init) {
        snapshots_.initSlot(slot, state_);
        clearAutoPatchHistory();
        hud_.snapshotToast = SnapshotToastKind::Initialized;
        savedSlotMask_ |= sBit;
        settingsDirty_ = true;
        livePatchDirty_ = true;
    } else {
        snapshots_.saveSlot(slot, state_);
        clearAutoPatchHistory();
        hud_.snapshotToast = SnapshotToastKind::Saved;
        savedSlotMask_ |= sBit;
        settingsDirty_ = true;
        livePatchDirty_ = true;
    }
    uncatchPatchMidiCcs();
    snapshots_.syncHud(hud_);
    evaluateCombinedKeybed();
    hud_.knobBank = KnobBankMode::None;
    triggerHud(HudMode::SnapshotSlot, slot, kNoFocusedKnob);
    publishState();
    return true;
}

bool RuidoController::loadSnapshotSlot(uint8_t slot, const PatchSnapshot& snap) noexcept {
    if (!snapshots_.loadSlotBinary(slot, snap, state_)) {
        return false;
    }
    uncatchPatchMidiCcs();
    snapshots_.syncHud(hud_);
    evaluateCombinedKeybed();
    publishState();
    return true;
}

bool RuidoController::loadLivePatch(const PatchSnapshot& snap) noexcept {
    if (!snapshots_.restoreLiveSnapshot(snap, state_)) {
        return false;
    }
    uncatchPatchMidiCcs();
    snapshots_.syncHud(hud_);
    evaluateCombinedKeybed();
    publishState();
    return true;
}

DeviceSettingsBlob RuidoController::exportSettings() const noexcept {
    return encodeDeviceSettings(hud_.config, state_.global, keyboard_.model(),
                                snapshots_.activeSlot(), midiClock_.internalBpm());
}

bool RuidoController::loadSettings(const DeviceSettingsBlob& blob) noexcept {
    GlobalConfigState nextCfg = hud_.config;
    GlobalParams nextGlobal = state_.global;
    KeyboardModel nextModel = keyboard_.model();
    uint8_t nextSlot = snapshots_.activeSlot();
    float nextInternalBpm = midiClock_.internalBpm();
    if (!decodeDeviceSettings(blob, nextCfg, nextGlobal, nextModel, nextSlot, &nextInternalBpm)) {
        return false;
    }
    hud_.config = nextCfg;
    state_.global = nextGlobal;
    midiClock_.setInternalBpm(nextInternalBpm);
    keyboard_.setModel(nextModel);
    keyboard_.syncConfig(hud_.config);
    midiKeybed_.releaseAllHeld(keyboard_);
    midiKeybed_.onLatchStateChanged(keyboard_.isKeyHoldLatched());
    midiNotes_.syncConfig(hud_.config);
    snapshots_.selectActiveSlotImmediate(nextSlot, state_);
    uncatchPatchMidiCcs();
    snapshots_.syncHud(hud_);
    (void)syncClockState();
    evaluateCombinedKeybed();
    publishState();
    return true;
}

void RuidoController::onWhiteKeyGate(uint8_t whiteKeyIndex, bool pressed) noexcept {
    if (whiteKeyIndex >= kNumWhiteKeys || tryInterceptSnapSaveKey(whiteKeyIndex, pressed)) {
        return;
    }
    if (pressed) {
        clearMidiAdjustHolds();
        midiPunchToastHold_ = false;
        savedMidiPunchKind_ = KeyPunchKind::None;
    }
    keyboard_.setWhiteGate(whiteKeyIndex, pressed);
    commitOrDeferKeyboardChange();
}

void RuidoController::onWhiteKeyPressure(uint8_t whiteKeyIndex, float pressure) noexcept {
    if (whiteKeyIndex >= kNumWhiteKeys ||
        tryInterceptSnapSaveKey(whiteKeyIndex, pressure > 0.001f)) {
        return;
    }
    if (pressure > 0.001f) {
        midiPunchToastHold_ = false;
        savedMidiPunchKind_ = KeyPunchKind::None;
    }
    keyboard_.setWhitePressure(whiteKeyIndex, pressure);
    commitOrDeferKeyboardChange();
}

void RuidoController::tick(float dtSec, const EngineTelemetry& telemetry,
                           void (*coProcYield)() noexcept) noexcept {
    const float dt = clampf(dtSec, 0.0f, 0.25f);
    ++arpTickCounter_;
    const bool running = state_.global.masterRun;
    liveStutterMask_ = running ? telemetry.stutterGateMask.load(std::memory_order_relaxed) : 0x0Fu;
    for (size_t i = 0u; i < kNumVoiceLfos; ++i) {
        const float lv =
            running ? clampf(telemetry.lfoOutput[i].load(std::memory_order_relaxed), -1.0f, 1.0f)
                    : 0.0f;
        liveLfoQ7_[i] = static_cast<int8_t>(lv * 127.0f + ((lv >= 0.0f) ? 0.5f : -0.5f));
    }
    if (dt > 0.0f) {
        const auto decByte = [](uint8_t& v, uint32_t dec) noexcept {
            v = (v > dec) ? static_cast<uint8_t>(v - dec) : 0u;
        };
        const uint32_t peakL = static_cast<uint32_t>(
            clampf(telemetry.peakLeft.load(std::memory_order_relaxed), 0.0f, 1.0f) * 65535.0f);
        const uint32_t peakR = static_cast<uint32_t>(
            clampf(telemetry.peakRight.load(std::memory_order_relaxed), 0.0f, 1.0f) * 65535.0f);
        autoPatch_.stirEntropy(arpTickCounter_ ^ (peakL << 1u) ^ (peakR << 17u));
        const uint32_t decQ8 =
            static_cast<uint32_t>(clampf(dt * (1.0f / 0.350f), 0.0f, 1.0f) * 255.0f + 0.99f);
        const uint32_t adjDec =
            static_cast<uint32_t>(clampf(dt * (1.0f / 0.850f), 0.0f, 1.0f) * 255.0f + 0.99f);
        for (size_t k = 0u; k < kNumOscillators; ++k) {
            decByte(knobTurnHoldQ8_[k], decQ8);
            decByte(midiCcAdjustHoldQ8_[k], adjDec);
        }
        decByte(macroAdjustHoldQ8_, adjDec);
        decByte(hud_.midiPulseQ8,
                static_cast<uint32_t>(clampf(dt * (1.0f / 0.160f), 0.0f, 1.0f) * 255.0f + 0.99f));
        const uint32_t aDec =
            static_cast<uint32_t>(clampf(dt * (1.0f / 0.180f), 0.0f, 1.0f) * 255.0f + 0.99f);
        decByte(hud_.arpPulseQ8, aDec);
        decByte(hud_.keyLoopPulseQ8, aDec);
    }
    (void)midiClock_.step(dt, hud_.config.clockSync);
    bool stateNeedPublish = syncClockState();
    if (stepFxMorphReset(dt)) {
        stateNeedPublish = true;
    }
    stepShiftRecHold(dt);
    checkKeyLoopTouchStart();
    {
        std::array<uint8_t, GestureLooper::kNumPads> rawPads{};
        uint32_t heldMask20 = 0u;
        keyboard_.exportPhysicalPadPressuresQ8(rawPads, heldMask20);
        bool autoClosed = false;
        bool wrapPulse = false;
        const bool loopOverlayChanged =
            looper_.step(dt, state_.global.masterRun, hud_.effectiveClockBpm, rawPads, heldMask20,
                         autoClosed, wrapPulse);
        if (wrapPulse || autoClosed) {
            hud_.keyLoopPulseQ8 = 255u;
        }
        looper_.syncHud(hud_);
        if (autoClosed && hud_.recPageOpen) {
            hud_.knobBank = baseKnobBank();
        }
        if (loopOverlayChanged) {
            keyboard_.setLoopPadOverlay(looper_.blackOverlayQ16(), looper_.whiteOverlayQ16(),
                                        looper_.blackOverlayMask(), looper_.whiteOverlayMask());
            evaluateCombinedKeybed();
            stateNeedPublish = true;
        }
    }
    if (stateNeedPublish) {
        publishState();
    }
    if (hud_.midiActivitySeen) {
        if (!hud_.seqPageOpen && !hud_.midiClockSynced && hud_.midiVoiceHeldMask == 0u &&
            !midiKeybed_.anyNoteHeld() && (midiSwitchCcMask_ | midiSwitchNoteMask_) == 0u) {
            constexpr float kMidiSilenceTimeoutSec = 30.0f;
            midiSilenceSec_ += dt;
            if (midiSilenceSec_ >= kMidiSilenceTimeoutSec) {
                hud_.midiActivitySeen = false;
                midiSilenceSec_ = 0.0f;
                midiNotes_.clearSession();
                uncatchOverlayMidiCcs();
                publishState();
            }
        } else {
            midiSilenceSec_ = 0.0f;
        }
    }
    if (state_.global.masterRun) {
        midiPressPlayQuietSec_ = 0.0f;
        midiPressPlayArmed_ = false;
    } else if (hud_.midiVoiceHeldMask == 0u && !midiKeybed_.anyNoteHeld()) {
        constexpr float kMidiPressPlayArmQuietSec = 1.5f;
        if (!midiPressPlayArmed_) {
            midiPressPlayQuietSec_ += dt;
            if (midiPressPlayQuietSec_ >= kMidiPressPlayArmQuietSec) {
                midiPressPlayArmed_ = true;
            }
        }
    } else {
        midiPressPlayQuietSec_ = 0.0f;
    }
    std::array<bool, kNumSnapshots> snapHeld{};
    std::array<float, kNumSnapshots> snapPress{};
    effectiveSnapKeys(snapHeld, snapPress);
    const bool wasTransitioning = snapshots_.isTransitioning();
    if (snapshots_.step(dt, snapHeld, snapPress, hud_.config.snapMode, state_)) {
        uncatchPatchMidiCcs();
        if (hud_.config.snapMode == KeySwitchMode::Latching &&
            (snapshots_.isDirty() || !snapshots_.isTransitioning())) {
            livePatchDirty_ = true;
        }
        snapshots_.syncHud(hud_);
        if (coProcYield != nullptr) {
            coProcYield();
        }
        evaluateCombinedKeybed();
        publishState();
    } else if (wasTransitioning != snapshots_.isTransitioning()) {
        snapshots_.syncHud(hud_);
    }
    if (coProcYield != nullptr) {
        coProcYield();
    }

    const bool modPinned = hud_.rateHoldActive;
    const bool momentaryPinned = keys_.isAnyMomentaryHudHoldActive(hud_.scopeFrozen) ||
                                 (hud_.rateHoldActive && knobTurnedDuringRateHold_);
    const bool switchLatched = (latchedHudMode_ != HudMode::None) || midiPeekActive_;
    hud_.modifierHeld = modPinned;

    bool toastExpired = false;
    bool dissolvedToIdle = false;
    env_.step(dt, momentaryPinned, switchLatched, toastExpired, dissolvedToIdle, hud_.opacity);
    if (toastExpired) {
        midiPunchToastHold_ = false;
        savedMidiPunchKind_ = KeyPunchKind::None;
        clearKnobFocus();
        if (midiPeekActive_) {
            if (!keys_.isAnyPerformanceKeyHeld()) {
                endMidiPeekAndRestore();
            }
        } else if (keys_.isAnyPerformanceKeyHeld()) {
            restoreOrDissolveHud();
        } else {
            restoreLatchedFields();
        }
    }
    if (dissolvedToIdle) {
        midiPunchToastHold_ = false;
        savedMidiPunchKind_ = KeyPunchKind::None;
        if (midiPeekActive_) {
            endMidiPeekAndRestore();
        } else {
            dismissedByHome_ = false;
            hud_.mode = HudMode::None;
            hud_.knobBank = baseKnobBank();
            clearKnobFocus();
        }
    }
    syncFocusedColumnMask();
    stepMidiPickupHud(dt);
    syncActiveAdjustMask();
    stepCapsuleToast(dt);
    if (coProcYield != nullptr) {
        coProcYield();
    }

    updateLeds(dt, telemetry);
    const auto mkSnapHeld = midiKeybed_.snapKeysHeld();
    const bool extSceneHold = mkSnapHeld[0] || mkSnapHeld[1] || mkSnapHeld[2] || mkSnapHeld[3];
    const MidiOutSyncInput midiSync{
        state_, hud_, midiFineSemis_, midiPitchAnchorHz_, midiNotes_.baseDecayCc72(), extSceneHold,
    };
    midiOut_.step(dt, midiSync);
}

void RuidoController::updateLeds(float dtSec, const EngineTelemetry& telemetry) noexcept {
    // 1. Compute steady functional panel button LEDs + synchronized breath/LFO phases
    const float punchEnergy01 = keyboard_.maxHeldPressure();
    const LedInputContext ctx{state_, hud_, telemetry, punchEnergy01};
    stepAndComputePanelLeds(dtSec, ctx, ledSmooth_, leds_);
    hud_.savePulseQ8 =
        static_cast<uint8_t>(clampf(ledSmooth_.savePulse01, 0.0f, 1.0f) * 255.0f + 0.5f);
    // 0.50 Hz slow SAVE-style pulse (exact 500x multiple of 1000 s animPhase wrap, 5x slower than
    // SAVE's 2.50 Hz flash) for SHIFT OP1..OP3
    const float blinkPhase =
        wrapLfoPhase01(ledSmooth_.animPhase * kShiftModelPulseHz +
                       static_cast<float>(shiftBlinkPhaseQ8_) * (1.0f / 256.0f));
    const float shiftBlink01 = 0.5f * (1.0f + evalAnalogSine(blinkPhase));
    hud_.shiftBlinkQ8 = static_cast<uint8_t>(clampf(shiftBlink01, 0.0f, 1.0f) * 255.0f + 0.5f);

    // 2. Compute 27-key zones + momentary full-device 42-LED punch-in choreography + unassigned
    // glints
    keyboard_.stepAndComputeKeyLeds(dtSec, ledSmooth_.animPhase, state_, hud_, telemetry, leds_);
    if (!keyboard_.hasActiveEffectivePads()) {
        midiKeybed_.choreographCrossModelLedsIfIdle(
            keyboard_.model(), ledSmooth_.animPhase, state_, hud_,
            telemetry.stutterGateMask.load(std::memory_order_relaxed),
            telemetry.rhythmPhase.load(std::memory_order_relaxed), leds_);
    }
    hud_.modeWipeQ8 = keyboard_.modeWipeQ8();
    applyPresetKnobSceneLeds(dtSec, hud_, env_.holdRemainingSec > 0.0f, ledSmooth_, leds_);
    applyUnassignedLedGlints(ledSmooth_, leds_);
}

} // namespace ruido
