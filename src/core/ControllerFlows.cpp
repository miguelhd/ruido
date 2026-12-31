#include "core/DspMath.h"
#include "core/RuidoController.h"

namespace ruido {

namespace {

constexpr uint16_t kCapsuleFadeTenthsMs = 1500u;  // 150.0 ms fade-in / fade-out
constexpr uint16_t kCapsuleHoldTenthsMs = 10000u; // 1000.0 ms (1.0 s) hold
constexpr uint16_t kCapsuleTotalTenthsMs =
    static_cast<uint16_t>(kCapsuleFadeTenthsMs + kCapsuleHoldTenthsMs + kCapsuleFadeTenthsMs);

uint8_t computeCapsuleAlphaQ8(uint16_t timerTenthsMs) noexcept {
    if (timerTenthsMs == 0u) {
        return 0u;
    }
    constexpr uint16_t kHoldStartTenthsMs =
        static_cast<uint16_t>(kCapsuleFadeTenthsMs + kCapsuleHoldTenthsMs);
    if (timerTenthsMs > kHoldStartTenthsMs) {
        const uint16_t elapsed = static_cast<uint16_t>(kCapsuleTotalTenthsMs - timerTenthsMs);
        const float t =
            static_cast<float>(elapsed) * (1.0f / static_cast<float>(kCapsuleFadeTenthsMs));
        const uint8_t a8 = static_cast<uint8_t>(smoothstep01(t) * 255.0f + 0.5f);
        return (a8 > 0u) ? a8 : 1u;
    }
    if (timerTenthsMs >= kCapsuleFadeTenthsMs) {
        return 255u;
    }
    const float t =
        static_cast<float>(timerTenthsMs) * (1.0f / static_cast<float>(kCapsuleFadeTenthsMs));
    return static_cast<uint8_t>(smoothstep01(t) * 255.0f + 0.5f);
}

} // namespace

void RuidoController::triggerCapsuleToast(CapsuleToastKind kind) noexcept {
    if (kind == CapsuleToastKind::None) {
        capsuleTimerTenthsMs_ = 0u;
        hud_.capsuleToast = CapsuleToastKind::None;
        hud_.capsuleAlphaQ8 = 0u;
        return;
    }
    constexpr uint16_t kHoldStartTenthsMs =
        static_cast<uint16_t>(kCapsuleFadeTenthsMs + kCapsuleHoldTenthsMs);
    hud_.capsuleToast = kind;
    if (capsuleTimerTenthsMs_ == 0u) {
        capsuleTimerTenthsMs_ = kCapsuleTotalTenthsMs;
    } else if (capsuleTimerTenthsMs_ < kCapsuleFadeTenthsMs) {
        capsuleTimerTenthsMs_ =
            static_cast<uint16_t>(kCapsuleTotalTenthsMs - capsuleTimerTenthsMs_);
    } else if (capsuleTimerTenthsMs_ <= kHoldStartTenthsMs) {
        capsuleTimerTenthsMs_ = kHoldStartTenthsMs;
    }
    hud_.capsuleAlphaQ8 = computeCapsuleAlphaQ8(capsuleTimerTenthsMs_);
}

void RuidoController::stepCapsuleToast(float dtSec) noexcept {
    if (capsuleTimerTenthsMs_ == 0u) {
        hud_.capsuleToast = CapsuleToastKind::None;
        hud_.capsuleAlphaQ8 = 0u;
        return;
    }
    if (hud_.capsuleToast == CapsuleToastKind::PressPlay && state_.global.masterRun) {
        capsuleTimerTenthsMs_ = 0u;
        hud_.capsuleToast = CapsuleToastKind::None;
        hud_.capsuleAlphaQ8 = 0u;
        return;
    }
    const bool isRateCapsule = (hud_.capsuleToast == CapsuleToastKind::Fine ||
                                hud_.capsuleToast == CapsuleToastKind::Coarse);
    const bool isShiftCapsule = (hud_.capsuleToast == CapsuleToastKind::Shift);
    if (isRateCapsule && !hud_.rateHoldActive) {
        capsuleTimerTenthsMs_ = 0u;
        hud_.capsuleToast = CapsuleToastKind::None;
        hud_.capsuleAlphaQ8 = 0u;
        return;
    }
    constexpr uint16_t kHoldStartTenthsMs =
        static_cast<uint16_t>(kCapsuleFadeTenthsMs + kCapsuleHoldTenthsMs);
    const uint32_t stepTenths = static_cast<uint32_t>(dtSec * 10000.0f + 0.5f);
    if ((isRateCapsule && hud_.rateHoldActive) || (isShiftCapsule && hud_.midiShiftHeld)) {
        if (capsuleTimerTenthsMs_ > kHoldStartTenthsMs) {
            const uint32_t remFade = capsuleTimerTenthsMs_ - kHoldStartTenthsMs;
            capsuleTimerTenthsMs_ = (stepTenths >= remFade)
                                        ? kHoldStartTenthsMs
                                        : static_cast<uint16_t>(capsuleTimerTenthsMs_ - stepTenths);
        } else {
            capsuleTimerTenthsMs_ = kHoldStartTenthsMs;
        }
        hud_.capsuleAlphaQ8 = computeCapsuleAlphaQ8(capsuleTimerTenthsMs_);
        return;
    }
    if (isShiftCapsule && !hud_.midiShiftHeld) {
        // Released MIDI SHIFT: if already at 100% hold, begin smooth 150 ms fade-out immediately;
        // if tapped very briefly while still fading in, hold briefly (180 ms) after fade-in so the
        // SHIFT pill always flashes legibly even on quick taps.
        constexpr uint16_t kQuickTapCapTenthsMs =
            static_cast<uint16_t>(kCapsuleFadeTenthsMs + 1800u);
        if (capsuleTimerTenthsMs_ <= kHoldStartTenthsMs &&
            capsuleTimerTenthsMs_ > kQuickTapCapTenthsMs) {
            capsuleTimerTenthsMs_ = (capsuleTimerTenthsMs_ == kHoldStartTenthsMs)
                                        ? kCapsuleFadeTenthsMs
                                        : kQuickTapCapTenthsMs;
        }
    }
    if (stepTenths >= capsuleTimerTenthsMs_) {
        capsuleTimerTenthsMs_ = 0u;
        hud_.capsuleToast = CapsuleToastKind::None;
        hud_.capsuleAlphaQ8 = 0u;
        return;
    }
    capsuleTimerTenthsMs_ = static_cast<uint16_t>(capsuleTimerTenthsMs_ - stepTenths);
    hud_.capsuleAlphaQ8 = computeCapsuleAlphaQ8(capsuleTimerTenthsMs_);
    if (hud_.capsuleAlphaQ8 == 0u && capsuleTimerTenthsMs_ < kCapsuleFadeTenthsMs) {
        capsuleTimerTenthsMs_ = 0u;
        hud_.capsuleToast = CapsuleToastKind::None;
    }
}

void RuidoController::closeAutoPatchPage() noexcept {
    hud_.arpPageOpen = false;
    hud_.arpPulseQ8 = 0u;
    if (midiPeekActive_ && midiPeekSave_.arpPageOpen) {
        midiPeekSave_.arpPageOpen = false;
        if (midiPeekSave_.latchedHudMode == HudMode::AutoPatch) {
            midiPeekSave_.latchedHudMode = HudMode::None;
            midiPeekSave_.latchedButton = ButtonId::Count;
        }
        midiPeekActive_ = false;
        midiPeekSave_ = {};
    }
    if (latchedHudMode_ == HudMode::AutoPatch) {
        setLatchedPage(HudMode::None, ButtonId::Count);
    }
}

void RuidoController::clearAutoPatchHistory() noexcept {
    closeAutoPatchPage();
    hud_.arpRollNum = 0u;
    hud_.arpUndoCount = 0u;
    arpRollPristine_ = false;
    autoPatch_.clearUndo();
}

void RuidoController::checkpointAutoPatchBeforeManualEdit() noexcept {
    if (hud_.arpPageOpen) {
        closeAutoPatchPage();
    }
    if (arpRollPristine_ && hud_.arpRollNum > 0u) {
        const PatchSnapshot snap = encodePatchSnapshot(state_);
        autoPatch_.pushUndo(snap, snapshots_.activeSlot(), snapshots_.isDirty(), hud_.arpRollNum);
        hud_.arpUndoCount = autoPatch_.undoCount();
        arpRollPristine_ = false;
    }
}

void RuidoController::triggerAutoRuidoPatch() noexcept {
    if (hud_.configPageOpen && (hud_.configSubView == ConfigSubView::FactoryResetConfirm ||
                                hud_.configSubView == ConfigSubView::CleanInitConfirm)) {
        return;
    }
    if (!hud_.arpPageOpen) {
        resetPageNav();
        hud_.arpPageOpen = true;
        hud_.arpUndoCount = autoPatch_.undoCount();
        hud_.knobBank = KnobBankMode::None;
        latchSwitchHud(HudMode::AutoPatch, ButtonId::Arp);
        return;
    }
    if (!state_.global.masterRun) {
        triggerCapsuleToast(CapsuleToastKind::PressPlay);
        hud_.knobBank = KnobBankMode::None;
        latchSwitchHud(HudMode::AutoPatch, ButtonId::Arp);
        return;
    }
    const bool onCleanScene =
        !snapshots_.isDirty() && snapshots_.isSlotOccupied(snapshots_.activeSlot());
    const PatchSnapshot prevSnap =
        onCleanScene ? snapshots_.slotBinary(snapshots_.activeSlot()) : encodePatchSnapshot(state_);
    autoPatch_.stirEntropy(prevSnap.crc32 ^ arpTickCounter_);
    snapshots_.cancelMomentaryIfActive(state_);
    autoPatch_.pushUndo(prevSnap, snapshots_.activeSlot(), snapshots_.isDirty(), hud_.arpRollNum);

    PatchFrame next{};
    (void)autoPatch_.generateNext(next);
    applyPatchFrame(next, state_);
    uncatchPatchMidiCcs();
    snapshots_.notifyManualEdit(state_);
    snapshots_.syncHud(hud_);
    livePatchDirty_ = true;

    hud_.arpRollNum = (hud_.arpRollNum < 255u) ? static_cast<uint8_t>(hud_.arpRollNum + 1u) : 255u;
    ++hud_.arpRollSeq;
    hud_.arpUndoCount = autoPatch_.undoCount();
    arpRollPristine_ = true;
    hud_.arpPulseQ8 = 255u;
    hud_.knobBank = KnobBankMode::None;
    latchSwitchHud(HudMode::AutoPatch, ButtonId::Arp);
    evaluateCombinedKeybed();
    publishState();
}

void RuidoController::undoAutoRuidoPatch() noexcept {
    if (hud_.configPageOpen && (hud_.configSubView == ConfigSubView::FactoryResetConfirm ||
                                hud_.configSubView == ConfigSubView::CleanInitConfirm)) {
        return;
    }
    if (!hud_.arpPageOpen && !autoPatch_.canUndo()) {
        triggerUnassignedFeedback(phantomPinSlot(ButtonId::Arp));
        return;
    }
    if (!hud_.arpPageOpen) {
        resetPageNav();
        hud_.arpPageOpen = true;
        setLatchedPage(HudMode::AutoPatch, ButtonId::Arp);
    }
    hud_.shiftFocus = ShiftFocus::Undo;
    ArpUndoEntry entry{};
    if (!autoPatch_.popUndo(entry)) {
        hud_.arpUndoCount = 0u;
        arpRollPristine_ = false;
        hud_.mode = HudMode::AutoPatch;
        hud_.knobBank = KnobBankMode::None;
        env_.latchPage();
        triggerUnassignedFeedback(phantomPinSlot(ButtonId::Arp));
        return;
    }

    if (!entry.wasDirty && snapshots_.isSlotOccupied(entry.activeSlot) &&
        snapshots_.slotBinary(entry.activeSlot).crc32 == entry.snapshot.crc32) {
        snapshots_.selectActiveSlotImmediate(entry.activeSlot, state_);
    } else {
        snapshots_.cancelMomentaryIfActive(state_);
        applyPatchFrame(decodePatchSnapshot(entry.snapshot), state_);
        snapshots_.notifyManualEdit(state_);
    }
    uncatchPatchMidiCcs();
    snapshots_.syncHud(hud_);
    livePatchDirty_ = true;
    evaluateCombinedKeybed();
    publishState();

    hud_.arpRollNum = entry.prevRollNum;
    ++hud_.arpRollSeq;
    hud_.arpUndoCount = autoPatch_.undoCount();
    arpRollPristine_ = (hud_.arpRollNum > 0u);
    hud_.arpPulseQ8 = 255u;
    setLatchedPage(HudMode::AutoPatch, ButtonId::Arp);
    hud_.mode = HudMode::AutoPatch;
    hud_.knobBank = KnobBankMode::None;
    env_.latchPage();
}

void RuidoController::checkKeyLoopTouchStart() noexcept {
    if (!hud_.recPageOpen || looper_.state() != KeyLoopState::Empty || !state_.global.masterRun ||
        keyboard_.isShiftHeld() || hud_.saveArmed) {
        return;
    }
    std::array<uint8_t, GestureLooper::kNumPads> rawPads{};
    uint32_t heldMask20 = 0u;
    keyboard_.exportPhysicalPadPressuresQ8(rawPads, heldMask20);
    if (heldMask20 != 0u) {
        const bool synced = hud_.midiClockSynced || (keyboard_.model() == KeyboardModel::RhythmLab);
        looper_.beginRecording(synced, rawPads);
        looper_.syncHud(hud_);
    }
}

void RuidoController::triggerKeyLoopButton() noexcept {
    if (hud_.configPageOpen && (hud_.configSubView == ConfigSubView::FactoryResetConfirm ||
                                hud_.configSubView == ConfigSubView::CleanInitConfirm)) {
        return;
    }
    if (!hud_.recPageOpen) {
        resetPageNav();
        hud_.recPageOpen = true;
        looper_.syncHud(hud_);
        hud_.knobBank = baseKnobBank();
        latchSwitchHud(HudMode::KeyLoop, ButtonId::Rec);
        checkKeyLoopTouchStart();
        return;
    }

    switch (looper_.state()) {
    case KeyLoopState::Empty:
        resetPageNav();
        setLatchedPage(HudMode::None, ButtonId::Count);
        if (keys_.isAnyMomentaryHudHoldActive(hud_.scopeFrozen)) {
            syncModifierHud();
        } else if (env_.beginFadeOut()) {
            hud_.mode = HudMode::None;
            hud_.knobBank = KnobBankMode::Frequency;
            hud_.opacity = 0.0f;
        }
        return;
    case KeyLoopState::Recording:
        if (looper_.finishOrDiscardRecording()) {
            hud_.keyLoopPulseQ8 = 255u;
        }
        break;
    case KeyLoopState::Playing:
        if (!state_.global.masterRun) {
            triggerCapsuleToast(CapsuleToastKind::PressPlay);
            hud_.knobBank = baseKnobBank();
            latchSwitchHud(HudMode::KeyLoop, ButtonId::Rec);
            return;
        }
        looper_.advanceTransportOnRecTap();
        break;
    case KeyLoopState::Overdub:
        looper_.advanceTransportOnRecTap();
        break;
    case KeyLoopState::Paused:
        return;
    }

    bool autoClosed = false;
    bool wrapPulse = false;
    std::array<uint8_t, GestureLooper::kNumPads> rawPads{};
    uint32_t heldMask20 = 0u;
    keyboard_.exportPhysicalPadPressuresQ8(rawPads, heldMask20);
    (void)looper_.step(0.0f, state_.global.masterRun, hud_.effectiveClockBpm, rawPads, heldMask20,
                       autoClosed, wrapPulse);
    keyboard_.setLoopPadOverlay(looper_.blackOverlayQ16(), looper_.whiteOverlayQ16(),
                                looper_.blackOverlayMask(), looper_.whiteOverlayMask());
    looper_.syncHud(hud_);
    hud_.knobBank = baseKnobBank();
    latchSwitchHud(HudMode::KeyLoop, ButtonId::Rec);
    evaluateCombinedKeybed();
    publishState();
}

void RuidoController::beginShiftRecHold() noexcept {
    if (!looper_.hasLoop()) {
        shiftRecHoldTenthsMs_ = 0u;
        triggerUnassignedFeedback(phantomPinSlot(ButtonId::Rec));
        return;
    }
    shiftRecHoldTenthsMs_ = 1u;
    hud_.shiftFocus = ShiftFocus::ClearLoop;
    if (hud_.recPageOpen) {
        hud_.mode = HudMode::KeyLoop;
        hud_.knobBank = baseKnobBank();
        env_.latchPage();
    } else if (keyboard_.isPhysicalShiftHeld()) {
        hud_.mode = HudMode::ShiftMap;
        hud_.knobBank = KnobBankMode::None;
        env_.latchPage();
    }
}

void RuidoController::toggleKeyLoopPauseFromShift() noexcept {
    bool nowPlaying = false;
    if (!looper_.togglePauseOnShiftRec(nowPlaying)) {
        return;
    }
    hud_.shiftFocus = ShiftFocus::ClearLoop;
    bool autoClosed = false;
    bool wrapPulse = false;
    std::array<uint8_t, GestureLooper::kNumPads> rawPads{};
    uint32_t heldMask20 = 0u;
    keyboard_.exportPhysicalPadPressuresQ8(rawPads, heldMask20);
    (void)looper_.step(0.0f, state_.global.masterRun, hud_.effectiveClockBpm, rawPads, heldMask20,
                       autoClosed, wrapPulse);
    keyboard_.setLoopPadOverlay(looper_.blackOverlayQ16(), looper_.whiteOverlayQ16(),
                                looper_.blackOverlayMask(), looper_.whiteOverlayMask());
    looper_.syncHud(hud_);
    hud_.keyLoopPulseQ8 = 255u;
    if (hud_.recPageOpen) {
        hud_.mode = HudMode::KeyLoop;
        hud_.knobBank = baseKnobBank();
        env_.latchPage();
    } else {
        triggerCapsuleToast(nowPlaying ? CapsuleToastKind::LoopPlaying
                                       : CapsuleToastKind::LoopPaused);
        if (keyboard_.isPhysicalShiftHeld()) {
            hud_.mode = HudMode::ShiftMap;
            hud_.knobBank = KnobBankMode::None;
            env_.latchPage();
        }
    }
    evaluateCombinedKeybed();
    publishState();
}

void RuidoController::stepShiftRecHold(float dtSec) noexcept {
    if (shiftRecHoldTenthsMs_ == 0u) {
        return;
    }
    if (!looper_.hasLoop()) {
        shiftRecHoldTenthsMs_ = 0u;
        return;
    }
    if (!keyboard_.isShiftHeld()) {
        return;
    }
    constexpr uint32_t kShiftRecEraseTenthsMs = 10000u; // 1000.0 ms (1.0 s) hold to erase loop
    const uint32_t stepTenths = static_cast<uint32_t>(dtSec * 10000.0f + 0.5f);
    const uint32_t next = static_cast<uint32_t>(shiftRecHoldTenthsMs_) + stepTenths;
    if (next < kShiftRecEraseTenthsMs) {
        shiftRecHoldTenthsMs_ = static_cast<uint16_t>(next);
        return;
    }

    shiftRecHoldTenthsMs_ = 0u;
    looper_.clear();
    keyboard_.setLoopPadOverlay(looper_.blackOverlayQ16(), looper_.whiteOverlayQ16(), 0u, 0u);
    looper_.syncHud(hud_);
    hud_.shiftFocus = hud_.recPageOpen ? ShiftFocus::ClearLoop : ShiftFocus::Idle;
    hud_.keyLoopPulseQ8 = 255u;
    triggerCapsuleToast(CapsuleToastKind::LoopErased);
    if (hud_.recPageOpen) {
        hud_.mode = HudMode::KeyLoop;
        hud_.knobBank = KnobBankMode::None;
        env_.latchPage();
    } else if (keyboard_.isPhysicalShiftHeld()) {
        hud_.mode = HudMode::ShiftMap;
        hud_.knobBank = KnobBankMode::None;
        env_.latchPage();
    }
    evaluateCombinedKeybed();
    publishState();
}

void KeyboardEngine::toggleKeyHoldFromMidi() noexcept {
    if (holdActive_) {
        clearKeyHold();
    } else {
        holdActive_ = true;
        repressBlackMask_ = 0u;
        repressWhiteMask_ = 0u;
        for (size_t k = 0u; k < kNumTopMacroKeys; ++k) {
            const uint16_t bit = static_cast<uint16_t>(1u << k);
            if (isBlackHeld(k) && (shiftSwallowedBlackMask_ & bit) == 0u) {
                latchedBlackMask_ |= bit;
                latchedBlackPressureQ16_[k] = blackPressureQ16_[k];
            }
        }
        for (size_t w = 0u; w < kMuteWhiteKeyBase; ++w) {
            const uint16_t bit = static_cast<uint16_t>(1u << w);
            if (isWhiteHeld(w) && (shiftSwallowedWhiteMask_ & bit) == 0u) {
                latchedWhiteMask_ |= bit;
                latchedWhitePressureQ16_[w] = whitePressureQ16_[w];
            }
        }
    }
    holdToggledEvent_ = true;
}

void KeyboardEngine::setMidiMuteGate(uint8_t voiceIdx, bool pressed) noexcept {
    if (voiceIdx >= kNumOscillators) {
        return;
    }
    const uint8_t bit = static_cast<uint8_t>(1u << voiceIdx);
    const bool wasHeld = ((midiMuteHeldMask_ & bit) != 0u);
    if (pressed) {
        midiMuteHeldMask_ |= bit;
        if (!wasHeld) {
            midiMuteSeq_[voiceIdx] = nextPressSeq();
            onConsoleSoloMuteKeyPress(false, static_cast<uint8_t>(kMuteWhiteKeyBase + voiceIdx), 0u,
                                      config_, latch_);
        }
    } else {
        midiMuteHeldMask_ &= static_cast<uint8_t>(~bit);
        midiMuteSeq_[voiceIdx] = 0u;
    }
}

void KeyboardEngine::setMidiSoloGate(uint8_t voiceIdx, bool pressed) noexcept {
    if (voiceIdx >= kNumOscillators) {
        return;
    }
    const uint8_t bit = static_cast<uint8_t>(1u << voiceIdx);
    const bool wasHeld = ((midiSoloHeldMask_ & bit) != 0u);
    if (pressed) {
        if (!wasHeld) {
            midiSoloSeq_[voiceIdx] = nextPressSeq();
            const uint8_t activeSolos =
                static_cast<uint8_t>(midiSoloHeldMask_ | (isShiftHeld() ? shiftSoloHeldMask_ : 0u));
            onConsoleSoloMuteKeyPress(true, static_cast<uint8_t>(kMuteWhiteKeyBase + voiceIdx),
                                      activeSolos, config_, latch_);
        }
        midiSoloHeldMask_ |= bit;
    } else {
        midiSoloHeldMask_ &= static_cast<uint8_t>(~bit);
        midiSoloSeq_[voiceIdx] = 0u;
    }
}

uint16_t KeyboardEngine::latestActiveLiveSeq() const noexcept {
    uint16_t maxSeq = 0u;
    for (size_t i = 0u; i < kNumTopMacroKeys; ++i) {
        if (isBlackHeld(i) && (shiftSwallowedBlackMask_ & (1u << i)) == 0u &&
            blackPressSeq_[i] > maxSeq) {
            maxSeq = blackPressSeq_[i];
        }
        if (((midiBlackMask_ >> i) & 1u) != 0u && midiBlackSeq_[i] > maxSeq) {
            maxSeq = midiBlackSeq_[i];
        }
    }
    for (size_t w = 0u; w < kNumWhiteKeys; ++w) {
        if (isWhiteHeld(w) && (shiftSwallowedWhiteMask_ & (1u << w)) == 0u &&
            whitePressSeq_[w] > maxSeq) {
            maxSeq = whitePressSeq_[w];
        }
        if (w < kMuteWhiteKeyBase && ((midiWhiteMask_ >> w) & 1u) != 0u &&
            midiWhiteSeq_[w] > maxSeq) {
            maxSeq = midiWhiteSeq_[w];
        }
    }
    for (size_t v = 0u; v < kNumOscillators; ++v) {
        if (((midiMuteHeldMask_ >> v) & 1u) != 0u && midiMuteSeq_[v] > maxSeq) {
            maxSeq = midiMuteSeq_[v];
        }
        if (((midiSoloHeldMask_ >> v) & 1u) != 0u && midiSoloSeq_[v] > maxSeq) {
            maxSeq = midiSoloSeq_[v];
        }
    }
    return maxSeq;
}

bool KeyboardEngine::hasActiveEffectivePads() const noexcept {
    EffectiveInputBufs eff{};
    buildEffectiveInput(eff);
    return (eff.blackMask | eff.whiteMask) != 0u;
}

} // namespace ruido
