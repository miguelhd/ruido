#pragma once

#include "core/AutoPatch.h"
#include "core/ControlSurface.h"
#include "core/GestureLooper.h"
#include "core/HudEnvelope.h"
#include "core/KeyboardEngine.h"
#include "core/LedEngine.h"
#include "core/MidiClock.h"
#include "core/MidiKeybedEngine.h"
#include "core/MidiNoteEngine.h"
#include "core/MidiOutEngine.h"
#include "core/ModifierTracker.h"
#include "core/Parameters.h"
#include "core/SnapshotBank.h"

#include <array>
#include <cstdint>

namespace ruido {

// Stateless two-hand instrument controller, 3-gear linear X4 quadrature encoder scaling,
// centralized 150 ms S-curve HUD envelope, and 27-key + 14-button varibright LED engine.
class RuidoController {
  public:
    RuidoController() noexcept;

    void reset() noexcept;

    // Bind to Core 1's lock-free control bus; publishes updated EngineControlState automatically.
    void attachControlBus(LockFreeControlBus* bus) noexcept {
        controlBus_ = bus;
        publishState();
    }

    // Endless encoder rotation: `ticks` signed X4 quadrature steps (96 steps = 360 deg turn).
    // Speed is strictly constant/linear per gear (Standard, Hold OCT- Fine, Hold OCT+ Coarse).
    void onEncoderDelta(EncoderId encoder, int32_t ticks) noexcept;

    // Analog MASTER volume potentiometer [0.0f, 1.0f]
    void onMasterPot(float normalizedLevel) noexcept;

    // Tactile panel buttons (14 physical switches: OCT-/OCT+ + right 2x6 grid)
    void onButtonEvent(ButtonId button, bool pressed) noexcept;

    // Raised black keys (OP1-OP6, PIT, GLO, MONO, POLY, 11th key): gate + continuous pressure
    void onBlackKeyEvent(BlackKeyId key, bool pressed) noexcept;
    void onBlackKeyPressure(BlackKeyId key, float pressure) noexcept;

    // Bottom 16 white keys: digital gate + continuous SARADC carbon-pill pressure [0.0f, 1.0f]
    void onWhiteKeyGate(uint8_t whiteKeyIndex, bool pressed) noexcept;
    void onWhiteKeyPressure(uint8_t whiteKeyIndex, float pressure) noexcept;

    // Coalesce multi-key matrix scans into a single `applyKeyboardPerformanceChange()` + bus
    // publish at the end of the scan frame.
    void beginKeyBatch() noexcept { keyBatchActive_ = true; }
    void endKeyBatch() noexcept;

    // Transport-agnostic 1-byte MIDI System Real-Time clock sync (0xF8 / 0xFA / 0xFB / 0xFC)
    // across TRS UART, USB-MIDI, and Bluetooth BLE-MIDI (`msgTimestampSec < 0` uses internal time).
    void onMidiRealtime(uint8_t statusByte, float msgTimestampSec = -1.0f) noexcept;

    // Transport-agnostic MIDI 1.0 Channel Voice messages (Note On/Off, Aftertouch, CC, Pitch Bend)
    // across TRS MIDI In, USB-C MIDI, and BLE-MIDI. Non-destructive: never dirties saved Scenes.
    void onMidiMessage(uint8_t statusByte, uint8_t data1, uint8_t data2) noexcept;

    // Channel filter query (`Main Channel`: `OMNI` or `CH 1..16`) for incoming MIDI messages.
    bool acceptsMidiChannel(uint8_t statusByte) const noexcept {
        return ruido::acceptsMidiChannel(hud_.config.midiChannel, statusByte);
    }

    // Channel filter query (`Macro Channel`: `OFF` or `CH 1..16`, default `CH 16`).
    bool acceptsMidiKeybedChannel(uint8_t statusByte) const noexcept {
        return ruido::isMidiKeybedChannel(hud_.config.midiKeybedChannel, statusByte);
    }

    // Advance 150 ms HUD envelope, MIDI clock timeout & refresh all 42 varibright PWM LED levels.
    void tick(float dtSec, const EngineTelemetry& telemetry,
              void (*coProcYield)() noexcept = nullptr) noexcept;

    // Drain coalesced 3-byte MIDI 1.0 parameter CC messages (`0` when idle or `MIDI Out = OFF`).
    uint32_t popMidiOutPacked() noexcept { return midiOut_.popPacked(); }

    const EngineControlState& state() const noexcept { return state_; }

    const HudState& hud() const noexcept { return hud_; }

    const LedState& leds() const noexcept { return leds_; }

    const SnapshotBank& snapshots() const noexcept { return snapshots_; }

    bool consumeStateDirty() noexcept {
        const bool dirty = stateDirty_;
        stateDirty_ = false;
        return dirty;
    }

    // Bidirectional `zvenson/dinghy` NVS flash ports (`slot_*` 128 B & `settings_*` 16 B):
    // Pure in-RAM CRC-32 POD transfers with zero raw SPI NOR flash register access in `src/`.
    bool loadSnapshotSlot(uint8_t slot, const PatchSnapshot& snap) noexcept;
    uint8_t consumeSavedSlotMask() noexcept {
        const uint8_t mask = savedSlotMask_;
        savedSlotMask_ = 0u;
        return mask;
    }
    DeviceSettingsBlob exportSettings() const noexcept;
    bool loadSettings(const DeviceSettingsBlob& blob) noexcept;
    bool consumeSettingsDirty() noexcept {
        const bool dirty = settingsDirty_;
        settingsDirty_ = false;
        return dirty;
    }
    PatchSnapshot exportLivePatch() const noexcept { return snapshots_.exportLiveSnapshot(state_); }
    bool loadLivePatch(const PatchSnapshot& snap) noexcept;
    bool consumeLivePatchDirty() noexcept {
        const bool dirty = livePatchDirty_;
        livePatchDirty_ = false;
        return dirty;
    }

  private:
    static constexpr uint8_t kIdleRecatch10msThresh = 40u; // 0.40 s idle window
    static constexpr int32_t kIdleRecatchWiperGap = 8;     // > 8 counts after idle -> page uncatch

    struct MidiPeekSaveState {
        HomeTarget homeTarget = HomeTarget::Frequency;
        HudMode latchedHudMode = HudMode::None;
        ButtonId latchedButton = ButtonId::Count;
        uint8_t fxVoiceFocus = 0u;
        uint8_t lfoVoiceFocus = 0u;
        bool freqPageOpen = false;
        bool fxPageOpen = false;
        bool panPageOpen = false;
        bool lfoPageOpen = false;
        bool editPageOpen = false;
        bool selPageOpen = false;
        bool seqPageOpen = false;
        bool arpPageOpen = false;
        bool recPageOpen = false;
    };

    struct FxMorphResetState {
        KeyboardModState mod{};
        std::array<float, kNumOscillators> voicePressure{0.0f, 0.0f, 0.0f, 0.0f};
        std::array<float, kNumOscillators> voiceFilterMod{0.0f, 0.0f, 0.0f, 0.0f};
        float ccFilterScream = 0.0f;
        float ccHighPassSweep = 0.0f;
        float ccLowPassDrop = 0.0f;
        float punchStartVal = 0.0f;
        float remSec = 0.0f;
        KeyPunchKind punchKind = KeyPunchKind::None;
        uint8_t punchVoice = 0u;
        uint8_t ccScream7 = 0u;
        uint8_t ccHpf7 = 0u;
        uint8_t ccLpf7 = 0u;
        std::array<uint8_t, MidiKeybedEngine::kNumGridPads> kbCcVal7{};
    };

    static constexpr size_t kNumMidiPickupSlots = 144u; // 0..127 Main CCs + 128..143 CH16 LFO B

    KnobBankMode baseKnobBank() const noexcept;
    bool anyPageOpen() const noexcept {
        return hud_.freqPageOpen || hud_.fxPageOpen || hud_.panPageOpen || hud_.lfoPageOpen ||
               hud_.editPageOpen || hud_.configPageOpen || hud_.selPageOpen || hud_.seqPageOpen ||
               hud_.arpPageOpen || hud_.recPageOpen;
    }
    void exitConfigSubView() noexcept;
    void performFactoryReset() noexcept;
    void performCleanInit() noexcept;
    void closeAutoPatchPage() noexcept;
    void clearAutoPatchHistory() noexcept;
    void checkpointAutoPatchBeforeManualEdit() noexcept;
    void triggerAutoRuidoPatch() noexcept;
    void undoAutoRuidoPatch() noexcept;
    void triggerKeyLoopButton() noexcept;
    void beginShiftRecHold() noexcept;
    void toggleKeyLoopPauseFromShift() noexcept;
    void stepShiftRecHold(float dtSec) noexcept;
    void checkKeyLoopTouchStart() noexcept;
    void handleConfigEncoder(EncoderId encoder, int32_t ticks, KnobRate rate) noexcept;
    void closeAllPages() noexcept;
    void resetPageNav() noexcept;
    void setLatchedPage(HudMode mode, ButtonId button) noexcept;
    void restoreLatchedFields() noexcept;
    bool syncClockState() noexcept;
    void snapShiftBlinkToPeak() noexcept;
    void triggerUnassignedFeedback(uint8_t channel) noexcept;
    void applyKeyboardModel(KeyboardModel nextModel) noexcept;
    bool tryInterceptSnapSaveKey(uint8_t whiteKeyIndex, bool active) noexcept;
    bool tryInterceptSaveBlackKey(BlackKeyId key, bool active) noexcept;
    void commitOrDeferKeyboardChange() noexcept;
    void applyKeyboardPerformanceChange() noexcept;
    void evaluateCombinedKeybed() noexcept;
    void effectiveSnapKeys(std::array<bool, kNumSnapshots>& outHeld,
                           std::array<float, kNumSnapshots>& outPress) const noexcept;
    void resetMidiControlState() noexcept;
    bool isMidiHudWakeBlocked() const noexcept;
    void beginMidiPeekIfOpen() noexcept;
    void endMidiPeekAndRestore() noexcept;
    void clearMidiPeekState() noexcept;
    bool handleSynthMidiCc(uint8_t cc, uint8_t value) noexcept;
    bool handleMidiLfoBCc(uint8_t cc, uint8_t value) noexcept;
    bool handleMidiKeybedMacroCc(uint8_t cc, uint8_t value) noexcept;
    bool handleMidiConsoleSwitch(uint8_t swIdx, bool fromCc, bool high) noexcept;
    void releaseAllMidiConsoleSwitches() noexcept;
    bool anyMidiConsoleHudHoldActive(bool includeLatchSwitch) const noexcept;
    void uncatchPatchMidiCcs(int16_t keepSlot = -1) noexcept;
    void uncatchOverlayMidiCcs() noexcept;
    void uncatchKeybedMacroCcs(uint64_t mask = ~0ULL) noexcept;
    bool tryPickupMidiCc(size_t slot, uint8_t incoming7, uint8_t target7) noexcept;
    bool tryPickupKeybedCc(size_t gridIdx, uint8_t incoming7, uint8_t target7) noexcept;
    uint8_t encodeLiveSynthCcTarget7(size_t slot) const noexcept;
    uint8_t encodeDisplayedSynthCcTarget7(size_t slot, uint8_t incoming7) const noexcept;
    float evalGlobalFilterEdgeHz(bool isHpf, float overlay01 = -1.0f) const noexcept;
    void clearMidiAdjustHolds() noexcept {
        midiCcAdjustHoldQ8_.fill(0u);
        macroAdjustHoldQ8_ = 0u;
    }
    void recordMidiCcAdjust(KnobBankMode bank, uint8_t knobCol) noexcept;
    void syncActiveAdjustMask() noexcept;
    void wakeUncaughtSynthCcHud(size_t slot) noexcept;
    void wakeKeybedMacroCcHud(size_t gridIdx) noexcept;
    bool checkOverlayMidiCcPickup(uint8_t statusByte, uint8_t cc, uint8_t val7) noexcept;
    void stepMidiPickupHud(float dtSec) noexcept;
    bool handleSynthProgramChange(uint8_t program) noexcept;
    void wakeSynthCcHud(HudMode mode, KnobBankMode bank, uint8_t voiceIdx,
                        uint8_t knobCol) noexcept;
    void wakeMidiPunchHud(KeyPunchKind punch, KnobBankMode bank, uint8_t voiceIdx, float punchVal,
                          uint8_t knobCol) noexcept;
    void wakeMidiNoteEngineCcHud(uint8_t statusByte, uint8_t cc, uint8_t val7) noexcept;
    void triggerFxMorphReset() noexcept;
    bool stepFxMorphReset(float dtSec) noexcept;
    float fxMorphResetWeight01() const noexcept;
    uint8_t fxMorphResetWeightQ8() const noexcept;
    void applyFxMorphResetToKeyMod() noexcept;
    void applyFxMorphResetToMidi() noexcept;
    uint8_t effectiveKeybedMacroCc7(size_t gridIdx) const noexcept;
    uint8_t effectivePerfOverlayCc7(uint8_t cc) const noexcept;
    void clearPerfOverlayMorphSlot(uint8_t cc) noexcept;
    void syncModifierHud() noexcept;
    void restoreOrDissolveHud() noexcept;
    void clearKnobFocus() noexcept;
    void recordKnobFocus(uint8_t knobIndex) noexcept;
    void syncFocusedColumnMask() noexcept;
    void triggerHud(HudMode mode, uint8_t voiceIndex = 0u,
                    uint8_t knobIndex = kNoFocusedKnob) noexcept;
    void latchSwitchHud(HudMode mode, ButtonId button = ButtonId::Count) noexcept;
    void latchKnobEdit(KnobBankMode bank, HudMode mode, uint8_t knobIdx, uint8_t voiceIdx) noexcept;
    void triggerCapsuleToast(CapsuleToastKind kind) noexcept;
    void stepCapsuleToast(float dtSec) noexcept;
    void publishState() noexcept;
    void updateLeds(float dtSec, const EngineTelemetry& telemetry) noexcept;

    LockFreeControlBus* controlBus_ = nullptr;
    EngineControlState state_{};
    HudState hud_{};
    LedState leds_{};

    KeyboardEngine keyboard_{};
    GestureLooper looper_{};
    SnapshotBank snapshots_{};
    AutoPatchEngine autoPatch_{};
    MidiClockTracker midiClock_{};
    MidiNoteEngine midiNotes_{};
    MidiKeybedEngine midiKeybed_{};
    MidiOutEngine midiOut_{};
    MidiPeekSaveState midiPeekSave_{};
    FxMorphResetState fxReset_{};
    ModifierKeyTracker keys_{};
    HudEnvelopeTracker env_{};
    LedSmoothState ledSmooth_{};
    std::array<float, kNumOscillators> midiPitchAnchorHz_{0.0f, 0.0f, 0.0f, 0.0f};
    std::array<float, kNumOscillators> midiFineSemis_{0.0f, 0.0f, 0.0f, 0.0f};
    std::array<float, kNumOscillators> midiLastSetHz_{0.0f, 0.0f, 0.0f, 0.0f};
    std::array<uint8_t, kNumMidiPickupSlots> midiCcLastWiper_{};
    std::array<uint8_t, kNumMidiPickupSlots> midiCcGhostHoldQ8_{};
    std::array<uint8_t, kNumMidiPickupSlots> midiCcCatchCondenseQ8_{};
    std::array<uint8_t, kNumMidiPickupSlots> midiCcIdle10ms_{};
    std::array<uint32_t, 5> midiCcCaughtMask_{};
    std::array<uint8_t, MidiKeybedEngine::kNumGridPads> keybedCcLastWiper_{};
    std::array<uint8_t, MidiKeybedEngine::kNumGridPads> keybedCcGhostHoldQ8_{};
    std::array<uint8_t, MidiKeybedEngine::kNumGridPads> keybedCcCatchCondenseQ8_{};
    std::array<uint8_t, MidiKeybedEngine::kNumGridPads> keybedCcIdle10ms_{};
    uint64_t keybedCcCaughtMask_ = 0u;
    float savedMidiPunchVal_ = 0.0f;
    float pickupIdleCarrySec_ = 0.0f;
    KeyPunchKind savedMidiPunchKind_ = KeyPunchKind::None;
    uint8_t savedMidiPunchVoice_ = 0u;
    uint8_t activeKeybedPickupIdx_ = 0xFFu;
    uint32_t midiSwitchCcMask_ = 0u;
    uint32_t midiSwitchNoteMask_ = 0u;
    uint8_t midiShiftedMuteSoloMask_ = 0u;
    bool midiShiftRecArmed_ = false;
    bool midiPeekActive_ = false;
    bool midiPunchToastHold_ = false;
    bool knobTurnedDuringRateHold_ = false;
    bool dismissedByHome_ = false;
    bool arpRollPristine_ = false;
    bool stateDirty_ = false;
    bool settingsDirty_ = false;
    bool livePatchDirty_ = false;
    bool keyBatchActive_ = false;
    bool keyBatchDirty_ = false;
    uint16_t saveSwallowedWhiteMask_ = 0u;
    uint16_t saveSwallowedBlackMask_ = 0u;
    uint8_t savedSlotMask_ = 0u;
    int8_t selectTickAccum_ = 0;
    int8_t targetTickAccum_ = 0;
    int8_t lfoRateTickAccum_ = 0;
    int8_t configTickAccum_ = 0;
    std::array<int8_t, kNumOscillators> freqTickAccum_{0, 0, 0, 0};
    std::array<int8_t, kNumOscillators> seqKnobTickAccum_{0, 0, 0, 0};
    uint8_t shiftBlinkPhaseQ8_ = 64u;
    uint8_t knobFocusMask_ = 0u;
    uint8_t macroAdjustHoldQ8_ = 0u;
    uint8_t liveStutterMask_ = 0x0Fu;
    std::array<int8_t, kNumVoiceLfos> liveLfoQ7_{};
    std::array<uint8_t, kNumOscillators> knobTurnHoldQ8_{};
    std::array<uint8_t, kNumOscillators> midiCcAdjustHoldQ8_{};
    HudMode latchedHudMode_ = HudMode::None;
    ButtonId latchedButton_ = ButtonId::Count;
    uint16_t capsuleTimerTenthsMs_ = 0u;
    uint16_t shiftRecHoldTenthsMs_ = 0u;
    uint32_t arpTickCounter_ = 0u;
    float midiSilenceSec_ = 0.0f;
    float midiPressPlayQuietSec_ = 0.0f;
    float masterPot_ = 0.85f;
    float masterPotHudAnchor_ = 0.85f;
    bool midiPressPlayArmed_ = false;
};

} // namespace ruido
