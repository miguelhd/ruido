#pragma once

#include "core/Config.h"
#include "core/ControlSurface.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace ruido {

// Core 0 volatile 20-pad pressure gesture looper (`REC KEY LOOP`, 0% Core 1 DSP / NVS flash wear).
// Records live finger pressure across the 20 analog left-bay pads (`OP1..GLO` + `Keys 1..12`) at
// 60 Hz up to 20.0 s, supports per-key touch `PUNCH-IN` (`KeyLoopState::Overdub`), non-destructive
// `START · SPEED · DEPTH · END` sculpting + `SELECT` (`FWD / REV / BOUNCE`), two-step `SHIFT + REC`
// (`1st = Pause`, `2nd = Clear`), beat-sync quantization, and 150 ms cross-keyboard crossfades.
class GestureLooper {
  public:
    static constexpr size_t kNumBlackPads = kNumTopMacroKeys;         // 8 (`OP1..GLO`)
    static constexpr size_t kNumWhitePads = kMuteWhiteKeyBase;        // 12 (`Keys 1..12`)
    static constexpr size_t kNumPads = kNumBlackPads + kNumWhitePads; // 20 pressure pads
    static constexpr float kLoopFps = 60.0f;
    static constexpr float kFrameDtSec = 1.0f / kLoopFps;
    static constexpr size_t kMaxFrames = 1200u;    // 20.00 s @ 60 Hz (24,000 B in `.pool` SRAM)
    static constexpr size_t kMinFrames = 3u;       // 0.05 s minimum take (captures short stabs)
    static constexpr float kMinWindowSec = 0.030f; // 30 ms minimum `[START..END]` loop window

    void reset() noexcept { clear(); }
    void clear() noexcept;

    KeyLoopState state() const noexcept { return state_; }
    KeyLoopDir direction() const noexcept { return dir_; }
    bool hasLoop() const noexcept { return state_ != KeyLoopState::Empty; }
    bool isLoaded() const noexcept { return isKeyLoopLoaded(state_); }
    bool isClockSynced() const noexcept { return clockSynced_; }

    void beginRecording(bool clockSyncedContext,
                        const std::array<uint8_t, kNumPads>& initialPadsQ8) noexcept;

    // Close active `Recording` into `Playing` if `>= kMinFrames`, else discard back to `Empty`.
    bool finishOrDiscardRecording() noexcept;

    // On-page `Tap REC` when a loop is active (`Playing <-> Overdub`; `Paused` requires
    // `SHIFT + REC`).
    void advanceTransportOnRecTap() noexcept;

    // Disarm `Overdub` back to safe `Playing` when navigating away from `REC KEY LOOP`.
    void exitOverdubToPlay() noexcept;

    // Short-tap `SHIFT + REC` (< 1.00 s): symmetric `Playing/Overdub <-> Paused` toggle
    // (`Recording` closes into `Paused` if >= kMinFrames, else clears). Returns false when `Empty`.
    bool togglePauseOnShiftRec(bool& outNowPlaying) noexcept;

    // Realign playback phase to the start of the active window (e.g. on MIDI Start `0xFA`).
    void realignPhase() noexcept {
        sweepPhase01_ = 0.0f;
        bounceBack_ = false;
    }

    // Smooth 150 ms output crossfade when switching `LIVE MIXER <-> CIRCUIT LAB <-> RHYTHM LAB`.
    void onKeyboardModelChanged() noexcept {
        if (state_ == KeyLoopState::Playing || state_ == KeyLoopState::Overdub ||
            outputGain_ > 0.01f) {
            modelFade_ = 0.0f;
        }
    }

    // `SELECT` encoder steps `Forward <-> Reverse <-> Bounce` when a loop is loaded.
    bool stepDirection(int32_t ticks, KnobRate rate, int8_t& accum) noexcept;

    // `KNOB 1..4` (`0 = START`, `1 = SPEED`, `2 = QUANTIZE`, `3 = END`) when a loop is loaded.
    bool adjustKnob(uint8_t knobIdx, int32_t ticks, KnobRate rate) noexcept;

    // Advance recording, overdub punch-in, or playback at the Core 0 tick rate. Returns true
    // whenever the output pad overlay changed so `KeyboardEngine` re-evaluates cleanly.
    bool step(float dtSec, bool masterRun, float effectiveBpm,
              const std::array<uint8_t, kNumPads>& livePadsQ8, uint32_t physTouchMask20,
              bool& outAutoClosedToPlay, bool& outWrapPulse) noexcept;

    const std::array<uint16_t, kNumBlackPads>& blackOverlayQ16() const noexcept {
        return outBlackQ16_;
    }
    const std::array<uint16_t, kNumWhitePads>& whiteOverlayQ16() const noexcept {
        return outWhiteQ16_;
    }
    uint16_t blackOverlayMask() const noexcept { return outBlackMask_; }
    uint16_t whiteOverlayMask() const noexcept { return outWhiteMask_; }

    void syncHud(HudState& hud) const noexcept;

  private:
    void rebuildBinRange(size_t binIdx) noexcept;
    void rebuildFullLoopWave() noexcept;
    void rebuildQuantizedWave() noexcept;
    void applySeamCrossfade() noexcept;
    bool clearOutputOverlay() noexcept;
    float minWindowSpan01() const noexcept;
    float adjustWindowPoint01(float current01, int32_t ticks, KnobRate rate) const noexcept;
    float currentTakePhase01() const noexcept;
    float effectiveSpeedMultiplier() const noexcept;

    std::array<std::array<uint8_t, kNumPads>, kMaxFrames> frames_{};
    std::array<float, kNumPads> punchWeight_{};
    std::array<uint16_t, kNumBlackPads> outBlackQ16_{};
    std::array<uint16_t, kNumWhitePads> outWhiteQ16_{};
    std::array<uint8_t, kKeyLoopWavePackedBytes> packedWave_{};
    std::array<uint8_t, kKeyLoopWavePackedBytes> quantWave_{};
    uint32_t activePadMask20_ = 0u;
    uint16_t frameCount_ = 0u;
    uint16_t outBlackMask_ = 0u;
    uint16_t outWhiteMask_ = 0u;
    float recSubFrameSec_ = 0.0f;
    float recElapsedSec_ = 0.0f;
    float recBeats_ = 0.0f;
    float loopDurationSec_ = 1.0f;
    float sweepPhase01_ = 0.0f;
    float start01_ = 0.0f;
    float end01_ = 1.0f;
    float speedOct_ = 0.0f;
    float lastEffectiveBpm_ = 120.0f;
    float quantStrength01_ = 0.0f;
    float outputGain_ = 0.0f;
    float modelFade_ = 1.0f;
    KeyLoopState state_ = KeyLoopState::Empty;
    KeyLoopDir dir_ = KeyLoopDir::Forward;
    bool clockSynced_ = false;
    bool bounceBack_ = false;
    bool quantWaveDirty_ = true;
    uint8_t loopHalfBeats_ = 0u;
    int8_t speedGridIdx_ = 0; // {-2, -1, 0, +1, +2} -> {/4, /2, 1x, 2x, 4x} when clockSynced_
    int8_t speedTickAccum_ = 0;
};

} // namespace ruido
