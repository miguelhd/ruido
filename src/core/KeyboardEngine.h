#pragma once

#include "core/Config.h"
#include "core/ControlSurface.h"
#include "core/GlobalConfig.h"
#include "core/KeyboardModel.h"
#include "core/Parameters.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace ruido {

// 27-key performance engine (`20` analog pressure pads + `7` permanent switches, `HOLD` latch,
// universal `SHIFT` layer, `TAP TEMPO`, and 42-channel varibright LED choreographer).
class KeyboardEngine {
  public:
    static constexpr float kDefaultGatePressure = 0.78f;

    void reset() noexcept;

    KeyboardModel model() const noexcept { return model_; }
    void setModel(KeyboardModel nextModel) noexcept;
    void syncConfig(const GlobalConfigState& config) noexcept;
    void setMidiClockSynced(bool synced) noexcept { midiClockSynced_ = synced; }

    void setBlackGate(BlackKeyId key, bool pressed) noexcept;
    void setBlackPressure(BlackKeyId key, float pressure) noexcept;
    void setWhiteGate(uint8_t whiteIdx, bool pressed) noexcept;
    void setWhitePressure(uint8_t whiteIdx, float pressure) noexcept;

    void clearShiftNotices() noexcept { shiftModelSeq_ = 0u; }
    void clearKeyHold() noexcept;

    bool anyKeyHeld() const noexcept { return (heldBlackMask_ != 0u) || (heldWhiteMask_ != 0u); }
    bool isShiftHeld() const noexcept {
        return (heldBlackMask_ & static_cast<uint16_t>(1u << kShiftBlackKeyIdx)) != 0u;
    }
    bool isKeyHoldLatched() const noexcept { return holdActive_; }
    bool isLatchMuted(uint8_t voiceIdx) const noexcept {
        return voiceIdx < kNumOscillators && config_.muteMode == KeySwitchMode::Latching &&
               ((latch_.muteMask & static_cast<uint8_t>(1u << voiceIdx)) != 0u);
    }
    bool unmuteLatchedVoice(uint8_t voiceIdx) noexcept {
        if (!isLatchMuted(voiceIdx)) {
            return false;
        }
        latch_.muteMask &= static_cast<uint8_t>(~(1u << voiceIdx));
        latch_.preSoloValid = false;
        return true;
    }
    uint8_t modeWipeQ8() const noexcept {
        return static_cast<uint8_t>(clampf(wipePhase_, 0.0f, 1.0f) * 255.0f + 0.5f);
    }
    float maxHeldPressure() const noexcept;

    bool consumeHoldToggledEvent() noexcept {
        const bool ev = holdToggledEvent_;
        holdToggledEvent_ = false;
        return ev;
    }
    bool consumeTapTempoEvent() noexcept {
        const bool ev = tapTempoEvent_;
        tapTempoEvent_ = false;
        return ev;
    }
    int8_t consumeShiftModelEvent() noexcept {
        const int8_t ev = shiftModelEvent_;
        shiftModelEvent_ = -1;
        return ev;
    }
    int16_t consumeUnassignedChannelEvent() noexcept {
        const int16_t ev = unassignedChannelEvent_;
        unassignedChannelEvent_ = -1;
        return ev;
    }

    // Universal SHIFT + Keys 9-12 Scene recall / pressure morph across ALL 3 keyboard models!
    std::array<bool, kNumSnapshots> snapKeysHeld() const noexcept {
        return {
            (shiftSceneMask_ & 0x01u) != 0u,
            (shiftSceneMask_ & 0x02u) != 0u,
            (shiftSceneMask_ & 0x04u) != 0u,
            (shiftSceneMask_ & 0x08u) != 0u,
        };
    }
    std::array<float, kNumSnapshots> snapKeysPressure() const noexcept {
        constexpr float kInvQ16 = 1.0f / 65535.0f;
        return {
            ((shiftSceneMask_ & 0x01u) != 0u)
                ? static_cast<float>(whitePressureQ16_[kSceneWhiteKeyBase + 0u]) * kInvQ16
                : 0.0f,
            ((shiftSceneMask_ & 0x02u) != 0u)
                ? static_cast<float>(whitePressureQ16_[kSceneWhiteKeyBase + 1u]) * kInvQ16
                : 0.0f,
            ((shiftSceneMask_ & 0x04u) != 0u)
                ? static_cast<float>(whitePressureQ16_[kSceneWhiteKeyBase + 2u]) * kInvQ16
                : 0.0f,
            ((shiftSceneMask_ & 0x08u) != 0u)
                ? static_cast<float>(whitePressureQ16_[kSceneWhiteKeyBase + 3u]) * kInvQ16
                : 0.0f,
        };
    }

    // Export live unshifted physical finger pressures across the 20 left-bay analog pads (`0..7` =
    // `OP1..GLO`, `8..19` = `Keys 1..12`), ignoring `LATCH` and `SHIFT`-swallowed presses.
    void
    exportPhysicalPadPressuresQ8(std::array<uint8_t, kNumTopMacroKeys + kMuteWhiteKeyBase>& out,
                                 uint32_t& outHeldPadMask20) const noexcept {
        out.fill(0u);
        outHeldPadMask20 = 0u;
        if (isShiftHeld()) {
            return;
        }
        for (size_t i = 0u; i < kNumTopMacroKeys; ++i) {
            const uint16_t bit = static_cast<uint16_t>(1u << i);
            if (isBlackHeld(i) && (shiftSwallowedBlackMask_ & bit) == 0u) {
                out[i] = static_cast<uint8_t>(
                    (static_cast<uint32_t>(blackPressureQ16_[i]) * 255u + 32767u) / 65535u);
                outHeldPadMask20 |= (1u << i);
            }
        }
        for (size_t w = 0u; w < kMuteWhiteKeyBase; ++w) {
            const uint16_t bit = static_cast<uint16_t>(1u << w);
            if (isWhiteHeld(w) && (shiftSwallowedWhiteMask_ & bit) == 0u) {
                out[kNumTopMacroKeys + w] = static_cast<uint8_t>(
                    (static_cast<uint32_t>(whitePressureQ16_[w]) * 255u + 32767u) / 65535u);
                outHeldPadMask20 |= (1u << (kNumTopMacroKeys + w));
            }
        }
    }

    void setLoopPadOverlay(const std::array<uint16_t, kNumTopMacroKeys>& blackQ16,
                           const std::array<uint16_t, kMuteWhiteKeyBase>& whiteQ16,
                           uint16_t blackMask, uint16_t whiteMask) noexcept {
        loopBlackPressureQ16_ = blackQ16;
        loopWhitePressureQ16_ = whiteQ16;
        loopBlackMask_ = static_cast<uint16_t>(blackMask & 0x00FFu);
        loopWhiteMask_ = static_cast<uint16_t>(whiteMask & 0x0FFFu);
    }

    // Evaluate non-destructive DSP overlay & HUD telemetry from live + HOLD-latched + loop
    // pressures.
    void evaluate(EngineControlState& state, HudState& hud) const noexcept;

    // Advance wipe animation & choreograph all 42 device LEDs (27 keys + 14 top panel switches).
    void stepAndComputeKeyLeds(float dtSec, float animPhase, const EngineControlState& state,
                               const HudState& hud, const EngineTelemetry& telemetry,
                               LedState& outLeds) noexcept;

  private:
    struct EffectiveInputBufs {
        std::array<bool, kNumBlackKeys> blackHeld{};
        std::array<bool, kNumWhiteKeys> whiteHeld{};
        std::array<float, kNumBlackKeys> blackPress{};
        std::array<float, kNumWhiteKeys> whitePress{};
        std::array<uint16_t, kNumBlackKeys> blackSeq{};
        std::array<uint16_t, kNumWhiteKeys> whiteSeq{};
        uint16_t blackMask = 0u;
        uint16_t whiteMask = 0u;
        uint8_t muteHeld = 0u;
        uint8_t soloHeld = 0u;
    };

    bool isBlackHeld(size_t idx) const noexcept {
        return (heldBlackMask_ & static_cast<uint16_t>(1u << idx)) != 0u;
    }
    bool isWhiteHeld(size_t idx) const noexcept {
        return (heldWhiteMask_ & static_cast<uint16_t>(1u << idx)) != 0u;
    }
    uint16_t nextPressSeq() noexcept;
    void onBlackRisingEdge(size_t idx) noexcept;
    void onWhiteRisingEdge(uint8_t whiteIdx) noexcept;
    void buildEffectiveInput(EffectiveInputBufs& out) const noexcept;

    KeyboardModel model_ = KeyboardModel::LiveMixer;
    std::array<uint16_t, kNumBlackKeys> blackPressureQ16_{};
    std::array<uint16_t, kNumWhiteKeys> whitePressureQ16_{};
    std::array<uint16_t, kNumBlackKeys> blackPressSeq_{};
    std::array<uint16_t, kNumWhiteKeys> whitePressSeq_{};

    std::array<uint16_t, kNumTopMacroKeys> latchedBlackPressureQ16_{};
    std::array<uint16_t, kMuteWhiteKeyBase> latchedWhitePressureQ16_{};
    std::array<uint16_t, kNumTopMacroKeys> loopBlackPressureQ16_{};
    std::array<uint16_t, kMuteWhiteKeyBase> loopWhitePressureQ16_{};
    uint16_t latchedBlackMask_ = 0u;
    uint16_t latchedWhiteMask_ = 0u;
    uint16_t loopBlackMask_ = 0u;
    uint16_t loopWhiteMask_ = 0u;
    uint16_t repressBlackMask_ = 0u;
    uint16_t repressWhiteMask_ = 0u;

    uint16_t heldBlackMask_ = 0u;
    uint16_t heldWhiteMask_ = 0u;
    uint16_t shiftSwallowedBlackMask_ = 0u;
    uint16_t shiftSwallowedWhiteMask_ = 0u;
    uint16_t pressCounter_ = 0u;
    uint16_t shiftModelSeq_ = 0u;
    int16_t unassignedChannelEvent_ = -1;
    uint8_t shiftSceneMask_ = 0u;
    uint8_t shiftSoloHeldMask_ = 0u;
    int8_t shiftModelEvent_ = -1;
    bool holdActive_ = false;
    bool holdToggledEvent_ = false;
    bool tapTempoEvent_ = false;
    bool midiClockSynced_ = false;

    KeyboardLatchState latch_{};
    GlobalConfigState config_{};
    float wipePhase_ = 0.0f; // [1.0 -> 0.0] 220 ms signature LED sweep on model change
};

} // namespace ruido
