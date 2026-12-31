#pragma once

#include "core/Config.h"
#include "core/ControlSurface.h"
#include "core/DspMath.h"
#include "core/GlobalConfig.h"
#include "core/KeyboardEngine.h"
#include "core/Parameters.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace ruido {

inline constexpr float maxF(float a, float b) noexcept {
    return (b > a) ? b : a;
}

inline void blendWeightedKeyMod(KeyboardModState& dst, std::array<float, kNumOscillators>& dstPress,
                                const KeyboardModState& snap,
                                const std::array<float, kNumOscillators>& snapPress, float w01,
                                bool overrideLiveRhythm = false) noexcept {
    if (w01 <= 1.0e-5f) {
        return;
    }
    const bool liveHasVoiceGate =
        ((dst.rhythmMode[0] | dst.rhythmMode[1] | dst.rhythmMode[2] | dst.rhythmMode[3]) != 0u);
    for (size_t v = 0u; v < kNumOscillators; ++v) {
        const float gMul = 1.0f + w01 * (snap.voiceGainMul[v] - 1.0f);
        dst.voiceGainMul[v] = clampf(dst.voiceGainMul[v] * gMul, 0.0f, 1.5f);
        if (absf(snap.voicePitchMul[v] - 1.0f) > 1.0e-4f) {
            const float pMul =
                (w01 >= 0.9999f)
                    ? snap.voicePitchMul[v]
                    : fastExp2(w01 * fastLog2(clampf(snap.voicePitchMul[v], 0.0625f, 16.0f)));
            dst.voicePitchMul[v] = clampf(dst.voicePitchMul[v] * pMul, 0.125f, 8.0f);
        }
        dst.voicePwDelta[v] =
            clampf(dst.voicePwDelta[v] + w01 * snap.voicePwDelta[v], -0.90f, 0.90f);
        dst.xmodDepth[v] = maxF(dst.xmodDepth[v], w01 * snap.xmodDepth[v]);
        dst.foldDepth[v] = maxF(dst.foldDepth[v], w01 * snap.foldDepth[v]);
        dst.crushDepth[v] = maxF(dst.crushDepth[v], w01 * snap.crushDepth[v]);
        dst.stutterDepth[v] = maxF(dst.stutterDepth[v], w01 * snap.stutterDepth[v]);
        if ((overrideLiveRhythm || dst.rhythmMode[v] == 0u) && snap.rhythmMode[v] != 0u) {
            dst.rhythmMode[v] = snap.rhythmMode[v];
            dst.rhythmParam[v] = snap.rhythmParam[v];
            dst.stutterRateHz[v] = snap.stutterRateHz[v];
        }
        dstPress[v] = maxF(dstPress[v], w01 * snapPress[v]);
    }
    dst.overloadSurge = maxF(dst.overloadSurge, w01 * snap.overloadSurge);
    dst.dubLpfDrop = maxF(dst.dubLpfDrop, w01 * snap.dubLpfDrop);
    dst.masterHpfSweep = maxF(dst.masterHpfSweep, w01 * snap.masterHpfSweep);
    dst.spatialFocus = clampf(dst.spatialFocus + w01 * snap.spatialFocus, -1.0f, 1.0f);
    dst.ratioLockAmount = maxF(dst.ratioLockAmount, w01 * snap.ratioLockAmount);
    dst.ringModMix = maxF(dst.ringModMix, w01 * snap.ringModMix);
    dst.hardSyncAmount = maxF(dst.hardSyncAmount, w01 * snap.hardSyncAmount);
    dst.lfoTurbo = maxF(dst.lfoTurbo, w01 * snap.lfoTurbo);
    dst.filterScream = maxF(dst.filterScream, w01 * snap.filterScream);
    if (w01 * snap.rhythmPump >= dst.rhythmPump) {
        dst.rhythmPump = maxF(dst.rhythmPump, w01 * snap.rhythmPump);
        dst.rhythmPumpDouble = dst.rhythmPumpDouble || snap.rhythmPumpDouble;
    }
    if (!overrideLiveRhythm && dst.rhythmChase <= 0.02f && snap.rhythmChase > 0.02f) {
        dst.rhythmChase = snap.rhythmChase;
    } else {
        dst.rhythmChase = maxF(dst.rhythmChase, w01 * snap.rhythmChase);
    }
    if (!overrideLiveRhythm && !liveHasVoiceGate && dst.rhythmRoll <= 0.02f &&
        snap.rhythmRoll > 0.02f) {
        dst.rhythmRoll = snap.rhythmRoll;
    } else {
        dst.rhythmRoll = maxF(dst.rhythmRoll, w01 * snap.rhythmRoll);
    }
    dst.rhythmTempo = maxF(dst.rhythmTempo, w01 * snap.rhythmTempo);
    dst.rhythmPluck = maxF(dst.rhythmPluck, w01 * snap.rhythmPluck);
    dst.rhythmShort = maxF(dst.rhythmShort, w01 * snap.rhythmShort);
    dst.rhythmSwing = maxF(dst.rhythmSwing, w01 * snap.rhythmSwing);
    dst.rhythmPingPong = maxF(dst.rhythmPingPong, w01 * snap.rhythmPingPong);
}

enum class MidiPadRole : uint8_t {
    BlackMacro = 0, // subIdx 0..7 = OP1..GLO
    WhiteExpr = 1,  // subIdx 0..11 = Bank A (0..3), Bank B (4..7), Bank C (8..11)
    SceneSlot = 2,  // subIdx 0..3 = Scene 1..4
};

enum class MidiPadHue : uint8_t {
    Green = 0,  // MS-20 Filters
    Blue = 1,   // Pitch & Harmony
    Purple = 2, // Modulation, FM & Stereo Space
    Red = 3,    // Waveshape, Drive & Circuit Dirt
    Yellow = 4, // Rhythm & Clock Gates
    White = 5,  // Universal Scenes
};

struct MidiPadSpec {
    MidiPadRole role;
    KeyboardModel model;
    uint8_t subIdx;
    MidiPadHue hue;
    KeyPunchKind punch;
};

// External MIDI 3-Keyboard Pressure Note, Macro CC & Console Switch Engine (`Macro Channel`,
// default CH 16). Maps Notes 12..35 (console, scene, SHIFT modifier, looper & nav switches),
// Notes 36..99 (Grid A: 8x8 = 64 pressure pads), and CCs 36..99 (hands-free continuous knob/fader
// overlays for all 60 expressive touch effects across LIVE MIXER, CIRCUIT LAB, and RHYTHM LAB).
class MidiKeybedEngine {
  public:
    static constexpr uint8_t kFirstConsoleNote = 12u; // 12..35: 24 unified console switches
    static constexpr uint8_t kLastConsoleNote = 35u;
    static constexpr uint8_t kGridNoteBase = 36u;  // 36..99: 8x8 Chromatic C2..D#7 pad grid
    static constexpr uint8_t kGridNoteEnd = 99u;   // Inclusive upper pad note (D#7)
    static constexpr uint8_t kSceneNoteBase = 56u; // 56..59: SCENE 1..4 (Row 3 Right, White)
    static constexpr uint8_t kLfoBCcBase = 102u;   // 102..117: LFO B Rate/Depth/Shape/Target 1-4
    static constexpr uint8_t kLfoBCcEnd = 117u;
    static constexpr size_t kNumGridPads = 64u;

    void reset() noexcept;
    void releaseAllHeld(KeyboardEngine& keyboard) noexcept;
    void onLatchStateChanged(bool latchActive) noexcept;

    bool onMidiMessage(uint8_t statusByte, uint8_t data1, uint8_t data2, bool saveArmed,
                       KeyboardEngine& keyboard, int8_t& outSaveSceneSlot,
                       bool& outNewExpressivePress) noexcept;

    void syncActiveModelToKeyboard(KeyboardEngine& keyboard) const noexcept;
    void applyCrossModelOverlays(KeyboardModel activeModel, const GlobalConfigState& config,
                                 uint16_t latestActiveLiveSeq, EngineControlState& state,
                                 HudState& hud) const noexcept;
    void choreographCrossModelLedsIfIdle(KeyboardModel activeModel, float animPhase,
                                         const EngineControlState& state, const HudState& hud,
                                         uint8_t stutterGateMask, float rhythmPhase01,
                                         LedState& outLeds) const noexcept;

    bool anyNoteHeld() const noexcept { return heldGridMask_ != 0u; }

    bool anyHudHoldActive() const noexcept { return heldGridMask_ != 0u; }

    uint8_t heldVoiceColumnMask() const noexcept;
    uint64_t heldGridMask() const noexcept { return heldGridMask_; }
    uint64_t latchedGridMask() const noexcept { return latchedGridMask_; }
    uint64_t ccActiveGridMask() const noexcept { return ccActiveGridMask_; }
    uint16_t padPressureQ16(size_t idx) const noexcept {
        return (idx < kNumGridPads) ? gridPressQ16_[idx] : 0u;
    }
    uint16_t ccMacroPressureQ16(size_t idx) const noexcept {
        return (idx < kNumGridPads) ? ccPressQ16_[idx] : 0u;
    }
    uint8_t ccMacroValue7(size_t idx) const noexcept {
        return (idx < kNumGridPads) ? ccVal7_[idx] : 0u;
    }
    bool setCcMacro7(size_t idx, uint8_t val7, KeyboardEngine& keyboard,
                     uint64_t& outClearedSiblingMask) noexcept;
    bool clearAllCcMacros() noexcept;

    std::array<bool, kNumSnapshots> snapKeysHeld() const noexcept;
    std::array<float, kNumSnapshots> snapKeysPressure() const noexcept;

  private:
    void buildModelBuffers(KeyboardModel model, bool includeLatched,
                           std::array<bool, kNumBlackKeys>& outBlackHeld,
                           std::array<bool, kNumWhiteKeys>& outWhiteHeld,
                           std::array<float, kNumBlackKeys>& outBlackPress,
                           std::array<float, kNumWhiteKeys>& outWhitePress,
                           std::array<uint16_t, kNumBlackKeys>& outBlackSeq,
                           std::array<uint16_t, kNumWhiteKeys>& outWhiteSeq, uint16_t& outBlackMask,
                           uint16_t& outWhiteMask, uint16_t& outMaxLiveSeq) const noexcept;

    uint64_t heldGridMask_ = 0u;
    uint64_t polyAtGridMask_ = 0u;
    uint64_t latchedGridMask_ = 0u;
    uint64_t repressGridMask_ = 0u;
    uint64_t ccActiveGridMask_ = 0u;
    std::array<uint16_t, kNumGridPads> gridPressQ16_{};
    std::array<uint16_t, kNumGridPads> latchedPressQ16_{};
    std::array<uint16_t, kNumGridPads> gridPressSeq_{};
    std::array<uint16_t, kNumGridPads> ccPressQ16_{};
    std::array<uint16_t, kNumGridPads> ccPressSeq_{};
    std::array<uint8_t, kNumGridPads> ccVal7_{};
    bool latchActive_ = false;
};

// Canonical Grid A (`CH 16 Notes & CCs 36..99`) 6-Color Functional 8x8 Pad & Macro Specification:
//   Row 1 (36..43, Yellow): PUMP, CHASE, SPEED, PLUCK, SHORT, SHUFFLE, PING-PONG, ROLL
//   Row 2 (44..51, Yellow): DIVIDE 1-4 (44..47) | EUCLID 1-4 (48..51)
//   Row 3 (52..59, Yel/Wh): STUTTER 1-4 (52..55) | SCENE 1-4 (56..59, White)
//   Row 4 (60..67, Red):    FOLD 1-4 (60..63) | CRUSH 1-4 (64..67)
//   Row 5 (68..75, Red):    DUTY 1-4 (68..71) | DRIVE, STARVE, SUB-XOR, SCATTER (72..75)
//   Row 6 (76..83, Purple): CROSS-PIN 1-4 (76..79) | RING MOD, TURBO LFO, DETUNE, SPREAD (80..83)
//   Row 7 (84..91, Blue):   OCTAVE 1-4 (84..87) | SUB OCT, RATIO LOCK, UNISON, HARD SYNC (88..91)
//   Row 8 (92..99, Green):  FILTER 1-4 (92..95) | LOW PASS, HIGH PASS, SCREAM, FEEDBACK (99)
inline constexpr std::array<MidiPadSpec, MidiKeybedEngine::kNumGridPads> kMidiGridSpecs = {{
    // Row 1 (36..43): Yellow — Master Rhythm & Groove Macros
    {MidiPadRole::BlackMacro, KeyboardModel::RhythmLab, 0u, MidiPadHue::Yellow,
     KeyPunchKind::RhythmPump},
    {MidiPadRole::BlackMacro, KeyboardModel::RhythmLab, 1u, MidiPadHue::Yellow,
     KeyPunchKind::RhythmChase},
    {MidiPadRole::BlackMacro, KeyboardModel::RhythmLab, 2u, MidiPadHue::Yellow,
     KeyPunchKind::RhythmTempo},
    {MidiPadRole::BlackMacro, KeyboardModel::RhythmLab, 3u, MidiPadHue::Yellow,
     KeyPunchKind::RhythmPluck},
    {MidiPadRole::BlackMacro, KeyboardModel::RhythmLab, 4u, MidiPadHue::Yellow,
     KeyPunchKind::RhythmShort},
    {MidiPadRole::BlackMacro, KeyboardModel::RhythmLab, 5u, MidiPadHue::Yellow,
     KeyPunchKind::RhythmSwing},
    {MidiPadRole::BlackMacro, KeyboardModel::RhythmLab, 6u, MidiPadHue::Yellow,
     KeyPunchKind::RhythmPingPong},
    {MidiPadRole::BlackMacro, KeyboardModel::RhythmLab, 7u, MidiPadHue::Yellow,
     KeyPunchKind::RhythmRoll},
    // Row 2 (44..51): Yellow — DIVIDE 1..4 | EUCLID 1..4
    {MidiPadRole::WhiteExpr, KeyboardModel::RhythmLab, 4u, MidiPadHue::Yellow,
     KeyPunchKind::VoiceDivide},
    {MidiPadRole::WhiteExpr, KeyboardModel::RhythmLab, 5u, MidiPadHue::Yellow,
     KeyPunchKind::VoiceDivide},
    {MidiPadRole::WhiteExpr, KeyboardModel::RhythmLab, 6u, MidiPadHue::Yellow,
     KeyPunchKind::VoiceDivide},
    {MidiPadRole::WhiteExpr, KeyboardModel::RhythmLab, 7u, MidiPadHue::Yellow,
     KeyPunchKind::VoiceDivide},
    {MidiPadRole::WhiteExpr, KeyboardModel::RhythmLab, 8u, MidiPadHue::Yellow,
     KeyPunchKind::VoiceEuclid},
    {MidiPadRole::WhiteExpr, KeyboardModel::RhythmLab, 9u, MidiPadHue::Yellow,
     KeyPunchKind::VoiceEuclid},
    {MidiPadRole::WhiteExpr, KeyboardModel::RhythmLab, 10u, MidiPadHue::Yellow,
     KeyPunchKind::VoiceEuclid},
    {MidiPadRole::WhiteExpr, KeyboardModel::RhythmLab, 11u, MidiPadHue::Yellow,
     KeyPunchKind::VoiceEuclid},
    // Row 3 (52..59): Yellow — STUTTER 1..4 | White — SCENE 1..4
    {MidiPadRole::WhiteExpr, KeyboardModel::RhythmLab, 0u, MidiPadHue::Yellow,
     KeyPunchKind::VoiceStutter},
    {MidiPadRole::WhiteExpr, KeyboardModel::RhythmLab, 1u, MidiPadHue::Yellow,
     KeyPunchKind::VoiceStutter},
    {MidiPadRole::WhiteExpr, KeyboardModel::RhythmLab, 2u, MidiPadHue::Yellow,
     KeyPunchKind::VoiceStutter},
    {MidiPadRole::WhiteExpr, KeyboardModel::RhythmLab, 3u, MidiPadHue::Yellow,
     KeyPunchKind::VoiceStutter},
    {MidiPadRole::SceneSlot, KeyboardModel::LiveMixer, 0u, MidiPadHue::White,
     KeyPunchKind::SnapshotRecall},
    {MidiPadRole::SceneSlot, KeyboardModel::LiveMixer, 1u, MidiPadHue::White,
     KeyPunchKind::SnapshotRecall},
    {MidiPadRole::SceneSlot, KeyboardModel::LiveMixer, 2u, MidiPadHue::White,
     KeyPunchKind::SnapshotRecall},
    {MidiPadRole::SceneSlot, KeyboardModel::LiveMixer, 3u, MidiPadHue::White,
     KeyPunchKind::SnapshotRecall},
    // Row 4 (60..67): Red — FOLD 1..4 | CRUSH 1..4
    {MidiPadRole::WhiteExpr, KeyboardModel::CircuitLab, 4u, MidiPadHue::Red,
     KeyPunchKind::VoiceFold},
    {MidiPadRole::WhiteExpr, KeyboardModel::CircuitLab, 5u, MidiPadHue::Red,
     KeyPunchKind::VoiceFold},
    {MidiPadRole::WhiteExpr, KeyboardModel::CircuitLab, 6u, MidiPadHue::Red,
     KeyPunchKind::VoiceFold},
    {MidiPadRole::WhiteExpr, KeyboardModel::CircuitLab, 7u, MidiPadHue::Red,
     KeyPunchKind::VoiceFold},
    {MidiPadRole::WhiteExpr, KeyboardModel::CircuitLab, 8u, MidiPadHue::Red,
     KeyPunchKind::VoiceCrush},
    {MidiPadRole::WhiteExpr, KeyboardModel::CircuitLab, 9u, MidiPadHue::Red,
     KeyPunchKind::VoiceCrush},
    {MidiPadRole::WhiteExpr, KeyboardModel::CircuitLab, 10u, MidiPadHue::Red,
     KeyPunchKind::VoiceCrush},
    {MidiPadRole::WhiteExpr, KeyboardModel::CircuitLab, 11u, MidiPadHue::Red,
     KeyPunchKind::VoiceCrush},
    // Row 5 (68..75): Red — DUTY 1..4 | DRIVE (72), STARVE (73), SUB-XOR (74), SCATTER (75)
    {MidiPadRole::WhiteExpr, KeyboardModel::LiveMixer, 8u, MidiPadHue::Red,
     KeyPunchKind::VoiceDuty},
    {MidiPadRole::WhiteExpr, KeyboardModel::LiveMixer, 9u, MidiPadHue::Red,
     KeyPunchKind::VoiceDuty},
    {MidiPadRole::WhiteExpr, KeyboardModel::LiveMixer, 10u, MidiPadHue::Red,
     KeyPunchKind::VoiceDuty},
    {MidiPadRole::WhiteExpr, KeyboardModel::LiveMixer, 11u, MidiPadHue::Red,
     KeyPunchKind::VoiceDuty},
    {MidiPadRole::BlackMacro, KeyboardModel::LiveMixer, 0u, MidiPadHue::Red,
     KeyPunchKind::OverloadSurge},
    {MidiPadRole::BlackMacro, KeyboardModel::CircuitLab, 0u, MidiPadHue::Red,
     KeyPunchKind::RailStarve},
    {MidiPadRole::BlackMacro, KeyboardModel::CircuitLab, 6u, MidiPadHue::Red, KeyPunchKind::SubXor},
    {MidiPadRole::BlackMacro, KeyboardModel::CircuitLab, 5u, MidiPadHue::Red,
     KeyPunchKind::PhaseScatter},
    // Row 6 (76..83): Purple — CROSS-PIN 1..4 | RING MOD (80), TURBO (81), DETUNE (82), SPREAD (83)
    {MidiPadRole::WhiteExpr, KeyboardModel::CircuitLab, 0u, MidiPadHue::Purple,
     KeyPunchKind::VoiceXMod},
    {MidiPadRole::WhiteExpr, KeyboardModel::CircuitLab, 1u, MidiPadHue::Purple,
     KeyPunchKind::VoiceXMod},
    {MidiPadRole::WhiteExpr, KeyboardModel::CircuitLab, 2u, MidiPadHue::Purple,
     KeyPunchKind::VoiceXMod},
    {MidiPadRole::WhiteExpr, KeyboardModel::CircuitLab, 3u, MidiPadHue::Purple,
     KeyPunchKind::VoiceXMod},
    {MidiPadRole::BlackMacro, KeyboardModel::CircuitLab, 1u, MidiPadHue::Purple,
     KeyPunchKind::RingXor},
    {MidiPadRole::BlackMacro, KeyboardModel::CircuitLab, 2u, MidiPadHue::Purple,
     KeyPunchKind::LfoTurbo},
    {MidiPadRole::BlackMacro, KeyboardModel::LiveMixer, 6u, MidiPadHue::Purple,
     KeyPunchKind::DetuneChorus},
    {MidiPadRole::BlackMacro, KeyboardModel::LiveMixer, 7u, MidiPadHue::Purple,
     KeyPunchKind::PolySpread},
    // Row 7 (84..91): Blue — OCTAVE 1..4 | SUB OCT (88), RATIO (89), UNISON (90), HARD SYNC (91)
    {MidiPadRole::WhiteExpr, KeyboardModel::LiveMixer, 4u, MidiPadHue::Blue,
     KeyPunchKind::VoiceSiren},
    {MidiPadRole::WhiteExpr, KeyboardModel::LiveMixer, 5u, MidiPadHue::Blue,
     KeyPunchKind::VoiceSiren},
    {MidiPadRole::WhiteExpr, KeyboardModel::LiveMixer, 6u, MidiPadHue::Blue,
     KeyPunchKind::VoiceSiren},
    {MidiPadRole::WhiteExpr, KeyboardModel::LiveMixer, 7u, MidiPadHue::Blue,
     KeyPunchKind::VoiceSiren},
    {MidiPadRole::BlackMacro, KeyboardModel::LiveMixer, 1u, MidiPadHue::Blue,
     KeyPunchKind::SubDrop},
    {MidiPadRole::BlackMacro, KeyboardModel::LiveMixer, 2u, MidiPadHue::Blue,
     KeyPunchKind::RatioMagnet},
    {MidiPadRole::BlackMacro, KeyboardModel::LiveMixer, 5u, MidiPadHue::Blue,
     KeyPunchKind::MonoFocus},
    {MidiPadRole::BlackMacro, KeyboardModel::CircuitLab, 4u, MidiPadHue::Blue,
     KeyPunchKind::HardSync},
    // Row 8 (92..99): Green — FILTER 1..4 | LOW PASS (96), HIGH PASS (97), SCREAM (98), FEEDBACK
    // (99)
    {MidiPadRole::WhiteExpr, KeyboardModel::LiveMixer, 0u, MidiPadHue::Green,
     KeyPunchKind::VoiceFormant},
    {MidiPadRole::WhiteExpr, KeyboardModel::LiveMixer, 1u, MidiPadHue::Green,
     KeyPunchKind::VoiceFormant},
    {MidiPadRole::WhiteExpr, KeyboardModel::LiveMixer, 2u, MidiPadHue::Green,
     KeyPunchKind::VoiceFormant},
    {MidiPadRole::WhiteExpr, KeyboardModel::LiveMixer, 3u, MidiPadHue::Green,
     KeyPunchKind::VoiceFormant},
    {MidiPadRole::BlackMacro, KeyboardModel::LiveMixer, 3u, MidiPadHue::Green,
     KeyPunchKind::DubLpfDrop},
    {MidiPadRole::BlackMacro, KeyboardModel::LiveMixer, 4u, MidiPadHue::Green,
     KeyPunchKind::HighPass},
    {MidiPadRole::BlackMacro, KeyboardModel::CircuitLab, 3u, MidiPadHue::Green,
     KeyPunchKind::FilterScream},
    {MidiPadRole::BlackMacro, KeyboardModel::CircuitLab, 7u, MidiPadHue::Green,
     KeyPunchKind::FeedbackRoar},
}};

} // namespace ruido
