#include "core/MidiKeybedEngine.h"

#include "core/DspMath.h"
#include "core/KeyboardModel.h"

namespace ruido {

namespace {

constexpr uint16_t kMidiRepressThreshQ16 = 6554u; // ~10% squeeze to re-latch an already-latched pad

inline uint16_t midiPress7ToQ16(uint8_t val7) noexcept {
    const uint32_t v = static_cast<uint32_t>(val7 & 0x7Fu);
    return static_cast<uint16_t>((v * 65535u + 63u) / 127u);
}

inline float midiDequantQ16(uint16_t q) noexcept {
    return static_cast<float>(q) * (1.0f / 65535.0f);
}

constexpr uint64_t kSceneGridBits =
    (0x0FULL << (MidiKeybedEngine::kSceneNoteBase - MidiKeybedEngine::kGridNoteBase));

} // namespace

void MidiKeybedEngine::reset() noexcept {
    heldGridMask_ = 0u;
    polyAtGridMask_ = 0u;
    latchedGridMask_ = 0u;
    repressGridMask_ = 0u;
    ccActiveGridMask_ = 0u;
    gridPressQ16_.fill(0u);
    latchedPressQ16_.fill(0u);
    gridPressSeq_.fill(0u);
    ccPressQ16_.fill(0u);
    ccPressSeq_.fill(0u);
    ccVal7_.fill(0u);
    latchActive_ = false;
}

void MidiKeybedEngine::releaseAllHeld(KeyboardEngine& keyboard) noexcept {
    (void)keyboard;
    heldGridMask_ = 0u;
    polyAtGridMask_ = 0u;
    repressGridMask_ = 0u;
    gridPressQ16_.fill(0u);
    gridPressSeq_.fill(0u);
}

bool MidiKeybedEngine::setCcMacro7(size_t idx, uint8_t val7, KeyboardEngine& keyboard,
                                   uint64_t& outClearedSiblingMask) noexcept {
    outClearedSiblingMask = 0u;
    if (idx >= kNumGridPads || kMidiGridSpecs[idx].role == MidiPadRole::SceneSlot) {
        return false;
    }
    const uint8_t v7 = static_cast<uint8_t>(val7 & 0x7Fu);
    const uint64_t bit = 1ULL << idx;
    const bool wasActive = ((ccActiveGridMask_ & bit) != 0u);
    if (v7 == 0u) {
        ccVal7_[idx] = 0u;
        ccPressQ16_[idx] = 0u;
        ccPressSeq_[idx] = 0u;
        ccActiveGridMask_ &= ~bit;
        return wasActive;
    }

    // Mutually-exclusive per-oscillator Rhythm Lab engines (`DIVIDE` idx 8..11, `EUCLID` 12..15,
    // `STUTTER` 16..19): engaging one via CC cleanly zeroes sibling CC engines on that oscillator
    // so returning the active knob to 0% always restores a clean drone without surprise jumps.
    const MidiPadSpec spec = kMidiGridSpecs[idx];
    if (spec.model == KeyboardModel::RhythmLab && spec.role == MidiPadRole::WhiteExpr) {
        const size_t osc = static_cast<size_t>(spec.subIdx & 3u);
        for (size_t base = 8u; base <= 16u; base += 4u) {
            const size_t sib = base + osc;
            if (sib != idx && ((ccActiveGridMask_ >> sib) & 1ULL) != 0u) {
                const uint64_t sibBit = 1ULL << sib;
                ccActiveGridMask_ &= ~sibBit;
                ccVal7_[sib] = 0u;
                ccPressQ16_[sib] = 0u;
                ccPressSeq_[sib] = 0u;
                outClearedSiblingMask |= sibBit;
            }
        }
    }

    const uint16_t nextQ16 = midiPress7ToQ16(v7);
    const bool changed = (!wasActive || ccVal7_[idx] != v7 || outClearedSiblingMask != 0u);
    ccActiveGridMask_ |= bit;
    ccVal7_[idx] = v7;
    ccPressQ16_[idx] = nextQ16;
    ccPressSeq_[idx] = keyboard.allocatePressSeq();
    return changed;
}

bool MidiKeybedEngine::clearAllCcMacros() noexcept {
    if (ccActiveGridMask_ == 0u) {
        return false;
    }
    ccActiveGridMask_ = 0u;
    ccPressQ16_.fill(0u);
    ccPressSeq_.fill(0u);
    ccVal7_.fill(0u);
    return true;
}

void MidiKeybedEngine::onLatchStateChanged(bool latchActive) noexcept {
    latchActive_ = latchActive;
    repressGridMask_ = 0u;
    if (!latchActive) {
        latchedGridMask_ = 0u;
        latchedPressQ16_.fill(0u);
        return;
    }
    const uint64_t exprHeld = heldGridMask_ & ~kSceneGridBits;
    for (size_t i = 0u; i < kNumGridPads; ++i) {
        const uint64_t bit = 1ULL << i;
        if ((exprHeld & bit) != 0u) {
            latchedGridMask_ |= bit;
            latchedPressQ16_[i] = gridPressQ16_[i];
        }
    }
}

bool MidiKeybedEngine::onMidiMessage(uint8_t statusByte, uint8_t data1, uint8_t data2,
                                     bool saveArmed, KeyboardEngine& keyboard,
                                     int8_t& outSaveSceneSlot,
                                     bool& outNewExpressivePress) noexcept {
    outSaveSceneSlot = -1;
    outNewExpressivePress = false;
    if (statusByte < 0x80u || statusByte >= 0xF0u) {
        return false;
    }
    const uint8_t type = static_cast<uint8_t>(statusByte & 0xF0u);
    const uint8_t d1 = static_cast<uint8_t>(data1 & 0x7Fu);
    const uint8_t d2 = static_cast<uint8_t>(data2 & 0x7Fu);

    if (type == 0xB0u) {
        if (d1 == 120u || d1 == 123u) {
            const bool hadHeld = anyNoteHeld();
            releaseAllHeld(keyboard);
            return hadHeld;
        }
        return false;
    }

    if (type == 0x80u || (type == 0x90u && d2 == 0u)) {
        if (d1 >= kGridNoteBase && d1 <= kGridNoteEnd) {
            const size_t idx = static_cast<size_t>(d1 - kGridNoteBase);
            const uint64_t bit = 1ULL << idx;
            if ((heldGridMask_ & bit) == 0u) {
                return false;
            }
            heldGridMask_ &= ~bit;
            polyAtGridMask_ &= ~bit;
            repressGridMask_ &= ~bit;
            gridPressQ16_[idx] = 0u;
            gridPressSeq_[idx] = 0u;
            return true;
        }
        return false;
    }

    if (type == 0x90u) {
        if (d1 >= kGridNoteBase && d1 <= kGridNoteEnd) {
            const size_t idx = static_cast<size_t>(d1 - kGridNoteBase);
            if (saveArmed && kMidiGridSpecs[idx].role == MidiPadRole::SceneSlot) {
                outSaveSceneSlot = static_cast<int8_t>(kMidiGridSpecs[idx].subIdx);
                return true;
            }
            const uint64_t bit = 1ULL << idx;
            const bool wasHeld = ((heldGridMask_ & bit) != 0u);
            const uint16_t qVal = midiPress7ToQ16(d2);
            heldGridMask_ |= bit;
            polyAtGridMask_ &= ~bit;
            gridPressQ16_[idx] = qVal;
            if (!wasHeld) {
                gridPressSeq_[idx] = keyboard.allocatePressSeq();
                if (kMidiGridSpecs[idx].role != MidiPadRole::SceneSlot) {
                    outNewExpressivePress = true;
                    if (latchActive_) {
                        if ((latchedGridMask_ & bit) != 0u && qVal < kMidiRepressThreshQ16) {
                            repressGridMask_ |= bit;
                        } else {
                            latchedGridMask_ |= bit;
                            repressGridMask_ &= ~bit;
                            latchedPressQ16_[idx] = qVal;
                        }
                    }
                }
            }
            return true;
        }
        return false;
    }

    if (type == 0xA0u) {
        if (d1 < kGridNoteBase || d1 > kGridNoteEnd) {
            return false;
        }
        const size_t idx = static_cast<size_t>(d1 - kGridNoteBase);
        const uint64_t bit = 1ULL << idx;
        if ((heldGridMask_ & bit) == 0u) {
            return false;
        }
        const uint16_t qVal = midiPress7ToQ16(d2);
        polyAtGridMask_ |= bit;
        gridPressQ16_[idx] = qVal;
        if (latchActive_ && kMidiGridSpecs[idx].role != MidiPadRole::SceneSlot) {
            latchedGridMask_ |= bit;
            if ((repressGridMask_ & bit) != 0u) {
                if (qVal >= kMidiRepressThreshQ16) {
                    repressGridMask_ &= ~bit;
                    latchedPressQ16_[idx] = qVal;
                }
            } else if (qVal > latchedPressQ16_[idx]) {
                latchedPressQ16_[idx] = qVal;
            }
        }
        return true;
    }

    if (type == 0xD0u) {
        if (heldGridMask_ == 0u) {
            return false;
        }
        const uint16_t qVal = midiPress7ToQ16(d1);
        bool anyUpdated = false;
        for (size_t idx = 0u; idx < kNumGridPads; ++idx) {
            const uint64_t bit = 1ULL << idx;
            if ((heldGridMask_ & bit) != 0u && (polyAtGridMask_ & bit) == 0u) {
                gridPressQ16_[idx] = qVal;
                anyUpdated = true;
                if (latchActive_ && kMidiGridSpecs[idx].role != MidiPadRole::SceneSlot) {
                    latchedGridMask_ |= bit;
                    if ((repressGridMask_ & bit) != 0u) {
                        if (qVal >= kMidiRepressThreshQ16) {
                            repressGridMask_ &= ~bit;
                            latchedPressQ16_[idx] = qVal;
                        }
                    } else if (qVal > latchedPressQ16_[idx]) {
                        latchedPressQ16_[idx] = qVal;
                    }
                }
            }
        }
        return anyUpdated;
    }

    return false;
}

std::array<bool, kNumSnapshots> MidiKeybedEngine::snapKeysHeld() const noexcept {
    constexpr size_t kBase = kSceneNoteBase - kGridNoteBase;
    return {
        ((heldGridMask_ >> (kBase + 0u)) & 1ULL) != 0u,
        ((heldGridMask_ >> (kBase + 1u)) & 1ULL) != 0u,
        ((heldGridMask_ >> (kBase + 2u)) & 1ULL) != 0u,
        ((heldGridMask_ >> (kBase + 3u)) & 1ULL) != 0u,
    };
}

std::array<float, kNumSnapshots> MidiKeybedEngine::snapKeysPressure() const noexcept {
    constexpr size_t kBase = kSceneNoteBase - kGridNoteBase;
    return {
        (((heldGridMask_ >> (kBase + 0u)) & 1ULL) != 0u) ? midiDequantQ16(gridPressQ16_[kBase + 0u])
                                                         : 0.0f,
        (((heldGridMask_ >> (kBase + 1u)) & 1ULL) != 0u) ? midiDequantQ16(gridPressQ16_[kBase + 1u])
                                                         : 0.0f,
        (((heldGridMask_ >> (kBase + 2u)) & 1ULL) != 0u) ? midiDequantQ16(gridPressQ16_[kBase + 2u])
                                                         : 0.0f,
        (((heldGridMask_ >> (kBase + 3u)) & 1ULL) != 0u) ? midiDequantQ16(gridPressQ16_[kBase + 3u])
                                                         : 0.0f,
    };
}

uint8_t MidiKeybedEngine::heldVoiceColumnMask() const noexcept {
    uint8_t mask = 0u;
    if (heldGridMask_ == 0u) {
        return 0u;
    }
    for (size_t idx = 0u; idx < kNumGridPads; ++idx) {
        if (((heldGridMask_ >> idx) & 1ULL) != 0u &&
            kMidiGridSpecs[idx].role == MidiPadRole::WhiteExpr) {
            mask |= static_cast<uint8_t>(1u << (kMidiGridSpecs[idx].subIdx & 3u));
        }
    }
    return mask;
}

void MidiKeybedEngine::syncActiveModelToKeyboard(KeyboardEngine& keyboard) const noexcept {
    const KeyboardModel active = keyboard.model();
    std::array<uint16_t, kNumTopMacroKeys> liveBlackQ16{};
    std::array<uint16_t, kMuteWhiteKeyBase> liveWhiteQ16{};
    std::array<uint16_t, kNumTopMacroKeys> liveBlackSeq{};
    std::array<uint16_t, kMuteWhiteKeyBase> liveWhiteSeq{};
    std::array<uint16_t, kNumTopMacroKeys> latBlackQ16{};
    std::array<uint16_t, kMuteWhiteKeyBase> latWhiteQ16{};
    uint16_t liveBlackMask = 0u;
    uint16_t liveWhiteMask = 0u;
    uint16_t latBlackMask = 0u;
    uint16_t latWhiteMask = 0u;

    for (size_t idx = 0u; idx < kNumGridPads; ++idx) {
        const MidiPadSpec spec = kMidiGridSpecs[idx];
        if (spec.model != active || spec.role == MidiPadRole::SceneSlot) {
            continue;
        }
        const uint64_t bit = 1ULL << idx;
        const bool isHeld = ((heldGridMask_ & bit) != 0u);
        const bool isLat = latchActive_ && ((latchedGridMask_ & bit) != 0u);
        const bool isCc = ((ccActiveGridMask_ & bit) != 0u);
        if (!isHeld && !isLat && !isCc) {
            continue;
        }
        uint16_t liveQ = isHeld ? gridPressQ16_[idx] : 0u;
        if (isCc && ccPressQ16_[idx] > liveQ) {
            liveQ = ccPressQ16_[idx];
        }
        const uint16_t subBit = static_cast<uint16_t>(1u << spec.subIdx);
        if (spec.role == MidiPadRole::BlackMacro) {
            if (isHeld || isCc) {
                liveBlackMask |= subBit;
                liveBlackQ16[spec.subIdx] = liveQ;
                liveBlackSeq[spec.subIdx] = isHeld ? gridPressSeq_[idx] : 0u;
            }
            if (isLat) {
                latBlackMask |= subBit;
                latBlackQ16[spec.subIdx] = latchedPressQ16_[idx];
            }
        } else {
            if (isHeld || isCc) {
                liveWhiteMask |= subBit;
                liveWhiteQ16[spec.subIdx] = liveQ;
                liveWhiteSeq[spec.subIdx] = isHeld ? gridPressSeq_[idx] : 0u;
            }
            if (isLat) {
                latWhiteMask |= subBit;
                latWhiteQ16[spec.subIdx] = latchedPressQ16_[idx];
            }
        }
    }

    keyboard.setMidiPadOverlay(liveBlackQ16, liveWhiteQ16, liveBlackSeq, liveWhiteSeq,
                               liveBlackMask, liveWhiteMask, latBlackQ16, latWhiteQ16, latBlackMask,
                               latWhiteMask);
}

void MidiKeybedEngine::buildModelBuffers(KeyboardModel model, bool includeLatched,
                                         std::array<bool, kNumBlackKeys>& outBlackHeld,
                                         std::array<bool, kNumWhiteKeys>& outWhiteHeld,
                                         std::array<float, kNumBlackKeys>& outBlackPress,
                                         std::array<float, kNumWhiteKeys>& outWhitePress,
                                         std::array<uint16_t, kNumBlackKeys>& outBlackSeq,
                                         std::array<uint16_t, kNumWhiteKeys>& outWhiteSeq,
                                         uint16_t& outBlackMask, uint16_t& outWhiteMask,
                                         uint16_t& outMaxLiveSeq) const noexcept {
    outBlackHeld.fill(false);
    outWhiteHeld.fill(false);
    outBlackPress.fill(0.0f);
    outWhitePress.fill(0.0f);
    outBlackSeq.fill(0u);
    outWhiteSeq.fill(0u);
    outBlackMask = 0u;
    outWhiteMask = 0u;
    outMaxLiveSeq = 0u;

    for (size_t idx = 0u; idx < kNumGridPads; ++idx) {
        const MidiPadSpec spec = kMidiGridSpecs[idx];
        if (spec.model != model || spec.role == MidiPadRole::SceneSlot) {
            continue;
        }
        const uint64_t bit = 1ULL << idx;
        const bool isHeld = ((heldGridMask_ & bit) != 0u);
        const bool isLat = includeLatched && latchActive_ && ((latchedGridMask_ & bit) != 0u);
        const bool isCc = ((ccActiveGridMask_ & bit) != 0u);
        if (!isHeld && !isLat && !isCc) {
            continue;
        }
        uint16_t q = isHeld ? gridPressQ16_[idx] : 0u;
        if (isLat && latchedPressQ16_[idx] > q) {
            q = latchedPressQ16_[idx];
        }
        if (isCc && ccPressQ16_[idx] > q) {
            q = ccPressQ16_[idx];
        }
        const uint16_t seq =
            isHeld ? static_cast<uint16_t>(gridPressSeq_[idx] + 4u) : (isCc ? 2u : 1u);
        if (isHeld && gridPressSeq_[idx] > outMaxLiveSeq) {
            outMaxLiveSeq = gridPressSeq_[idx];
        }
        const uint16_t subBit = static_cast<uint16_t>(1u << spec.subIdx);
        if (spec.role == MidiPadRole::BlackMacro) {
            outBlackHeld[spec.subIdx] = true;
            outBlackMask |= subBit;
            outBlackPress[spec.subIdx] = midiDequantQ16(q);
            outBlackSeq[spec.subIdx] = seq;
        } else {
            outWhiteHeld[spec.subIdx] = true;
            outWhiteMask |= subBit;
            outWhitePress[spec.subIdx] = midiDequantQ16(q);
            outWhiteSeq[spec.subIdx] = seq;
        }
    }
}

void MidiKeybedEngine::applyCrossModelOverlays(KeyboardModel activeModel,
                                               const GlobalConfigState& config,
                                               uint16_t latestActiveLiveSeq,
                                               EngineControlState& state,
                                               HudState& hud) const noexcept {
    const uint64_t combinedMask =
        heldGridMask_ | (latchActive_ ? latchedGridMask_ : 0u) | ccActiveGridMask_;
    if ((combinedMask & ~kSceneGridBits) == 0u && (heldGridMask_ & kSceneGridBits) == 0u) {
        return;
    }

    uint16_t winningLiveSeq = latestActiveLiveSeq;

    // Count cross-model latched pads toward `hud.keyHoldCount` so LATCH toast reflects true total
    if (latchActive_ && latchedGridMask_ != 0u) {
        uint8_t extraLatched = 0u;
        for (size_t idx = 0u; idx < kNumGridPads; ++idx) {
            if (((latchedGridMask_ >> idx) & 1ULL) != 0u &&
                kMidiGridSpecs[idx].model != activeModel &&
                kMidiGridSpecs[idx].role != MidiPadRole::SceneSlot) {
                ++extraLatched;
            }
        }
        hud.keyHoldCount = static_cast<uint8_t>(hud.keyHoldCount + extraLatched);
    }

    for (uint8_t mIdx = 0u; mIdx < static_cast<uint8_t>(KeyboardModel::Count); ++mIdx) {
        const auto m = static_cast<KeyboardModel>(mIdx);
        if (m == activeModel) {
            continue;
        }
        std::array<bool, kNumBlackKeys> bHeld{};
        std::array<bool, kNumWhiteKeys> wHeld{};
        std::array<float, kNumBlackKeys> bPress{};
        std::array<float, kNumWhiteKeys> wPress{};
        std::array<uint16_t, kNumBlackKeys> bSeq{};
        std::array<uint16_t, kNumWhiteKeys> wSeq{};
        uint16_t bMask = 0u;
        uint16_t wMask = 0u;
        uint16_t maxLiveSeq = 0u;
        buildModelBuffers(m, true, bHeld, wHeld, bPress, wPress, bSeq, wSeq, bMask, wMask,
                          maxLiveSeq);
        if ((bMask | wMask) == 0u) {
            continue;
        }

        EngineControlState tmpState{};
        tmpState.voices = state.voices;
        tmpState.global = state.global;
        HudState tmpHud{};
        GlobalConfigState cleanCfg = config;
        cleanCfg.muteMode = KeySwitchMode::Momentary;
        const KeyboardLatchState emptyLatch{};
        const KeyboardInputView view{bHeld, wHeld, bPress, wPress, bSeq,       wSeq,
                                     bMask, wMask, 0u,     0u,     emptyLatch, cleanCfg};
        keyboardModelOps(m).evaluate(view, tmpState, tmpHud);
        blendWeightedKeyMod(state.keyMod, state.voicePressure, tmpState.keyMod,
                            tmpState.voicePressure, 1.0f, true);

        if (!hud.shiftHeld && maxLiveSeq > winningLiveSeq &&
            tmpHud.activePunch != KeyPunchKind::None) {
            winningLiveSeq = maxLiveSeq;
            hud.activePunch = tmpHud.activePunch;
            hud.activePunchVoice = tmpHud.activePunchVoice;
            hud.activePunchValue = tmpHud.activePunchValue;
        }
    }

    // Macro Channel SCENE 1-4 pads (Notes 56..59) also surface SnapshotRecall punch when latest!
    if (!hud.shiftHeld && !hud.saveArmed && (heldGridMask_ & kSceneGridBits) != 0u) {
        constexpr size_t kBase = kSceneNoteBase - kGridNoteBase;
        for (uint8_t s = 0u; s < kNumSnapshots; ++s) {
            const size_t idx = kBase + s;
            if (((heldGridMask_ >> idx) & 1ULL) != 0u && gridPressSeq_[idx] > winningLiveSeq) {
                winningLiveSeq = gridPressSeq_[idx];
                hud.activePunch = KeyPunchKind::SnapshotRecall;
                hud.activePunchVoice = s;
                hud.activePunchValue = midiDequantQ16(gridPressQ16_[idx]);
            }
        }
    }
}

void MidiKeybedEngine::choreographCrossModelLedsIfIdle(KeyboardModel activeModel, float animPhase,
                                                       const EngineControlState& state,
                                                       const HudState& hud, uint8_t stutterGateMask,
                                                       float rhythmPhase01,
                                                       LedState& outLeds) const noexcept {
    if (!state.global.masterRun || hud.shiftHeld || hud.saveArmed) {
        return;
    }
    KeyboardModel leadModel = KeyboardModel::Count;
    uint16_t leadSeq = 0u;
    for (uint8_t mIdx = 0u; mIdx < static_cast<uint8_t>(KeyboardModel::Count); ++mIdx) {
        const auto m = static_cast<KeyboardModel>(mIdx);
        if (m == activeModel) {
            continue;
        }
        std::array<bool, kNumBlackKeys> bHeld{};
        std::array<bool, kNumWhiteKeys> wHeld{};
        std::array<float, kNumBlackKeys> bPress{};
        std::array<float, kNumWhiteKeys> wPress{};
        std::array<uint16_t, kNumBlackKeys> bSeq{};
        std::array<uint16_t, kNumWhiteKeys> wSeq{};
        uint16_t bMask = 0u;
        uint16_t wMask = 0u;
        uint16_t maxLiveSeq = 0u;
        buildModelBuffers(m, true, bHeld, wHeld, bPress, wPress, bSeq, wSeq, bMask, wMask,
                          maxLiveSeq);
        if ((bMask | wMask) != 0u && (leadModel == KeyboardModel::Count || maxLiveSeq >= leadSeq)) {
            leadModel = m;
            leadSeq = maxLiveSeq;
        }
    }
    if (leadModel == KeyboardModel::Count) {
        return;
    }

    std::array<bool, kNumBlackKeys> bHeld{};
    std::array<bool, kNumWhiteKeys> wHeld{};
    std::array<float, kNumBlackKeys> bPress{};
    std::array<float, kNumWhiteKeys> wPress{};
    std::array<uint16_t, kNumBlackKeys> bSeq{};
    std::array<uint16_t, kNumWhiteKeys> wSeq{};
    uint16_t bMask = 0u;
    uint16_t wMask = 0u;
    uint16_t maxLiveSeq = 0u;
    buildModelBuffers(leadModel, true, bHeld, wHeld, bPress, wPress, bSeq, wSeq, bMask, wMask,
                      maxLiveSeq);
    const KeyboardLatchState emptyLatch{};
    const KeyboardInputView view{bHeld, wHeld, bPress, wPress, bSeq,       wSeq,
                                 bMask, wMask, 0u,     0u,     emptyLatch, hud.config};
    keyboardModelOps(leadModel).choreographActiveLeds(view, animPhase, state, hud, stutterGateMask,
                                                      rhythmPhase01, outLeds);
}

} // namespace ruido
