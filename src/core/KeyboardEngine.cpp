#include "core/KeyboardEngine.h"

#include "core/DspMath.h"
#include "core/KeyboardModel.h"
#include "core/KeyboardModelSpec.h"
#include "core/LfoMath.h"
#include "core/RhythmMath.h"

namespace ruido {

namespace {

constexpr uint16_t kAnalogWhiteExprMask = 0x0FFFu;    // White 0..11
constexpr uint16_t kAnalogBlackExprMask = 0x00FFu;    // Black 0..7 (OP1..GLO)
constexpr uint16_t kRepressLatchThresholdQ16 = 6554u; // ~10% squeeze to re-latch already-held pad

inline void beginLatchedPress(uint16_t bit, uint16_t qVal, uint16_t& ioLatchedMask,
                              uint16_t& ioRepressMask, uint16_t& ioLatchedQ16) noexcept {
    if ((ioLatchedMask & bit) != 0u && qVal < kRepressLatchThresholdQ16) {
        ioRepressMask |= bit;
    } else {
        ioLatchedMask |= bit;
        ioRepressMask &= static_cast<uint16_t>(~bit);
        ioLatchedQ16 = qVal;
    }
}

inline void trackLatchedPeak(uint16_t bit, uint16_t qVal, uint16_t& ioLatchedMask,
                             uint16_t& ioRepressMask, uint16_t& ioLatchedQ16) noexcept {
    ioLatchedMask |= bit;
    if ((ioRepressMask & bit) != 0u) {
        if (qVal >= kRepressLatchThresholdQ16) {
            ioRepressMask &= static_cast<uint16_t>(~bit);
            ioLatchedQ16 = qVal;
        }
    } else if (qVal > ioLatchedQ16) {
        ioLatchedQ16 = qVal;
    }
}

inline uint16_t quantizePressureU16(float p) noexcept {
    return static_cast<uint16_t>(clampf(p, 0.0f, 1.0f) * 65535.0f + 0.5f);
}

inline float dequantizePressureU16(uint16_t q) noexcept {
    return static_cast<float>(q) * (1.0f / 65535.0f);
}

inline uint8_t quantizeU16ToU8(uint16_t q) noexcept {
    return static_cast<uint8_t>((static_cast<uint32_t>(q) * 255u + 32767u) / 65535u);
}

inline uint8_t popcount16(uint16_t v) noexcept {
    uint8_t c = 0u;
    while (v != 0u) {
        v &= static_cast<uint16_t>(v - 1u);
        ++c;
    }
    return c;
}

constexpr std::array<KeyboardModelOps, static_cast<size_t>(KeyboardModel::Count)> kModelOpsTable = {
    {
        {&evaluateLiveMixerModel, &choreographLiveMixerLeds},
        {&evaluateCircuitLabModel, &choreographCircuitLabLeds},
        {&evaluateRhythmLabModel, &choreographRhythmLabLeds},
    }};

} // namespace

const KeyboardModelOps& keyboardModelOps(KeyboardModel model) noexcept {
    const auto idx = static_cast<size_t>(model);
    return (idx < kModelOpsTable.size()) ? kModelOpsTable[idx] : kModelOpsTable[0];
}

void KeyboardEngine::clearKeyHold() noexcept {
    holdActive_ = false;
    latchedBlackMask_ = 0u;
    latchedWhiteMask_ = 0u;
    midiLatBlackMask_ = 0u;
    midiLatWhiteMask_ = 0u;
    repressBlackMask_ = 0u;
    repressWhiteMask_ = 0u;
    latchedBlackPressureQ16_.fill(0u);
    latchedWhitePressureQ16_.fill(0u);
    midiLatBlackPressureQ16_.fill(0u);
    midiLatWhitePressureQ16_.fill(0u);
}

void KeyboardEngine::reset() noexcept {
    model_ = KeyboardModel::LiveMixer;
    blackPressureQ16_.fill(0u);
    whitePressureQ16_.fill(0u);
    blackPressSeq_.fill(0u);
    whitePressSeq_.fill(0u);
    loopBlackPressureQ16_.fill(0u);
    loopWhitePressureQ16_.fill(0u);
    midiBlackPressureQ16_.fill(0u);
    midiWhitePressureQ16_.fill(0u);
    midiBlackSeq_.fill(0u);
    midiWhiteSeq_.fill(0u);
    midiMuteSeq_.fill(0u);
    midiSoloSeq_.fill(0u);
    loopBlackMask_ = 0u;
    loopWhiteMask_ = 0u;
    midiBlackMask_ = 0u;
    midiWhiteMask_ = 0u;
    clearKeyHold();
    heldBlackMask_ = 0u;
    heldWhiteMask_ = 0u;
    shiftSwallowedBlackMask_ = 0u;
    shiftSwallowedWhiteMask_ = 0u;
    pressCounter_ = 0u;
    shiftModelSeq_ = 0u;
    unassignedChannelEvent_ = -1;
    shiftSceneMask_ = 0u;
    shiftSoloHeldMask_ = 0u;
    midiMuteHeldMask_ = 0u;
    midiSoloHeldMask_ = 0u;
    ccMuteHeldMask_ = 0u;
    ccSoloHeldMask_ = 0u;
    shiftModelEvent_ = -1;
    holdToggledEvent_ = false;
    tapTempoEvent_ = false;
    midiClockSynced_ = false;
    midiShiftHeld_ = false;
    latch_ = {};
    config_ = {};
    wipePhase_ = 0.0f;
}

void KeyboardEngine::setModel(KeyboardModel nextModel) noexcept {
    if (static_cast<uint8_t>(nextModel) >= static_cast<uint8_t>(KeyboardModel::Count)) {
        return;
    }
    if (model_ != nextModel) {
        model_ = nextModel;
        clearKeyHold();
        wipePhase_ = 1.0f;
    }
}

void KeyboardEngine::syncConfig(const GlobalConfigState& config) noexcept {
    config_ = config;
    if (config_.muteMode == KeySwitchMode::Momentary) {
        latch_ = {};
    }
}

float KeyboardEngine::maxHeldPressure() const noexcept {
    uint16_t qMax = 0u;
    for (size_t i = 0u; i < kNumBlackKeys; ++i) {
        if (isBlackHeld(i) && blackPressureQ16_[i] > qMax) {
            qMax = blackPressureQ16_[i];
        }
        if (i < kNumTopMacroKeys && ((midiBlackMask_ >> i) & 1u) != 0u &&
            midiBlackPressureQ16_[i] > qMax) {
            qMax = midiBlackPressureQ16_[i];
        }
    }
    for (size_t i = 0u; i < kNumWhiteKeys; ++i) {
        if (isWhiteHeld(i) && whitePressureQ16_[i] > qMax) {
            qMax = whitePressureQ16_[i];
        }
        if (i < kMuteWhiteKeyBase && ((midiWhiteMask_ >> i) & 1u) != 0u &&
            midiWhitePressureQ16_[i] > qMax) {
            qMax = midiWhitePressureQ16_[i];
        }
    }
    return dequantizePressureU16(qMax);
}

uint16_t KeyboardEngine::nextPressSeq() noexcept {
    if (pressCounter_ >= 0xFFF0u) {
        pressCounter_ = 4u;
        for (size_t i = 0u; i < kNumBlackKeys; ++i) {
            if (blackPressSeq_[i] != 0u) {
                blackPressSeq_[i] = ++pressCounter_;
            }
        }
        for (size_t i = 0u; i < kNumWhiteKeys; ++i) {
            if (whitePressSeq_[i] != 0u) {
                whitePressSeq_[i] = ++pressCounter_;
            }
        }
        if (shiftModelSeq_ != 0u) {
            shiftModelSeq_ = ++pressCounter_;
        }
    }
    return ++pressCounter_;
}

void KeyboardEngine::onBlackRisingEdge(size_t idx) noexcept {
    const uint16_t seq = nextPressSeq();
    blackPressSeq_[idx] = seq;

    if (idx == kShiftBlackKeyIdx) {
        shiftModelSeq_ = 0u;
        return;
    }

    if (isShiftHeld()) {
        shiftSwallowedBlackMask_ |= static_cast<uint16_t>(1u << idx);
        if (idx < static_cast<size_t>(KeyboardModel::Count)) {
            shiftModelEvent_ = static_cast<int8_t>(idx);
            shiftModelSeq_ = seq;
            return;
        }
        unassignedChannelEvent_ = static_cast<int16_t>(phantomBlackKeyChannel(idx));
        return;
    }

    if (idx == kHoldBlackKeyIdx) {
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
        return;
    }

    if (idx == kTapBlackKeyIdx) {
        if (model_ == KeyboardModel::RhythmLab || midiClockSynced_) {
            tapTempoEvent_ = true;
        } else {
            unassignedChannelEvent_ = static_cast<int16_t>(phantomBlackKeyChannel(idx));
        }
        return;
    }

    // Expressive top pad (OP1..GLO) pressed while LATCH is engaged -> latch (or arm re-press)!
    if (holdActive_ && idx < kNumTopMacroKeys) {
        beginLatchedPress(static_cast<uint16_t>(1u << idx), blackPressureQ16_[idx],
                          latchedBlackMask_, repressBlackMask_, latchedBlackPressureQ16_[idx]);
    }
}

void KeyboardEngine::onWhiteRisingEdge(uint8_t whiteIdx) noexcept {
    const uint16_t seq = nextPressSeq();
    whitePressSeq_[whiteIdx] = seq;
    const uint16_t wBit = static_cast<uint16_t>(1u << whiteIdx);

    if (isShiftHeld()) {
        shiftSwallowedWhiteMask_ |= wBit;
        if (whiteIdx >= kSceneWhiteKeyBase && whiteIdx < kSceneWhiteKeyBase + kNumSnapshots) {
            shiftSceneMask_ |= static_cast<uint8_t>(1u << (whiteIdx - kSceneWhiteKeyBase));
            shiftModelSeq_ = 0u;
            return;
        }
        if (whiteIdx >= kMuteWhiteKeyBase && whiteIdx < kMuteWhiteKeyBase + kNumOscillators) {
            onConsoleSoloMuteKeyPress(true, whiteIdx, shiftSoloHeldMask_, config_, latch_);
            shiftSoloHeldMask_ |= static_cast<uint8_t>(1u << (whiteIdx - kMuteWhiteKeyBase));
            shiftModelSeq_ = 0u;
            return;
        }
        unassignedChannelEvent_ = static_cast<int16_t>(phantomWhiteKeyChannel(whiteIdx));
        return;
    }

    if (whiteIdx >= kMuteWhiteKeyBase && whiteIdx < kMuteWhiteKeyBase + kNumOscillators) {
        onConsoleSoloMuteKeyPress(false, whiteIdx, 0u, config_, latch_);
        return;
    }

    if (holdActive_ && whiteIdx < kMuteWhiteKeyBase) {
        beginLatchedPress(wBit, whitePressureQ16_[whiteIdx], latchedWhiteMask_, repressWhiteMask_,
                          latchedWhitePressureQ16_[whiteIdx]);
    }
}

void KeyboardEngine::setBlackGate(BlackKeyId key, bool pressed) noexcept {
    const size_t idx = static_cast<size_t>(key);
    if (idx >= kNumBlackKeys) {
        return;
    }
    const bool wasHeld = isBlackHeld(idx);
    const uint16_t bit = static_cast<uint16_t>(1u << idx);
    if (pressed) {
        heldBlackMask_ |= bit;
        if (blackPressureQ16_[idx] <= 66u) {
            blackPressureQ16_[idx] = quantizePressureU16(kDefaultGatePressure);
        }
        if (!wasHeld) {
            onBlackRisingEdge(idx);
        }
    } else {
        heldBlackMask_ &= static_cast<uint16_t>(~bit);
        shiftSwallowedBlackMask_ &= static_cast<uint16_t>(~bit);
        repressBlackMask_ &= static_cast<uint16_t>(~bit);
        blackPressureQ16_[idx] = 0u;
        blackPressSeq_[idx] = 0u;
        if (idx == kShiftBlackKeyIdx) {
            shiftSceneMask_ = 0u;
            shiftSoloHeldMask_ = 0u;
            shiftModelSeq_ = 0u;
        }
        if (!anyKeyHeld()) {
            pressCounter_ = 0u;
        }
    }
}

void KeyboardEngine::setBlackPressure(BlackKeyId key, float pressure) noexcept {
    const size_t idx = static_cast<size_t>(key);
    if (idx >= kNumBlackKeys) {
        return;
    }
    const float clamped = clampf(pressure, 0.0f, 1.0f);
    const bool wasHeld = isBlackHeld(idx);
    const uint16_t qVal = quantizePressureU16(clamped);
    blackPressureQ16_[idx] = qVal;
    const bool held = (clamped > 0.001f);
    const uint16_t bit = static_cast<uint16_t>(1u << idx);
    if (held) {
        heldBlackMask_ |= bit;
        if (!wasHeld) {
            onBlackRisingEdge(idx);
        } else if (holdActive_ && !isShiftHeld() && idx < kNumTopMacroKeys &&
                   (shiftSwallowedBlackMask_ & bit) == 0u) {
            trackLatchedPeak(bit, qVal, latchedBlackMask_, repressBlackMask_,
                             latchedBlackPressureQ16_[idx]);
        }
    } else {
        heldBlackMask_ &= static_cast<uint16_t>(~bit);
        shiftSwallowedBlackMask_ &= static_cast<uint16_t>(~bit);
        repressBlackMask_ &= static_cast<uint16_t>(~bit);
        blackPressSeq_[idx] = 0u;
        if (idx == kShiftBlackKeyIdx) {
            shiftSceneMask_ = 0u;
            shiftSoloHeldMask_ = 0u;
            shiftModelSeq_ = 0u;
        }
        if (!anyKeyHeld()) {
            pressCounter_ = 0u;
        }
    }
}

void KeyboardEngine::setWhiteGate(uint8_t whiteIdx, bool pressed) noexcept {
    if (whiteIdx >= kNumWhiteKeys) {
        return;
    }
    const bool wasHeld = isWhiteHeld(whiteIdx);
    const uint16_t bit = static_cast<uint16_t>(1u << whiteIdx);
    if (pressed) {
        heldWhiteMask_ |= bit;
        if (whitePressureQ16_[whiteIdx] <= 66u) {
            whitePressureQ16_[whiteIdx] = quantizePressureU16(kDefaultGatePressure);
        }
        if (!wasHeld) {
            onWhiteRisingEdge(whiteIdx);
        }
    } else {
        heldWhiteMask_ &= static_cast<uint16_t>(~bit);
        shiftSwallowedWhiteMask_ &= static_cast<uint16_t>(~bit);
        repressWhiteMask_ &= static_cast<uint16_t>(~bit);
        if (whiteIdx >= kSceneWhiteKeyBase && whiteIdx < kSceneWhiteKeyBase + kNumSnapshots) {
            shiftSceneMask_ &= static_cast<uint8_t>(~(1u << (whiteIdx - kSceneWhiteKeyBase)));
        }
        if (whiteIdx >= kMuteWhiteKeyBase && whiteIdx < kMuteWhiteKeyBase + kNumOscillators) {
            shiftSoloHeldMask_ &= static_cast<uint8_t>(~(1u << (whiteIdx - kMuteWhiteKeyBase)));
        }
        whitePressureQ16_[whiteIdx] = 0u;
        whitePressSeq_[whiteIdx] = 0u;
        if (!anyKeyHeld()) {
            pressCounter_ = 0u;
        }
    }
}

void KeyboardEngine::setWhitePressure(uint8_t whiteIdx, float pressure) noexcept {
    if (whiteIdx >= kNumWhiteKeys) {
        return;
    }
    const float clamped = clampf(pressure, 0.0f, 1.0f);
    const bool wasHeld = isWhiteHeld(whiteIdx);
    const uint16_t qVal = quantizePressureU16(clamped);
    whitePressureQ16_[whiteIdx] = qVal;
    const bool held = (clamped > 0.001f);
    const uint16_t bit = static_cast<uint16_t>(1u << whiteIdx);
    if (held) {
        heldWhiteMask_ |= bit;
        if (!wasHeld) {
            onWhiteRisingEdge(whiteIdx);
        } else if (holdActive_ && !isShiftHeld() && whiteIdx < kMuteWhiteKeyBase &&
                   (shiftSwallowedWhiteMask_ & bit) == 0u) {
            trackLatchedPeak(bit, qVal, latchedWhiteMask_, repressWhiteMask_,
                             latchedWhitePressureQ16_[whiteIdx]);
        }
    } else {
        heldWhiteMask_ &= static_cast<uint16_t>(~bit);
        shiftSwallowedWhiteMask_ &= static_cast<uint16_t>(~bit);
        repressWhiteMask_ &= static_cast<uint16_t>(~bit);
        if (whiteIdx >= kSceneWhiteKeyBase && whiteIdx < kSceneWhiteKeyBase + kNumSnapshots) {
            shiftSceneMask_ &= static_cast<uint8_t>(~(1u << (whiteIdx - kSceneWhiteKeyBase)));
        }
        if (whiteIdx >= kMuteWhiteKeyBase && whiteIdx < kMuteWhiteKeyBase + kNumOscillators) {
            shiftSoloHeldMask_ &= static_cast<uint8_t>(~(1u << (whiteIdx - kMuteWhiteKeyBase)));
        }
        whitePressSeq_[whiteIdx] = 0u;
        if (!anyKeyHeld()) {
            pressCounter_ = 0u;
        }
    }
}

void KeyboardEngine::buildEffectiveInput(EffectiveInputBufs& out) const noexcept {
    out = {};
    out.soloHeld = static_cast<uint8_t>((isShiftHeld() ? shiftSoloHeldMask_ : 0u) |
                                        midiSoloHeldMask_ | ccSoloHeldMask_);

    for (size_t i = 0u; i < kNumTopMacroKeys; ++i) {
        const uint16_t bit = static_cast<uint16_t>(1u << i);
        const bool phys = isBlackHeld(i) && (shiftSwallowedBlackMask_ & bit) == 0u;
        const bool midiLive = (midiBlackMask_ & bit) != 0u;
        const bool lat = holdActive_ && (((latchedBlackMask_ | midiLatBlackMask_) & bit) != 0u);
        const bool loop = (loopBlackMask_ & bit) != 0u;
        if (phys || midiLive || lat || loop) {
            out.blackHeld[i] = true;
            out.blackMask |= bit;
            uint16_t q = phys ? blackPressureQ16_[i] : 0u;
            if (midiLive && midiBlackPressureQ16_[i] > q) {
                q = midiBlackPressureQ16_[i];
            }
            if (lat) {
                if ((latchedBlackMask_ & bit) != 0u && latchedBlackPressureQ16_[i] > q) {
                    q = latchedBlackPressureQ16_[i];
                }
                if ((midiLatBlackMask_ & bit) != 0u && midiLatBlackPressureQ16_[i] > q) {
                    q = midiLatBlackPressureQ16_[i];
                }
            }
            if (loop && loopBlackPressureQ16_[i] > q) {
                q = loopBlackPressureQ16_[i];
            }
            out.blackPress[i] = dequantizePressureU16(q);
            uint16_t liveSeq = phys ? blackPressSeq_[i] : 0u;
            if (midiLive && midiBlackSeq_[i] > liveSeq) {
                liveSeq = midiBlackSeq_[i];
            }
            out.blackSeq[i] =
                (liveSeq > 0u) ? static_cast<uint16_t>(liveSeq + 4u) : (loop ? 2u : 1u);
        }
    }

    for (size_t w = 0u; w < kMuteWhiteKeyBase; ++w) {
        const uint16_t bit = static_cast<uint16_t>(1u << w);
        const bool phys = isWhiteHeld(w) && (shiftSwallowedWhiteMask_ & bit) == 0u;
        const bool midiLive = (midiWhiteMask_ & bit) != 0u;
        const bool lat = holdActive_ && (((latchedWhiteMask_ | midiLatWhiteMask_) & bit) != 0u);
        const bool loop = (loopWhiteMask_ & bit) != 0u;
        if (phys || midiLive || lat || loop) {
            out.whiteHeld[w] = true;
            out.whiteMask |= bit;
            uint16_t q = phys ? whitePressureQ16_[w] : 0u;
            if (midiLive && midiWhitePressureQ16_[w] > q) {
                q = midiWhitePressureQ16_[w];
            }
            if (lat) {
                if ((latchedWhiteMask_ & bit) != 0u && latchedWhitePressureQ16_[w] > q) {
                    q = latchedWhitePressureQ16_[w];
                }
                if ((midiLatWhiteMask_ & bit) != 0u && midiLatWhitePressureQ16_[w] > q) {
                    q = midiLatWhitePressureQ16_[w];
                }
            }
            if (loop && loopWhitePressureQ16_[w] > q) {
                q = loopWhitePressureQ16_[w];
            }
            out.whitePress[w] = dequantizePressureU16(q);
            uint16_t liveSeq = phys ? whitePressSeq_[w] : 0u;
            if (midiLive && midiWhiteSeq_[w] > liveSeq) {
                liveSeq = midiWhiteSeq_[w];
            }
            out.whiteSeq[w] =
                (liveSeq > 0u) ? static_cast<uint16_t>(liveSeq + 4u) : (loop ? 2u : 1u);
        }
    }

    for (uint8_t v = 0u; v < kNumOscillators; ++v) {
        const size_t mIdx = kMuteWhiteKeyBase + v;
        const uint16_t bit = static_cast<uint16_t>(1u << mIdx);
        const uint8_t vBit = static_cast<uint8_t>(1u << v);
        const bool physMute = isWhiteHeld(mIdx) && (shiftSwallowedWhiteMask_ & bit) == 0u;
        const bool midiMute = (midiMuteHeldMask_ & vBit) != 0u;
        const bool ccMute = (ccMuteHeldMask_ & vBit) != 0u;
        if (physMute || midiMute || ccMute) {
            out.muteHeld |= vBit;
            out.whiteHeld[mIdx] = true;
            out.whiteMask |= bit;
            uint16_t mSeq = physMute ? whitePressSeq_[mIdx] : 0u;
            if (midiMute && midiMuteSeq_[v] > mSeq) {
                mSeq = midiMuteSeq_[v];
            }
            out.whiteSeq[mIdx] = (mSeq > 0u) ? static_cast<uint16_t>(mSeq + 4u) : 1u;
        }
        if ((out.soloHeld & vBit) != 0u) {
            uint16_t sSeq =
                ((isShiftHeld() && (shiftSoloHeldMask_ & vBit) != 0u)) ? whitePressSeq_[mIdx] : 0u;
            if (((midiSoloHeldMask_ & vBit) != 0u) && midiSoloSeq_[v] > sSeq) {
                sSeq = midiSoloSeq_[v];
            }
            if (sSeq > 0u) {
                out.whiteSeq[mIdx] = static_cast<uint16_t>(sSeq + 4u);
            }
        }
    }
}

void KeyboardEngine::evaluate(EngineControlState& state, HudState& hud) const noexcept {
    hud.keyboardModel = model_;
    hud.shiftHeld = isPhysicalShiftHeld();
    hud.midiShiftHeld = midiShiftHeld_;
    hud.keyHoldLatched = holdActive_;
    hud.latchedBlackMask =
        holdActive_
            ? static_cast<uint16_t>((latchedBlackMask_ | midiLatBlackMask_) & kAnalogBlackExprMask)
            : 0u;
    hud.latchedWhiteMask =
        holdActive_
            ? static_cast<uint16_t>((latchedWhiteMask_ | midiLatWhiteMask_) & kAnalogWhiteExprMask)
            : 0u;
    hud.loopBlackMask = static_cast<uint8_t>(loopBlackMask_ & 0xFFu);
    hud.loopWhiteMask = loopWhiteMask_ & kAnalogWhiteExprMask;
    hud.keyHoldCount =
        static_cast<uint8_t>(popcount16(hud.latchedBlackMask) + popcount16(hud.latchedWhiteMask));
    hud.heldBlackMask = heldBlackMask_;
    hud.heldWhiteMask = heldWhiteMask_;
    for (size_t i = 0u; i < kNumBlackKeys; ++i) {
        uint16_t q = isBlackHeld(i) ? blackPressureQ16_[i] : 0u;
        if (i < kNumTopMacroKeys) {
            if (((midiBlackMask_ >> i) & 1u) != 0u && midiBlackPressureQ16_[i] > q) {
                q = midiBlackPressureQ16_[i];
            }
            if (((hud.latchedBlackMask >> i) & 1u) != 0u) {
                if (latchedBlackPressureQ16_[i] > q) {
                    q = latchedBlackPressureQ16_[i];
                }
                if (midiLatBlackPressureQ16_[i] > q) {
                    q = midiLatBlackPressureQ16_[i];
                }
            }
            if (((hud.loopBlackMask >> i) & 1u) != 0u && loopBlackPressureQ16_[i] > q) {
                q = loopBlackPressureQ16_[i];
            }
        }
        hud.blackPressureQ8[i] = quantizeU16ToU8(q);
    }
    for (size_t i = 0u; i < kNumWhiteKeys; ++i) {
        uint16_t q = isWhiteHeld(i) ? whitePressureQ16_[i] : 0u;
        if (i < kMuteWhiteKeyBase) {
            if (((midiWhiteMask_ >> i) & 1u) != 0u && midiWhitePressureQ16_[i] > q) {
                q = midiWhitePressureQ16_[i];
            }
            if (((hud.latchedWhiteMask >> i) & 1u) != 0u) {
                if (latchedWhitePressureQ16_[i] > q) {
                    q = latchedWhitePressureQ16_[i];
                }
                if (midiLatWhitePressureQ16_[i] > q) {
                    q = midiLatWhitePressureQ16_[i];
                }
            }
            if (((hud.loopWhiteMask >> i) & 1u) != 0u && loopWhitePressureQ16_[i] > q) {
                q = loopWhitePressureQ16_[i];
            }
        }
        hud.whitePressureQ8[i] = quantizeU16ToU8(q);
    }

    state.keyMod = {};
    state.voicePressure = {0.0f, 0.0f, 0.0f, 0.0f};
    hud.modeWipeQ8 = modeWipeQ8();
    hud.scopeFrozen = false;
    hud.activePunch = KeyPunchKind::None;
    hud.activePunchVoice = 0u;
    hud.activePunchValue = 0.0f;

    EffectiveInputBufs eff{};
    buildEffectiveInput(eff);
    const KeyboardInputView view{eff.blackHeld, eff.whiteHeld, eff.blackPress, eff.whitePress,
                                 eff.blackSeq,  eff.whiteSeq,  eff.blackMask,  eff.whiteMask,
                                 eff.muteHeld,  eff.soloHeld,  latch_,         config_};
    keyboardModelOps(model_).evaluate(view, state, hud);

    if (hud.shiftHeld && !hud.saveArmed) {
        // Report strictly SHIFT-layer actions (`KEYBOARD 1-3`, `SCENE 9-12`, or `SOLO 13-16`)
        PunchTracker sp{};
        const bool muteLatch = (config_.muteMode == KeySwitchMode::Latching);
        for (uint8_t s = 0u; s < kNumSnapshots; ++s) {
            if ((shiftSceneMask_ & (1u << s)) != 0u) {
                const size_t wIdx = kSceneWhiteKeyBase + s;
                sp.note(whitePressSeq_[wIdx], KeyPunchKind::SnapshotRecall, s,
                        dequantizePressureU16(whitePressureQ16_[wIdx]));
            }
        }
        for (uint8_t v = 0u; v < kNumOscillators; ++v) {
            if ((shiftSoloHeldMask_ & (1u << v)) != 0u) {
                const size_t mIdx = kMuteWhiteKeyBase + v;
                const bool isChMuted = ((state.keyMod.muteMask >> v) & 1u) != 0u;
                const bool isSoloed = muteLatch ? (latch_.preSoloValid && !isChMuted)
                                                : (((state.keyMod.soloMask >> v) & 1u) != 0u);
                sp.note(whitePressSeq_[mIdx], KeyPunchKind::SpotlightSolo, v,
                        isSoloed ? 1.0f : 0.0f);
            }
        }
        if (shiftModelSeq_ > 0u && shiftModelSeq_ >= sp.latestSeq) {
            hud.shiftFocus = ShiftFocus::Model;
            hud.activePunch = KeyPunchKind::None;
            return;
        }
        if (sp.latestSeq > 0u && hud.shiftFocus == ShiftFocus::Model) {
            hud.shiftFocus = ShiftFocus::Idle;
        }
        sp.commitTo(hud);
        return;
    }

    // Suppress hands-off HOLD-latched punches (`seq == 1`) from `hud.activePunch` so Clean Scope
    // returns to pure waveform when hands lift! Also inspect HOLD / TAP when physically held.
    const uint16_t maxLiveExprSeq = latestActiveLiveSeq();
    if (!anyKeyHeld() && maxLiveExprSeq == 0u) {
        hud.activePunch = KeyPunchKind::None;
        hud.activePunchVoice = 0u;
        hud.activePunchValue = 0.0f;
        return;
    }

    PunchTracker physPunch{};
    if (hud.activePunch != KeyPunchKind::None && maxLiveExprSeq > 0u) {
        physPunch.note(maxLiveExprSeq, hud.activePunch, hud.activePunchVoice, hud.activePunchValue);
    }
    if (hud.selPageOpen && isBlackHeld(kHoldBlackKeyIdx) &&
        (shiftSwallowedBlackMask_ & (1u << kHoldBlackKeyIdx)) == 0u) {
        const float holdVal = holdActive_ ? ((hud.keyHoldCount > 0u) ? 1.0f : 0.5f) : 0.0f;
        physPunch.note(blackPressSeq_[kHoldBlackKeyIdx], KeyPunchKind::KeyHoldSwitch, 0u, holdVal);
    }
    if ((model_ == KeyboardModel::RhythmLab || midiClockSynced_) && isBlackHeld(kTapBlackKeyIdx) &&
        (shiftSwallowedBlackMask_ & (1u << kTapBlackKeyIdx)) == 0u) {
        physPunch.note(blackPressSeq_[kTapBlackKeyIdx], KeyPunchKind::TapTempo, 0u, 1.0f);
    }
    physPunch.commitTo(hud);
}

} // namespace ruido
