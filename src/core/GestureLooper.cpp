#include "core/GestureLooper.h"

#include "core/DspMath.h"
#include "core/EncoderMath.h"
#include "core/GestureQuantizer.h"

namespace ruido {

namespace {

constexpr uint16_t kActivePadThresholdQ16 = 66u; // ~0.1% pressure gate threshold
constexpr float kModelCrossfadeSec = 0.150f;
constexpr float kGainSlewTauSec = 0.028f;
constexpr float kPunchRampSec = 0.045f; // 45 ms per-key punch-in / punch-out feathering

} // namespace

void GestureLooper::rebuildBinRange(size_t binIdx) noexcept {
    if (frameCount_ == 0u || binIdx >= kKeyLoopWaveBins) {
        return;
    }
    const size_t f0 = (binIdx * frameCount_) / kKeyLoopWaveBins;
    size_t f1 = ((binIdx + 1u) * frameCount_) / kKeyLoopWaveBins;
    if (f1 <= f0) {
        f1 = f0 + 1u;
    }
    if (f1 > frameCount_) {
        f1 = frameCount_;
    }
    uint8_t peak = 0u;
    for (size_t f = f0; f < f1; ++f) {
        const uint8_t m = computeKeyLoopPadActivityQ8(frames_[f]);
        if (m > peak) {
            peak = m;
        }
    }
    packKeyLoopWaveNibble(packedWave_, binIdx, keyLoopPeakQ8ToNibble(peak));
}

void GestureLooper::rebuildFullLoopWave() noexcept {
    packedWave_.fill(0u);
    if (frameCount_ == 0u) {
        activePadMask20_ = 0u;
        quantWave_.fill(0u);
        quantWaveDirty_ = false;
        return;
    }
    activePadMask20_ = computeKeyLoopActivePadMask(frames_, frameCount_);
    for (size_t b = 0u; b < kKeyLoopWaveBins; ++b) {
        rebuildBinRange(b);
    }
    quantWave_ = packedWave_;
    quantWaveDirty_ = (quantStrength01_ > 0.004f);
    if (quantWaveDirty_) {
        rebuildQuantizedWave();
    }
}

void GestureLooper::rebuildQuantizedWave() noexcept {
    quantWave_ = packedWave_;
    quantWaveDirty_ = false;
    if (quantStrength01_ <= 0.004f || frameCount_ == 0u || activePadMask20_ == 0u) {
        return;
    }
    const float minSpan = minWindowSpan01();
    const float s0 = clampf(start01_, 0.0f, 1.0f - minSpan);
    const float e0 = clampf(end01_, s0 + minSpan, 1.0f);
    const float stepFrames =
        computeKeyLoopSixteenthStepFrames(clockSynced_, loopHalfBeats_, lastEffectiveBpm_,
                                          effectiveSpeedMultiplier(), kLoopFps, frameCount_);
    buildQuantizedKeyLoopWave(frames_, frameCount_, activePadMask20_, s0, e0, stepFrames,
                              quantStrength01_, quantWave_);
}

void GestureLooper::clear() noexcept {
    punchWeight_.fill(0.0f);
    outBlackQ16_.fill(0u);
    outWhiteQ16_.fill(0u);
    packedWave_.fill(0u);
    quantWave_.fill(0u);
    activePadMask20_ = 0u;
    frameCount_ = 0u;
    outBlackMask_ = 0u;
    outWhiteMask_ = 0u;
    recSubFrameSec_ = 0.0f;
    recElapsedSec_ = 0.0f;
    recBeats_ = 0.0f;
    loopDurationSec_ = 1.0f;
    sweepPhase01_ = 0.0f;
    start01_ = 0.0f;
    end01_ = 1.0f;
    speedOct_ = 0.0f;
    lastEffectiveBpm_ = 120.0f;
    quantStrength01_ = 0.0f;
    outputGain_ = 0.0f;
    modelFade_ = 1.0f;
    state_ = KeyLoopState::Empty;
    dir_ = KeyLoopDir::Forward;
    clockSynced_ = false;
    bounceBack_ = false;
    quantWaveDirty_ = false;
    loopHalfBeats_ = 0u;
    speedGridIdx_ = 0;
    speedTickAccum_ = 0;
}

bool GestureLooper::clearOutputOverlay() noexcept {
    bool nonZero = (outBlackMask_ != 0u) || (outWhiteMask_ != 0u);
    for (size_t i = 0u; !nonZero && i < kNumBlackPads; ++i) {
        nonZero = (outBlackQ16_[i] != 0u);
    }
    for (size_t i = 0u; !nonZero && i < kNumWhitePads; ++i) {
        nonZero = (outWhiteQ16_[i] != 0u);
    }
    outBlackQ16_.fill(0u);
    outWhiteQ16_.fill(0u);
    outBlackMask_ = 0u;
    outWhiteMask_ = 0u;
    return nonZero;
}

void GestureLooper::beginRecording(bool clockSyncedContext,
                                   const std::array<uint8_t, kNumPads>& initialPadsQ8) noexcept {
    clear();
    state_ = KeyLoopState::Recording;
    clockSynced_ = clockSyncedContext;
    frames_[0] = initialPadsQ8;
    frameCount_ = 1u;
    packKeyLoopWaveNibble(packedWave_, 0u,
                          keyLoopPeakQ8ToNibble(computeKeyLoopPadActivityQ8(initialPadsQ8)));
}

void GestureLooper::applySeamCrossfade() noexcept {
    if (frameCount_ < 24u) {
        return;
    }
    size_t tailLen = frameCount_ / 6u;
    if (tailLen > 5u) {
        tailLen = 5u;
    }
    if (tailLen == 0u) {
        return;
    }
    const auto& head = frames_[0];
    const auto& last = frames_[frameCount_ - 1u];
    const float invDenom = 1.0f / static_cast<float>(tailLen + 1u);
    for (size_t s = 0u; s < tailLen; ++s) {
        const size_t fIdx = frameCount_ - tailLen + s;
        const float blend = static_cast<float>(s + 1u) * invDenom;
        for (size_t k = 0u; k < kNumPads; ++k) {
            if (last[k] <= 2u || head[k] <= 2u) {
                continue;
            }
            const float a = static_cast<float>(frames_[fIdx][k]);
            const float b = static_cast<float>(head[k]);
            const float m = clampf(a + (b - a) * blend, 0.0f, 255.0f);
            frames_[fIdx][k] = static_cast<uint8_t>(m + 0.5f);
        }
    }
}

bool GestureLooper::finishOrDiscardRecording() noexcept {
    if (state_ != KeyLoopState::Recording) {
        return isKeyLoopLoaded(state_);
    }
    if (frameCount_ < kMinFrames) {
        clear();
        return false;
    }
    applySeamCrossfade();
    loopDurationSec_ = static_cast<float>(frameCount_) * kFrameDtSec;
    loopHalfBeats_ = clockSynced_ ? quantizeRecordedHalfBeats(recBeats_) : 0u;
    rebuildFullLoopWave();
    state_ = KeyLoopState::Playing;
    sweepPhase01_ = 0.0f;
    bounceBack_ = false;
    outputGain_ = 1.0f;
    modelFade_ = 1.0f;
    return true;
}

void GestureLooper::advanceTransportOnRecTap() noexcept {
    if (state_ == KeyLoopState::Playing) {
        punchWeight_.fill(0.0f);
        state_ = KeyLoopState::Overdub;
    } else if (state_ == KeyLoopState::Overdub) {
        exitOverdubToPlay();
    }
}

void GestureLooper::exitOverdubToPlay() noexcept {
    if (state_ == KeyLoopState::Overdub) {
        punchWeight_.fill(0.0f);
        rebuildFullLoopWave();
        state_ = KeyLoopState::Playing;
    }
}

bool GestureLooper::togglePauseOnShiftRec(bool& outNowPlaying) noexcept {
    outNowPlaying = false;
    if (state_ == KeyLoopState::Empty) {
        return false;
    }
    if (state_ == KeyLoopState::Paused) {
        state_ = KeyLoopState::Playing;
        sweepPhase01_ = 0.0f;
        bounceBack_ = false;
        outNowPlaying = true;
        return true;
    }
    if (state_ == KeyLoopState::Recording) {
        if (finishOrDiscardRecording()) {
            state_ = KeyLoopState::Paused;
            outputGain_ = 0.0f;
        }
        return true;
    }
    if (state_ == KeyLoopState::Overdub) {
        punchWeight_.fill(0.0f);
        rebuildFullLoopWave();
    }
    state_ = KeyLoopState::Paused;
    return true;
}

float GestureLooper::minWindowSpan01() const noexcept {
    if (frameCount_ <= 2u || loopDurationSec_ <= kMinWindowSec) {
        return 1.0f;
    }
    const float minFrameSpan = 1.5f / static_cast<float>(frameCount_);
    const float minSecSpan = kMinWindowSec / loopDurationSec_;
    const float span = (minSecSpan > minFrameSpan) ? minSecSpan : minFrameSpan;
    return clampf(span, 0.001f, 1.0f);
}

float GestureLooper::adjustWindowPoint01(float current01, int32_t ticks,
                                         KnobRate rate) const noexcept {
    if (rate != KnobRate::Fine) {
        return adjustLinear01(current01, ticks, rate, 0.0f, 1.0f);
    }
    const float dur = (loopDurationSec_ > 0.25f) ? loopDurationSec_ : 0.25f;
    const float fineByTime = 0.0025f / dur; // <= 10 ms (0.01s) per 4-tick detent on long takes
    const float stepFrac = (fineByTime < 0.00090f) ? fineByTime : 0.00090f;
    return clampf(current01 + static_cast<float>(ticks) * stepFrac, 0.0f, 1.0f);
}

bool GestureLooper::stepDirection(int32_t ticks, KnobRate rate, int8_t& accum) noexcept {
    if (!isLoaded()) {
        return false;
    }
    constexpr int32_t kMaxDir = static_cast<int32_t>(KeyLoopDir::Count) - 1;
    const int32_t cur = static_cast<int32_t>(dir_);
    const int32_t next = stepClampedDetent(cur, kMaxDir, ticks, rate, accum);
    if (next == cur) {
        return false;
    }
    // Preserve exact instantaneous take position so changing direction mid-flight never jumps!
    const float curTake01 = currentTakePhase01();
    const float minSpan = minWindowSpan01();
    const float s0 = clampf(start01_, 0.0f, 1.0f - minSpan);
    const float e0 = clampf(end01_, s0 + minSpan, 1.0f);
    const float span = (e0 > s0) ? (e0 - s0) : 1.0e-4f;
    const float rel = clampf((curTake01 - s0) / span, 0.0f, 0.9999f);
    const auto nextDir = static_cast<KeyLoopDir>(next);
    dir_ = nextDir;
    if (nextDir == KeyLoopDir::Forward) {
        sweepPhase01_ = rel;
        bounceBack_ = false;
    } else if (nextDir == KeyLoopDir::Reverse) {
        sweepPhase01_ = clampf(1.0f - rel, 0.0f, 0.9999f);
        bounceBack_ = false;
    } else {
        bounceBack_ = false;
        sweepPhase01_ = rel;
    }
    return true;
}

bool GestureLooper::adjustKnob(uint8_t knobIdx, int32_t ticks, KnobRate rate) noexcept {
    if (!isLoaded() || ticks == 0) {
        return false;
    }
    const float minSpan = minWindowSpan01();
    switch (knobIdx & 3u) {
    case 0u: { // START (0.00s .. end - 30 ms)
        const float maxStart = clampf(end01_ - minSpan, 0.0f, 1.0f - minSpan);
        const float next = clampf(adjustWindowPoint01(start01_, ticks, rate), 0.0f, maxStart);
        if (absf(next - start01_) <= 1.0e-5f) {
            return false;
        }
        start01_ = next;
        quantWaveDirty_ = true;
        return true;
    }
    case 1u: { // SPEED
        if (clockSynced_) {
            const int32_t curGrid = static_cast<int32_t>(speedGridIdx_) + 2; // 0..4
            const int32_t nextGrid = stepClampedDetent(curGrid, 4, ticks, rate, speedTickAccum_);
            const auto nextIdx = static_cast<int8_t>(nextGrid - 2);
            if (nextIdx == speedGridIdx_) {
                return false;
            }
            speedGridIdx_ = nextIdx;
            speedOct_ = static_cast<float>(speedGridIdx_);
            quantWaveDirty_ = true;
            return true;
        }
        const float prevNorm = 0.25f * (speedOct_ + 2.0f); // [-2..+2] -> [0..1]
        float nextOct = 4.0f * adjustLinear01(prevNorm, ticks, rate, 0.0f, 1.0f) - 2.0f;
        if (rate != KnobRate::Fine &&
            ((speedOct_ < 0.0f && nextOct > 0.0f) || (speedOct_ > 0.0f && nextOct < 0.0f))) {
            nextOct = 0.0f; // Crisp center detent at 1.0x
        }
        nextOct = clampf(nextOct, -2.0f, 2.0f);
        if (absf(nextOct - speedOct_) <= 1.0e-5f) {
            return false;
        }
        speedOct_ = nextOct;
        quantWaveDirty_ = true;
        return true;
    }
    case 2u: { // QUANTIZE (0% .. 100% smooth timing pull onto 1/16 beat grid)
        const float next = adjustLinear01(quantStrength01_, ticks, rate, 0.0f, 1.0f);
        if (absf(next - quantStrength01_) <= 1.0e-5f) {
            return false;
        }
        quantStrength01_ = next;
        quantWaveDirty_ = true;
        return true;
    }
    case 3u: { // END (start + 30 ms .. take length)
        const float minEnd = clampf(start01_ + minSpan, minSpan, 1.0f);
        const float next = clampf(adjustWindowPoint01(end01_, ticks, rate), minEnd, 1.0f);
        if (absf(next - end01_) <= 1.0e-5f) {
            return false;
        }
        end01_ = next;
        quantWaveDirty_ = true;
        return true;
    }
    }
    return false;
}

float GestureLooper::effectiveSpeedMultiplier() const noexcept {
    if (clockSynced_) {
        return fastExp2(static_cast<float>(speedGridIdx_));
    }
    return fastExp2(clampf(speedOct_, -2.0f, 2.0f));
}

float GestureLooper::currentTakePhase01() const noexcept {
    const float minSpan = minWindowSpan01();
    const float s0 = clampf(start01_, 0.0f, 1.0f - minSpan);
    const float e0 = clampf(end01_, s0 + minSpan, 1.0f);
    const float span = e0 - s0;
    const float u = clampf(sweepPhase01_, 0.0f, 1.0f);
    if (dir_ == KeyLoopDir::Reverse) {
        return clampf(e0 - u * span, s0, e0);
    }
    if (dir_ == KeyLoopDir::Bounce && bounceBack_) {
        return clampf(e0 - u * span, s0, e0);
    }
    return clampf(s0 + u * span, s0, e0);
}

bool GestureLooper::step(float dtSec, bool masterRun, float effectiveBpm,
                         const std::array<uint8_t, kNumPads>& livePadsQ8, uint32_t physTouchMask20,
                         bool& outAutoClosedToPlay, bool& outWrapPulse) noexcept {
    outAutoClosedToPlay = false;
    outWrapPulse = false;
    if (state_ == KeyLoopState::Empty) {
        return clearOutputOverlay();
    }

    const float dt = clampf(dtSec, 0.0f, 0.25f);
    const float bpmClamped = clampf(effectiveBpm, 20.0f, 3000.0f);
    if (absf(bpmClamped - lastEffectiveBpm_) > 0.5f) {
        lastEffectiveBpm_ = bpmClamped;
        quantWaveDirty_ = true;
    }
    if (isLoaded() && quantStrength01_ > 0.004f && quantWaveDirty_) {
        rebuildQuantizedWave();
    }
    if (!masterRun) {
        outputGain_ = 0.0f;
        return clearOutputOverlay();
    }

    if (state_ == KeyLoopState::Recording) {
        if (dt > 0.0f) {
            const float bpm = clampf(effectiveBpm, 20.0f, 3000.0f);
            recElapsedSec_ += dt;
            recBeats_ += dt * (bpm * (1.0f / 60.0f));
            recSubFrameSec_ += dt;
            while (recSubFrameSec_ >= kFrameDtSec && frameCount_ < kMaxFrames) {
                recSubFrameSec_ -= kFrameDtSec;
                const size_t idx = frameCount_++;
                frames_[idx] = livePadsQ8;
                const size_t bin = (idx * kKeyLoopWaveBins) / kMaxFrames;
                const uint8_t curNib = unpackKeyLoopWaveNibble(packedWave_, bin);
                const uint8_t newNib =
                    keyLoopPeakQ8ToNibble(computeKeyLoopPadActivityQ8(livePadsQ8));
                if (newNib > curNib) {
                    packKeyLoopWaveNibble(packedWave_, bin, newNib);
                }
            }
            if (frameCount_ >= kMaxFrames) {
                if (finishOrDiscardRecording()) {
                    outAutoClosedToPlay = true;
                    outWrapPulse = true;
                }
            }
        }
        if (state_ == KeyLoopState::Recording) {
            return clearOutputOverlay();
        }
    }

    if (frameCount_ == 0u) {
        return clearOutputOverlay();
    }

    const bool running = (state_ == KeyLoopState::Playing || state_ == KeyLoopState::Overdub);
    const float tgtGain = running ? 1.0f : 0.0f;
    if (dt > 0.0f) {
        outputGain_ += (tgtGain - outputGain_) * (1.0f - fastExp(-dt * (1.0f / kGainSlewTauSec)));
        if (absf(tgtGain - outputGain_) < 1.0e-3f) {
            outputGain_ = tgtGain;
        }
        if (modelFade_ < 1.0f) {
            modelFade_ = clampf(modelFade_ + dt * (1.0f / kModelCrossfadeSec), 0.0f, 1.0f);
        }
    }

    const float minSpan = minWindowSpan01();
    const float s0 = clampf(start01_, 0.0f, 1.0f - minSpan);
    const float e0 = clampf(end01_, s0 + minSpan, 1.0f);
    const float span01 = (e0 > s0) ? (e0 - s0) : 1.0e-4f;
    const float speedMul = effectiveSpeedMultiplier();
    float sweepRatePerSec = 1.0f;
    {
        float oneWaySec = (loopDurationSec_ * span01) / speedMul;
        if (clockSynced_ && loopHalfBeats_ > 0u) {
            const float bpm = clampf(effectiveBpm, 20.0f, 3000.0f);
            float oneWayBeats = (0.5f * static_cast<float>(loopHalfBeats_) * span01) / speedMul;
            if (oneWayBeats < 0.03125f) {
                oneWayBeats = 0.03125f;
            }
            sweepRatePerSec = (bpm * (1.0f / 60.0f)) / oneWayBeats;
        } else {
            if (oneWaySec < 0.015f) {
                oneWaySec = 0.015f;
            }
            sweepRatePerSec = 1.0f / oneWaySec;
        }
    }

    const float prevTake01 = currentTakePhase01();
    if (running && dt > 0.0f) {
        sweepPhase01_ += dt * sweepRatePerSec;
        while (sweepPhase01_ >= 1.0f) {
            sweepPhase01_ -= 1.0f;
            if (dir_ == KeyLoopDir::Bounce) {
                bounceBack_ = !bounceBack_;
            }
            outWrapPulse = true;
        }
    }
    const float curTake01 = currentTakePhase01();

    // Per-key touch punch-in (`KeyLoopState::Overdub`): writes across the exact traversed frame
    // span so fast speeds or >16 ms UI ticks never leave untouched gaps between frames!
    if (state_ == KeyLoopState::Overdub && dt > 0.0f) {
        const float punchStep = clampf(dt * (1.0f / kPunchRampSec), 0.0f, 1.0f);
        bool anyPunching = false;
        for (size_t k = 0u; k < kNumPads; ++k) {
            const float tgtW = (((physTouchMask20 >> k) & 1u) != 0u) ? 1.0f : 0.0f;
            if (tgtW > punchWeight_[k]) {
                punchWeight_[k] = clampf(punchWeight_[k] + punchStep, 0.0f, 1.0f);
            } else if (tgtW < punchWeight_[k]) {
                punchWeight_[k] = clampf(punchWeight_[k] - punchStep, 0.0f, 1.0f);
            }
            if (punchWeight_[k] > 0.004f) {
                anyPunching = true;
            }
        }

        if (anyPunching) {
            const auto maxIdx = static_cast<int>(frameCount_) - 1;
            int iA = static_cast<int>(clampf(prevTake01, 0.0f, 0.99999f) *
                                      static_cast<float>(frameCount_));
            int iB = static_cast<int>(clampf(curTake01, 0.0f, 0.99999f) *
                                      static_cast<float>(frameCount_));
            iA = (iA < 0) ? 0 : ((iA > maxIdx) ? maxIdx : iA);
            iB = (iB < 0) ? 0 : ((iB > maxIdx) ? maxIdx : iB);

            const auto punchFrameAt = [&](size_t fIdx) noexcept {
                auto& dstFr = frames_[fIdx];
                for (size_t k = 0u; k < kNumPads; ++k) {
                    const float w = punchWeight_[k];
                    if (w > 0.004f) {
                        const float oldV = static_cast<float>(dstFr[k]);
                        const float liveV = static_cast<float>(livePadsQ8[k]);
                        dstFr[k] = static_cast<uint8_t>(
                            clampf(oldV + (liveV - oldV) * w, 0.0f, 255.0f) + 0.5f);
                        if (dstFr[k] > 2u) {
                            activePadMask20_ |= (1u << k);
                        }
                    }
                }
                const size_t bin = (fIdx * kKeyLoopWaveBins) / frameCount_;
                rebuildBinRange(bin);
            };

            const int diff = (iB >= iA) ? (iB - iA) : (iA - iB);
            if (!outWrapPulse && diff <= 16) {
                const int stepDir = (iB >= iA) ? 1 : -1;
                for (int f = iA;; f += stepDir) {
                    punchFrameAt(static_cast<size_t>(f));
                    if (f == iB) {
                        break;
                    }
                }
            } else {
                punchFrameAt(static_cast<size_t>(iB));
            }
        }
    }

    if (quantStrength01_ > 0.004f && quantWaveDirty_) {
        rebuildQuantizedWave();
    }

    const float effGain = clampf(outputGain_ * modelFade_, 0.0f, 1.0f);
    if (effGain <= 1.0e-4f) {
        return clearOutputOverlay();
    }

    const float fCountF = static_cast<float>(frameCount_);
    const float fPos = clampf(curTake01, 0.0f, 0.999999f) * fCountF;
    const size_t idx0 = static_cast<size_t>(fPos) % frameCount_;
    const size_t idx1 = (idx0 + 1u) % frameCount_;
    const float frac = fPos - static_cast<float>(static_cast<size_t>(fPos));
    const auto& fr0 = frames_[idx0];
    const auto& fr1 = frames_[idx1];
    const bool useQuant = (quantStrength01_ > 0.004f && state_ != KeyLoopState::Overdub);
    const float sFrame = s0 * fCountF;
    const float eFrame = e0 * fCountF;
    const float quantStepFrames =
        useQuant ? computeKeyLoopSixteenthStepFrames(clockSynced_, loopHalfBeats_, bpmClamped,
                                                     speedMul, kLoopFps, frameCount_)
                 : 0.0f;

    // Dynamic ~50 ms seam crossfade when START/END is cropped in Forward or Reverse playback
    float seamBlend = 0.0f;
    size_t seamTargetIdx = 0u;
    if (state_ == KeyLoopState::Playing && !useQuant && dir_ != KeyLoopDir::Bounce &&
        (s0 > 0.005f || e0 < 0.995f)) {
        const float seamWindowU = clampf(0.050f * sweepRatePerSec, 0.02f, 0.16f);
        if (sweepPhase01_ > 1.0f - seamWindowU) {
            seamBlend =
                clampf((sweepPhase01_ - (1.0f - seamWindowU)) / seamWindowU, 0.0f, 1.0f) * 0.85f;
            const float wrapPos01 = (dir_ == KeyLoopDir::Forward) ? s0 : e0;
            seamTargetIdx =
                static_cast<size_t>(clampf(wrapPos01, 0.0f, 0.999999f) * fCountF) % frameCount_;
        }
    }
    const auto& seamFr = frames_[seamTargetIdx];
    const float q16Scale = (65535.0f / 255.0f) * effGain;

    const auto evalPadQ16 = [&](size_t padIdx) noexcept -> uint16_t {
        if (((activePadMask20_ >> padIdx) & 1u) == 0u) {
            return 0u;
        }
        if (useQuant) {
            const float v8 =
                evalStrengthQuantizedPadV8(frames_, frameCount_, padIdx, sFrame, eFrame, fPos,
                                           quantStepFrames, quantStrength01_);
            return static_cast<uint16_t>(clampf(v8 * q16Scale, 0.0f, 65535.0f) + 0.5f);
        }
        return evalInterpolatedPadQ16(fr0[padIdx], fr1[padIdx], seamFr[padIdx], frac, seamBlend,
                                      q16Scale);
    };

    bool changed = false;
    uint16_t bMask = 0u;
    for (size_t k = 0u; k < kNumBlackPads; ++k) {
        const uint16_t q16 = evalPadQ16(k);
        if (q16 > kActivePadThresholdQ16) {
            bMask |= static_cast<uint16_t>(1u << k);
        }
        if (outBlackQ16_[k] != q16) {
            outBlackQ16_[k] = q16;
            changed = true;
        }
    }

    uint16_t wMask = 0u;
    for (size_t w = 0u; w < kNumWhitePads; ++w) {
        const uint16_t q16 = evalPadQ16(kNumBlackPads + w);
        if (q16 > kActivePadThresholdQ16) {
            wMask |= static_cast<uint16_t>(1u << w);
        }
        if (outWhiteQ16_[w] != q16) {
            outWhiteQ16_[w] = q16;
            changed = true;
        }
    }

    if (outBlackMask_ != bMask || outWhiteMask_ != wMask) {
        outBlackMask_ = bMask;
        outWhiteMask_ = wMask;
        changed = true;
    }
    return changed;
}

void GestureLooper::syncHud(HudState& hud) const noexcept {
    hud.keyLoopState = state_;
    hud.keyLoopDir = dir_;
    hud.keyLoopClockSynced = clockSynced_;
    hud.keyLoopQuantPct =
        static_cast<uint8_t>(clampf(quantStrength01_ * 100.0f + 0.5f, 0.0f, 100.0f));
    hud.keyLoopWavePacked = (quantStrength01_ > 0.004f && state_ != KeyLoopState::Recording &&
                             state_ != KeyLoopState::Overdub)
                                ? quantWave_
                                : packedWave_;
    const float oct = clockSynced_ ? static_cast<float>(speedGridIdx_) : speedOct_;
    hud.keyLoopSpeedU8 = static_cast<uint8_t>(clampf((oct + 2.0f) * 60.0f + 0.5f, 0.0f, 240.0f));

    if (state_ == KeyLoopState::Empty) {
        hud.keyLoopPhaseQ8 = 0u;
        hud.keyLoopHalfBeats = 0u;
        hud.keyLoopCycleMs = 0u;
        hud.keyLoopTakeMs = 0u;
        hud.keyLoopStartMs = 0u;
        hud.keyLoopEndMs = 0u;
        return;
    }
    if (state_ == KeyLoopState::Recording) {
        const float prog01 = clampf(
            static_cast<float>(frameCount_) * (1.0f / static_cast<float>(kMaxFrames)), 0.0f, 1.0f);
        hud.keyLoopPhaseQ8 = static_cast<uint8_t>(prog01 * 255.0f + 0.5f);
        const float sec = static_cast<float>(frameCount_) * kFrameDtSec;
        const auto recMs = static_cast<uint16_t>(clampf(sec * 1000.0f + 0.5f, 0.0f, 20000.0f));
        hud.keyLoopTakeMs = recMs;
        hud.keyLoopStartMs = 0u;
        hud.keyLoopEndMs = recMs;
        hud.keyLoopCycleMs = recMs;
        hud.keyLoopHalfBeats = clockSynced_ ? quantizeRecordedHalfBeats(recBeats_) : 0u;
        return;
    }

    const float minSpan = minWindowSpan01();
    const float s0 = clampf(start01_, 0.0f, 1.0f - minSpan);
    const float e0 = clampf(end01_, s0 + minSpan, 1.0f);
    const float span01 = (e0 > s0) ? (e0 - s0) : 1.0e-4f;
    const float speedMul = effectiveSpeedMultiplier();

    const auto takeMs =
        static_cast<uint16_t>(clampf(loopDurationSec_ * 1000.0f + 0.5f, 1.0f, 20000.0f));
    const auto startMs = static_cast<uint16_t>(
        clampf(s0 * loopDurationSec_ * 1000.0f + 0.5f, 0.0f, static_cast<float>(takeMs)));
    uint16_t endMs = static_cast<uint16_t>(
        clampf(e0 * loopDurationSec_ * 1000.0f + 0.5f, 0.0f, static_cast<float>(takeMs)));
    if (endMs <= startMs && takeMs > 0u) {
        endMs = (startMs < takeMs) ? static_cast<uint16_t>(startMs + 1u) : takeMs;
    }
    hud.keyLoopTakeMs = takeMs;
    hud.keyLoopStartMs = startMs;
    hud.keyLoopEndMs = endMs;

    hud.keyLoopPhaseQ8 =
        static_cast<uint8_t>(clampf(currentTakePhase01(), 0.0f, 1.0f) * 255.0f + 0.5f);

    hud.keyLoopHalfBeats =
        clockSynced_ ? encodeEffectiveLoopHalfBeats(loopHalfBeats_, span01, speedMul) : 0u;
    float effCycleSec = (loopDurationSec_ * span01) / speedMul;
    if (clockSynced_ && loopHalfBeats_ > 0u) {
        const float oneWayBeats = (0.5f * static_cast<float>(loopHalfBeats_) * span01) / speedMul;
        effCycleSec = oneWayBeats * (60.0f / clampf(lastEffectiveBpm_, 20.0f, 3000.0f));
    }
    hud.keyLoopCycleMs =
        static_cast<uint32_t>(clampf(effCycleSec, 0.015f, 200.0f) * 1000.0f + 0.5f);
}

} // namespace ruido
