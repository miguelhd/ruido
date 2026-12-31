#include "core/DspMath.h"
#include "core/FilterModMath.h"
#include "core/KeyboardModel.h"
#include "core/LfoMath.h"
#include "core/VoiceCircuit.h"

namespace ruido {

namespace {

inline size_t findNearestJustRatioIdx(float logTarget) noexcept {
    const float clampedLog = clampf(logTarget, -2.3219281f, 2.1699250f);
    size_t bestIdx = 8u; // 1/1 default
    float bestDist = 99.0f;
    for (size_t i = 0u; i < kNumJustRatios; ++i) {
        const float d = absf(clampedLog - kJustRatioTable[i].log2Ratio);
        if (d < bestDist) {
            bestDist = d;
            bestIdx = i;
        }
    }
    return bestIdx;
}

inline float evalSubDropOctaves(float p) noexcept {
    const float x = clampf(p, 0.0f, 1.0f);
    if (x <= 0.001f) {
        return 0.0f;
    }
    const float t = 2.0f * x - 1.0f;
    return -1.0f - 0.65f * t - 0.35f * t * t * t;
}

inline float evalOctaveRise(float p) noexcept {
    return -evalSubDropOctaves(p);
}

void applyFilterCurtainShow(float p, bool lowPass, LedState& outLeds) noexcept {
    const float wCrest = (lowPass ? (1.0f - p) : p) * 11.0f;
    for (size_t i = 0u; i < kMuteWhiteKeyBase; ++i) {
        const float fi = static_cast<float>(i);
        const float crest = clampf(1.0f - absf(fi - wCrest) * 0.55f, 0.0f, 1.0f);
        const float pass = (lowPass ? (fi <= wCrest) : (fi >= wCrest)) ? 0.34f : 0.02f;
        outLeds.whiteKeyLeds[i] = clampf(pass + 0.66f * crest, 0.0f, 1.0f);
    }

    const float bCrest = (lowPass ? (1.0f - p) : p) * 7.0f;
    for (size_t k = 0u; k < kNumTopMacroKeys; ++k) {
        const float fk = static_cast<float>(k);
        const float crest = clampf(1.0f - absf(fk - bCrest) * 0.65f, 0.0f, 1.0f);
        const float pass = (lowPass ? (fk <= bCrest) : (fk >= bCrest)) ? 0.28f : 0.02f;
        outLeds.blackKeyLeds[k] = clampf(pass + 0.72f * crest, 0.0f, 1.0f);
    }

    const float pCrest = (lowPass ? (1.0f - p) : p) * 7.0f;
    for (size_t slot = 0u; slot < 8u; ++slot) {
        const float fs = static_cast<float>(slot);
        const float crest = clampf(1.0f - absf(fs - pCrest) * 0.75f, 0.0f, 1.0f);
        const float pass = (lowPass ? (fs <= pCrest) : (fs >= pCrest)) ? 0.30f : 0.0f;
        const float lvl = clampf(pass + 0.70f * crest, 0.0f, 1.0f);
        if (slot == 0u) {
            setPanelBtnLed(outLeds, ButtonId::OctMinus, lvl);
        } else if (slot == 1u) {
            setPanelBtnLed(outLeds, ButtonId::OctPlus, lvl);
        } else {
            const size_t c = slot - 2u;
            setPanelBtnLed(outLeds, kPanelGridTop[c], lvl);
            if (c < 4u) {
                setPanelBtnLed(outLeds, kPanelGridBot[c], lvl * 0.85f);
            }
        }
    }
}

void applySpaceFocusShow(float p, bool spreadWings, LedState& outLeds) noexcept {
    const float blend = clampf(0.35f + 0.65f * p, 0.0f, 1.0f);
    for (size_t i = 0u; i < kMuteWhiteKeyBase; ++i) {
        const bool lit = spreadWings ? (i <= 2u || i >= 9u) : (i >= 4u && i <= 7u);
        const float tgt = lit ? 0.98f : 0.02f;
        outLeds.whiteKeyLeds[i] += (tgt - outLeds.whiteKeyLeds[i]) * blend;
    }
    for (size_t k = 0u; k < kNumTopMacroKeys; ++k) {
        const bool lit = spreadWings ? (k <= 1u || k >= 6u) : (k == 3u || k == 4u);
        const float tgt = lit ? 0.95f : 0.03f;
        outLeds.blackKeyLeds[k] += (tgt - outLeds.blackKeyLeds[k]) * blend;
    }
    scalePanelGrid(outLeds, 0.06f * (1.0f - p) + 0.02f);
    const float glow = 0.45f + 0.55f * p;
    if (spreadWings) {
        maxPanelBtnLed(outLeds, ButtonId::OctMinus, glow);
        maxPanelBtnLed(outLeds, ButtonId::OctPlus, glow);
        maxPanelBtnLed(outLeds, ButtonId::Fx, glow);
        maxPanelBtnLed(outLeds, ButtonId::Home, glow);
        maxPanelBtnLed(outLeds, ButtonId::Edit, glow);
        maxPanelBtnLed(outLeds, ButtonId::GloRight, glow);
    } else {
        maxPanelBtnLed(outLeds, ButtonId::Env, glow);
        maxPanelBtnLed(outLeds, ButtonId::Lfo, glow);
        maxPanelBtnLed(outLeds, ButtonId::Arp, glow);
        maxPanelBtnLed(outLeds, ButtonId::Seq, glow);
    }
}

} // namespace

void evaluateLiveMixerModel(const KeyboardInputView& in, EngineControlState& state,
                            HudState& hud) noexcept {
    KeyboardModState mod{};
    PunchTracker punch{};

    // 1. Right-hand Console MUTE 1-4 (Keys 13-16) & SHIFT + SOLO 1-4
    evaluateConsoleSoloMute(in, mod, punch);

    // 2. OP1: DRIVE -> progressive 4.5x MS-20 overdrive + starved-rail sync
    if (in.blackHeld[static_cast<size_t>(BlackKeyId::Op1)]) {
        constexpr size_t kIdx = static_cast<size_t>(BlackKeyId::Op1);
        mod.overloadSurge = in.blackPressure[kIdx];
        punch.note(in.blackPressSeq[kIdx], KeyPunchKind::OverloadSurge, 0u, mod.overloadSurge);
    }

    // 3. OP2: SUB OCTAVE (continuous 0.0 -> -2.0 Oct dive)
    if (in.blackHeld[static_cast<size_t>(BlackKeyId::Op2)]) {
        constexpr size_t kIdx = static_cast<size_t>(BlackKeyId::Op2);
        const float oct = evalSubDropOctaves(in.blackPressure[kIdx]);
        const float mul = fastExp2(oct);
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            mod.voicePitchMul[v] *= mul;
        }
        punch.note(in.blackPressSeq[kIdx], KeyPunchKind::SubDrop, 0u, oct);
    }

    // 4. OP3: RATIO LOCK (Just-Intonation interval snap + drift damping)
    if (in.blackHeld[static_cast<size_t>(BlackKeyId::Op3)]) {
        constexpr size_t kIdx = static_cast<size_t>(BlackKeyId::Op3);
        const float p = clampf(in.blackPressure[kIdx], 0.0f, 1.0f);
        const float lockAmt = p * (1.25f - 0.25f * p);
        mod.ratioLockAmount = lockAmt;
        const float anchorHz =
            clampf(state.voices[0].frequencyHz, kAudioFreqMinHz, kAudioFreqMaxHz);
        size_t repRatioIdx = 12u;
        for (size_t v = 1u; v < kNumOscillators; ++v) {
            const float vHz = clampf(state.voices[v].frequencyHz, kAudioFreqMinHz, kAudioFreqMaxHz);
            const size_t rIdx = findNearestJustRatioIdx(fastLog2(vHz / anchorHz));
            if (v == 1u) {
                repRatioIdx = rIdx;
            }
            const float targetHz = anchorHz * kJustRatioTable[rIdx].ratio;
            const float logDelta = fastLog2(targetHz / vHz);
            mod.voicePitchMul[v] *= fastExp2(lockAmt * logDelta);
        }
        punch.note(in.blackPressSeq[kIdx], KeyPunchKind::RatioMagnet,
                   static_cast<uint8_t>(repRatioIdx), p);
    }

    // 5. OP4: LOW PASS sweep (28 kHz -> 31 Hz) & OP5: HIGH PASS sweep (20 Hz -> 3.2 kHz)
    if (in.blackHeld[static_cast<size_t>(BlackKeyId::Op4)]) {
        constexpr size_t kIdx = static_cast<size_t>(BlackKeyId::Op4);
        const float p = clampf(in.blackPressure[kIdx], 0.0f, 1.0f);
        mod.dubLpfDrop = p;
        const float cutoffHz = 28000.0f * fastExp2(-9.8f * p);
        punch.note(in.blackPressSeq[kIdx], KeyPunchKind::DubLpfDrop, 0u, cutoffHz);
    }
    if (in.blackHeld[static_cast<size_t>(BlackKeyId::Op5)]) {
        constexpr size_t kIdx = static_cast<size_t>(BlackKeyId::Op5);
        const float p = clampf(in.blackPressure[kIdx], 0.0f, 1.0f);
        mod.masterHpfSweep = p;
        const float cutoffHz = evalMasterHpfFloorHz(p);
        punch.note(in.blackPressSeq[kIdx], KeyPunchKind::HighPass, 0u, cutoffHz);
    }

    // 6. SPACE Cluster (`OP6 = UNISON`, `PIT = DETUNE`, `GLO = SPREAD`):
    constexpr size_t kUniIdx = static_cast<size_t>(BlackKeyId::Op6);
    constexpr size_t kDetIdx = static_cast<size_t>(BlackKeyId::Pit);
    constexpr size_t kSprIdx = static_cast<size_t>(BlackKeyId::Glo);
    if (in.blackHeld[kUniIdx]) {
        const float p = clampf(in.blackPressure[kUniIdx], 0.0f, 1.0f);
        const float u = p * (1.25f - 0.25f * p);
        const float logAnchor =
            fastLog2(clampf(state.voices[0].frequencyHz, kAudioFreqMinHz, kAudioFreqMaxHz));
        constexpr std::array<float, 4> kUnisonOct = {0.0f, -0.0015f, 0.0016f, -0.0026f};
        for (size_t v = 1u; v < kNumOscillators; ++v) {
            const float logV =
                fastLog2(clampf(state.voices[v].frequencyHz, kAudioFreqMinHz, kAudioFreqMaxHz));
            const float logDelta = (logAnchor - logV) + kUnisonOct[v];
            mod.voicePitchMul[v] *= fastExp2(u * logDelta);
        }
        if (0.75f * u > mod.ratioLockAmount) {
            mod.ratioLockAmount = 0.75f * u;
        }
        mod.spatialFocus = -p;
        punch.note(in.blackPressSeq[kUniIdx], KeyPunchKind::MonoFocus, 0u, p);
    }
    if (in.blackHeld[kDetIdx]) {
        const float p = clampf(in.blackPressure[kDetIdx], 0.0f, 1.0f);
        const float d = p * (0.70f + 0.30f * p);
        constexpr std::array<float, 4> kChorusOct = {-0.052f, 0.056f, -0.102f, 0.112f};
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            mod.voicePitchMul[v] *= fastExp2(kChorusOct[v] * d);
        }
        punch.note(in.blackPressSeq[kDetIdx], KeyPunchKind::DetuneChorus, 0u, p);
    }
    if (in.blackHeld[kSprIdx]) {
        const float p = clampf(in.blackPressure[kSprIdx], 0.0f, 1.0f);
        const float s = p * (0.75f + 0.25f * p);
        constexpr std::array<float, 4> kSwarmPw = {-0.22f, 0.20f, -0.32f, 0.30f};
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            mod.voicePwDelta[v] += kSwarmPw[v] * s;
        }
        mod.spatialFocus = clampf(mod.spatialFocus + p, -1.0f, 1.0f);
        punch.note(in.blackPressSeq[kSprIdx], KeyPunchKind::PolySpread, 0u, p);
    }

    // 7. Bottom 3x4 Expressive Oscillator Banks (`FILTER 1-4` | `OCTAVE 5-8` | `DUTY 9-12`)
    std::array<float, kNumOscillators> voiceFormant{0.0f, 0.0f, 0.0f, 0.0f};
    for (uint8_t v = 0u; v < kNumOscillators; ++v) {
        if (in.whiteHeld[kBankAWhiteKeyBase + v]) {
            const float p = in.whitePressure[kBankAWhiteKeyBase + v];
            voiceFormant[v] = p;
            punch.note(in.whitePressSeq[kBankAWhiteKeyBase + v], KeyPunchKind::VoiceFormant, v, p);
        }
        if (in.whiteHeld[kBankBWhiteKeyBase + v]) {
            const float p = in.whitePressure[kBankBWhiteKeyBase + v];
            const float oct = evalOctaveRise(p);
            mod.voicePitchMul[v] *= fastExp2(oct);
            const float sirenBite = 0.72f * p * p;
            if (sirenBite > voiceFormant[v]) {
                voiceFormant[v] = sirenBite;
            }
            punch.note(in.whitePressSeq[kBankBWhiteKeyBase + v], KeyPunchKind::VoiceSiren, v, oct);
        }
        if (in.whiteHeld[kSceneWhiteKeyBase + v] && !hud.saveArmed) {
            const float p = clampf(in.whitePressure[kSceneWhiteKeyBase + v], 0.0f, 1.0f);
            const float dir = (state.voices[v].pulseWidth <= 0.50f) ? 0.42f : -0.42f;
            mod.voicePwDelta[v] += dir * p;
            punch.note(in.whitePressSeq[kSceneWhiteKeyBase + v], KeyPunchKind::VoiceDuty, v, p);
        }
        state.voicePressure[v] = voiceFormant[v];
    }

    punch.commitTo(hud);
    state.keyMod = mod;
}

void choreographLiveMixerLeds(const KeyboardInputView& in, float animPhase,
                              const EngineControlState& state, const HudState& hud,
                              uint8_t stutMask, float rhythmPhase01, LedState& outLeds) noexcept {
    (void)stutMask;
    (void)rhythmPhase01;

    // LIFO top-row show selection across OP1..GLO (indices 0..7): matches HUD header 1-to-1
    // when chording multiple global bends, while keeping every physically held key at 100%.
    int topBlackShow = -1;
    uint32_t topBlackSeq = 0u;
    for (size_t k = 0u; k < kNumTopMacroKeys; ++k) {
        if (in.blackHeld[k] && (topBlackShow < 0 || in.blackPressSeq[k] >= topBlackSeq)) {
            topBlackShow = static_cast<int>(k);
            topBlackSeq = in.blackPressSeq[k];
        }
    }

    // 1. OP1 DRIVE: Dual-edge inward plasma surge across keys & 2x6 panel VU + red REC beacon
    if (topBlackShow == static_cast<int>(BlackKeyId::Op1)) {
        const float p = clampf(in.blackPressure[static_cast<size_t>(BlackKeyId::Op1)], 0.0f, 1.0f);
        const float reach = p * 8.4f;
        const float reachB = p * 4.5f;
        const float shimmer =
            (p > 0.55f) ? (0.80f + 0.20f * evalAnalogSine(wrapLfoPhase01(animPhase * 13.0f)))
                        : 1.0f;
        for (size_t i = 0u; i < kMuteWhiteKeyBase; ++i) {
            const float edgeDist = (i < 6u) ? static_cast<float>(i) : static_cast<float>(11u - i);
            const float fill = clampf(reach - edgeDist, 0.0f, 1.0f);
            const float flood = fill * (0.45f + 0.55f * p) * shimmer;
            outLeds.whiteKeyLeds[i] = clampf(0.04f + flood, 0.02f, 1.0f);
        }
        for (size_t k = 0u; k < kNumTopMacroKeys; ++k) {
            const float edgeDist = (k < 4u) ? static_cast<float>(k) : static_cast<float>(7u - k);
            const float fill = clampf(reachB - edgeDist, 0.0f, 1.0f);
            outLeds.blackKeyLeds[k] =
                clampf(0.04f + fill * (0.42f + 0.58f * p) * shimmer, 0.02f, 1.0f);
        }
        scalePanelGrid(outLeds, 0.14f);
        maxPanelBtnLed(outLeds, ButtonId::OctMinus, p * shimmer);
        maxPanelBtnLed(outLeds, ButtonId::OctPlus,
                       clampf((p - 0.15f) * 1.2f, 0.0f, 1.0f) * shimmer);
        for (size_t c = 0u; c < 6u; ++c) {
            const float bar = clampf(p * 6.4f - static_cast<float>(c), 0.0f, 1.0f) * shimmer;
            maxPanelBtnLed(outLeds, kPanelGridTop[c], bar);
            if (c < 4u) {
                maxPanelBtnLed(outLeds, kPanelGridBot[c], bar * 0.88f);
            }
        }
        if (p > 0.45f) {
            maxPanelBtnLed(outLeds, ButtonId::Rec,
                           clampf((p - 0.45f) * (1.0f / 0.55f), 0.0f, 1.0f) * shimmer);
        }
    }

    // 2. OP2 SUB OCTAVE: Deep 2 Hz sub-bass gravity throb across lower row & OCT-
    if (topBlackShow == static_cast<int>(BlackKeyId::Op2)) {
        const float p = clampf(in.blackPressure[static_cast<size_t>(BlackKeyId::Op2)], 0.0f, 1.0f);
        const float subWave = 0.5f * (1.0f + evalAnalogSine(wrapLfoPhase01(animPhase * 2.0f)));
        for (size_t i = 0u; i < kMuteWhiteKeyBase; ++i) {
            outLeds.whiteKeyLeds[i] =
                clampf(0.05f + (0.30f + 0.65f * p) * (0.20f + 0.80f * subWave), 0.02f, 1.0f);
        }
        const float topDrop = 0.05f + 0.14f * (1.0f - p);
        for (size_t k = 0u; k < kNumTopMacroKeys; ++k) {
            outLeds.blackKeyLeds[k] = topDrop;
        }
        scalePanelGrid(outLeds, 0.12f);
        setPanelBtnLed(outLeds, ButtonId::OctMinus, 0.55f + 0.45f * p);
        setPanelBtnLed(outLeds, ButtonId::OctPlus, 0.0f);
        for (size_t c = 0u; c < 4u; ++c) {
            maxPanelBtnLed(outLeds, kPanelGridBot[c], 0.12f + (0.28f + 0.60f * p) * subWave);
        }
    }

    // 3. OP3 RATIO LOCK: Beating columns converging smoothly into harmonic lock as p -> 1
    if (topBlackShow == static_cast<int>(BlackKeyId::Op3)) {
        const float p = clampf(in.blackPressure[static_cast<size_t>(BlackKeyId::Op3)], 0.0f, 1.0f);
        const float waveA = 0.5f * (1.0f + evalAnalogSine(wrapLfoPhase01(animPhase * 4.5f)));
        const float waveB = 1.0f - waveA;
        for (size_t b = 0u; b < 3u; ++b) {
            outLeds.whiteKeyLeds[b * 4u] = clampf(0.55f + 0.45f * p, 0.0f, 1.0f);
            for (size_t v = 1u; v < 4u; ++v) {
                const float beat = ((v & 1u) == 0u) ? waveA : waveB;
                const float lockWave = (1.0f - p) * beat + p;
                outLeds.whiteKeyLeds[b * 4u + v] =
                    clampf(0.04f + (0.32f + 0.64f * p) * lockWave, 0.02f, 1.0f);
            }
        }
        for (size_t k = 0u; k < kNumTopMacroKeys; ++k) {
            const float beat = ((k & 1u) == 0u) ? waveA : waveB;
            const float lockWave = (1.0f - p) * beat + p;
            outLeds.blackKeyLeds[k] = clampf(0.05f + (0.28f + 0.55f * p) * lockWave, 0.02f, 1.0f);
        }
        scalePanelGrid(outLeds, 0.12f);
        maxPanelBtnLed(outLeds, ButtonId::OctMinus, 0.35f + 0.55f * p);
        maxPanelBtnLed(outLeds, ButtonId::OctPlus, 0.35f + 0.55f * p);
        for (size_t c = 0u; c < 6u; ++c) {
            const float beat = ((c & 1u) == 0u) ? waveA : waveB;
            const float colGlow = clampf(0.06f + ((1.0f - p) * (0.25f + 0.60f * beat) + 0.85f * p) *
                                                     (0.35f + 0.65f * p),
                                         0.02f, 1.0f);
            maxPanelBtnLed(outLeds, kPanelGridTop[c], colGlow);
            if (c < 4u) {
                maxPanelBtnLed(outLeds, kPanelGridBot[c], colGlow * 0.85f);
            }
        }
    }

    // 4. OP4 LOW PASS (R->L closing curtain) & OP5 HIGH PASS (L->R rising bass-cut curtain)
    if (topBlackShow == static_cast<int>(BlackKeyId::Op4) ||
        topBlackShow == static_cast<int>(BlackKeyId::Op5)) {
        const float p = clampf(in.blackPressure[static_cast<size_t>(topBlackShow)], 0.0f, 1.0f);
        applyFilterCurtainShow(p, topBlackShow == static_cast<int>(BlackKeyId::Op4), outLeds);
    }

    // 5. SPACE Cluster (`OP6 = UNISON`, `PIT = DETUNE`, `GLO = SPREAD`)
    if (topBlackShow == static_cast<int>(BlackKeyId::Op6) ||
        topBlackShow == static_cast<int>(BlackKeyId::Glo)) {
        const float p = clampf(in.blackPressure[static_cast<size_t>(topBlackShow)], 0.0f, 1.0f);
        applySpaceFocusShow(p, topBlackShow == static_cast<int>(BlackKeyId::Glo), outLeds);
    }
    if (topBlackShow == static_cast<int>(BlackKeyId::Pit)) {
        const float p = clampf(in.blackPressure[static_cast<size_t>(BlackKeyId::Pit)], 0.0f, 1.0f);
        const float speed = 2.2f + 1.8f * p;
        const float amp = 0.36f + 0.60f * p;
        for (size_t i = 0u; i < kMuteWhiteKeyBase; ++i) {
            const float w =
                0.5f + 0.5f * evalAnalogSine(wrapLfoPhase01(animPhase * speed + i * 0.14f));
            outLeds.whiteKeyLeds[i] = clampf(0.04f + amp * w * w, 0.02f, 1.0f);
        }
        for (size_t k = 0u; k < kNumTopMacroKeys; ++k) {
            const float w =
                0.5f + 0.5f * evalAnalogSine(wrapLfoPhase01(-animPhase * speed + k * 0.19f));
            outLeds.blackKeyLeds[k] = clampf(0.04f + amp * w * w, 0.02f, 1.0f);
        }
        scalePanelGrid(outLeds, 0.08f);
        for (size_t slot = 0u; slot < 8u; ++slot) {
            const float ph = animPhase * speed + static_cast<float>(slot) * 0.16f;
            const float w = 0.5f + 0.5f * evalAnalogSine(wrapLfoPhase01(ph));
            const float lvl = clampf(0.04f + amp * w * w, 0.02f, 1.0f);
            if (slot == 0u) {
                maxPanelBtnLed(outLeds, ButtonId::OctMinus, lvl);
            } else if (slot == 1u) {
                maxPanelBtnLed(outLeds, ButtonId::OctPlus, lvl);
            } else {
                const size_t c = slot - 2u;
                maxPanelBtnLed(outLeds, kPanelGridTop[c], lvl);
                if (c < 4u) {
                    const float wBot = 0.5f + 0.5f * evalAnalogSine(wrapLfoPhase01(ph + 0.25f));
                    maxPanelBtnLed(outLeds, kPanelGridBot[c],
                                   clampf(0.04f + amp * wBot * wBot * 0.90f, 0.02f, 1.0f));
                }
            }
        }
    }

    // 6. Bottom Oscillator Banks (`FILTER 1-4` | `OCTAVE 5-8` | `DUTY 9-12`) across all 42 LEDs
    int botKey = -1;
    uint32_t botSeq = 0u;
    for (size_t k = 0u; k < kMuteWhiteKeyBase; ++k) {
        if (k >= kSceneWhiteKeyBase && k < kSceneWhiteKeyBase + kNumSnapshots && hud.saveArmed) {
            continue;
        }
        if (in.whiteHeld[k] && (botKey < 0 || in.whitePressSeq[k] >= botSeq)) {
            botKey = static_cast<int>(k);
            botSeq = in.whitePressSeq[k];
        }
    }

    if (topBlackShow < 0 && botKey >= 0) {
        const auto wIdx = static_cast<size_t>(botKey);
        const size_t v = wIdx & 3u;
        const float p = clampf(in.whitePressure[wIdx], 0.0f, 1.0f);

        if (wIdx < kBankBWhiteKeyBase) {
            // 6a. FILTER (1-4): Resonant formant sweep radiating L->R across all 3 rows
            const float shimmer =
                (p > 0.55f) ? (0.86f + 0.14f * evalAnalogSine(wrapLfoPhase01(animPhase * 11.0f)))
                            : 1.0f;
            const float crestIdx = static_cast<float>(v) + p * (11.0f - static_cast<float>(v));
            for (size_t i = 0u; i < kMuteWhiteKeyBase; ++i) {
                const float fi = static_cast<float>(i);
                const float crest = clampf(1.0f - absf(fi - crestIdx) * 0.55f, 0.0f, 1.0f);
                const float pass = (fi <= crestIdx) ? 0.20f : 0.02f;
                outLeds.whiteKeyLeds[i] = clampf((pass + 0.80f * crest) * shimmer, 0.02f, 1.0f);
            }
            const float bCrest = p * 7.0f;
            for (size_t k = 0u; k < kNumTopMacroKeys; ++k) {
                const float crest =
                    clampf(1.0f - absf(static_cast<float>(k) - bCrest) * 0.65f, 0.0f, 1.0f);
                outLeds.blackKeyLeds[k] =
                    clampf((0.04f + (0.35f + 0.61f * p) * crest) * shimmer, 0.02f, 1.0f);
            }
            scalePanelGrid(outLeds, 0.12f);
            maxPanelBtnLed(outLeds, ButtonId::Fx, 0.55f + 0.45f * p);
            const float pCrest = p * 5.0f;
            for (size_t c = 0u; c < 6u; ++c) {
                const float crest =
                    clampf(1.0f - absf(static_cast<float>(c) - pCrest) * 0.72f, 0.0f, 1.0f);
                const float lvl =
                    clampf((0.04f + (0.35f + 0.61f * p) * crest) * shimmer, 0.02f, 1.0f);
                maxPanelBtnLed(outLeds, kPanelGridTop[c], lvl);
                if (c < 4u) {
                    maxPanelBtnLed(outLeds, kPanelGridBot[c], lvl * 0.85f);
                }
            }
        } else if (wIdx < kSceneWhiteKeyBase) {
            // 6b. OCTAVE (5-8): Harmonic siren climb comet across keys, black row & panel grid
            const float sirenPhase = wrapLfoPhase01(animPhase * (2.8f + 6.4f * p));
            const float wHead = sirenPhase * 12.0f;
            for (size_t i = 0u; i < kMuteWhiteKeyBase; ++i) {
                float dist = absf(static_cast<float>(i) - wHead);
                if (dist > 6.0f) {
                    dist = 12.0f - dist;
                }
                const float comet = clampf(1.0f - dist * 0.46f, 0.0f, 1.0f);
                const float baseCol = ((i & 3u) == v) ? (0.28f + 0.22f * p) : 0.03f;
                const float beam = baseCol + (0.45f + 0.52f * p) * comet * comet;
                outLeds.whiteKeyLeds[i] = clampf(beam, 0.02f, 1.0f);
            }
            const float bHead = sirenPhase * 8.0f;
            for (size_t k = 0u; k < kNumTopMacroKeys; ++k) {
                float dist = absf(static_cast<float>(k) - bHead);
                if (dist > 4.0f) {
                    dist = 8.0f - dist;
                }
                const float comet = clampf(1.0f - dist * 0.55f, 0.0f, 1.0f);
                outLeds.blackKeyLeds[k] =
                    clampf(0.04f + (0.42f + 0.54f * p) * comet * comet, 0.02f, 1.0f);
            }
            scalePanelGrid(outLeds, 0.12f);
            setPanelBtnLed(outLeds, ButtonId::OctPlus, 0.55f + 0.45f * p);
            setPanelBtnLed(outLeds, ButtonId::OctMinus, 0.0f);
            const float sirenPos = sirenPhase * 6.0f;
            for (size_t c = 0u; c < 6u; ++c) {
                float dist = absf(static_cast<float>(c) - sirenPos);
                if (dist > 3.0f) {
                    dist = 6.0f - dist;
                }
                const float beam = clampf(1.0f - dist * 0.65f, 0.0f, 1.0f);
                const float lvl = beam * (0.45f + 0.55f * p);
                maxPanelBtnLed(outLeds, kPanelGridTop[c], lvl);
                if (c < 4u) {
                    maxPanelBtnLed(outLeds, kPanelGridBot[c], lvl * 0.78f);
                }
            }
        } else {
            // 6c. DUTY (9-12): Symmetrical Schmitt-trigger PWM window narrowing with pressure
            const float pwmPulse =
                0.86f + 0.14f * evalAnalogSine(wrapLfoPhase01(animPhase * (3.0f + 5.0f * p)));
            const float hi = (0.38f + 0.62f * p) * pwmPulse;
            const float halfW = 5.5f * (1.0f - 0.80f * p) + 0.65f;
            for (size_t i = 0u; i < kMuteWhiteKeyBase; ++i) {
                const float dist = absf(static_cast<float>(i) - 5.5f);
                const bool inside = (dist <= halfW);
                const float edge = (absf(dist - halfW) < 1.1f) ? (0.55f + 0.45f * p) : 0.0f;
                outLeds.whiteKeyLeds[i] =
                    clampf(inside ? hi : ((edge > 0.0f) ? edge : 0.02f), 0.02f, 1.0f);
            }
            const float halfB = 3.5f * (1.0f - 0.80f * p) + 0.50f;
            for (size_t k = 0u; k < kNumTopMacroKeys; ++k) {
                const float dist = absf(static_cast<float>(k) - 3.5f);
                const bool inside = (dist <= halfB);
                const float edge = (absf(dist - halfB) < 0.9f) ? (0.50f + 0.50f * p) : 0.0f;
                outLeds.blackKeyLeds[k] =
                    clampf(inside ? hi : ((edge > 0.0f) ? edge : 0.02f), 0.02f, 1.0f);
            }
            scalePanelGrid(outLeds, 0.12f);
            const float halfP = 2.5f * (1.0f - 0.80f * p) + 0.45f;
            for (size_t c = 0u; c < 6u; ++c) {
                const float distTop = absf(static_cast<float>(c) - 2.5f);
                if (distTop <= halfP) {
                    maxPanelBtnLed(outLeds, kPanelGridTop[c], hi);
                }
                if (c < 4u) {
                    const float distBot = absf(static_cast<float>(c) - 1.5f);
                    if (distBot <= halfP * 0.75f) {
                        maxPanelBtnLed(outLeds, kPanelGridBot[c], hi * 0.88f);
                    }
                }
            }
            maxPanelBtnLed(outLeds, ButtonId::Home, 0.45f + 0.55f * p);
        }
    }

    // Pin every physically held expressive key (top & bottom) to unmistakable 100% brightness
    for (size_t k = 0u; k < kNumTopMacroKeys; ++k) {
        if (in.blackHeld[k]) {
            outLeds.blackKeyLeds[k] = 1.0f;
        }
    }
    for (size_t k = 0u; k < kMuteWhiteKeyBase; ++k) {
        if (k >= kSceneWhiteKeyBase && k < kSceneWhiteKeyBase + kNumSnapshots && hud.saveArmed) {
            continue;
        }
        if (in.whiteHeld[k]) {
            outLeds.whiteKeyLeds[k] = 1.0f;
        }
    }

    applyAuthoritativeConsoleLeds(state, hud, outLeds);
}

} // namespace ruido
