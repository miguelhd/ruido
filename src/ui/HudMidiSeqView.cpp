#include "ui/HudMidiSeqView.h"

#include "core/DspMath.h"
#include "core/HudEnvelope.h"
#include "core/LfoMath.h"
#include "ui/HudFormat.h"
#include "ui/MonoCanvas.h"
#include "ui/TypographyStyle.h"

namespace ruido {

namespace {

constexpr int kTrackX0 = 46;
constexpr int kTrackX1 = 198;
constexpr float kTrackSpanX = static_cast<float>(kTrackX1 - kTrackX0);
constexpr int kLaneCenterY[kNumOscillators] = {66, 97, 128, 159};
constexpr int kGridTopY = 53;
constexpr int kGridBotY = 173;

inline void addLumMax(uint8_t* lumBuf, int y0, int y1, int px, int py, uint8_t val) noexcept {
    if (py < y0 || py >= y1 || px < 0 || px >= static_cast<int>(kDisplayWidth) || val == 0u) {
        return;
    }
    uint8_t& dst = lumBuf[static_cast<size_t>(py - y0) * kDisplayWidth + static_cast<size_t>(px)];
    if (val > dst) {
        dst = val;
    }
}

inline void fillRectMax(uint8_t* lumBuf, int y0, int y1, int rx0, int ry0, int rx1, int ry1,
                        uint8_t val) noexcept {
    if (val == 0u) {
        return;
    }
    const int cx0 = (rx0 < 0) ? 0 : rx0;
    const int cx1 = (rx1 > static_cast<int>(kDisplayWidth)) ? static_cast<int>(kDisplayWidth) : rx1;
    const int cy0 = (ry0 < y0) ? y0 : ry0;
    const int cy1 = (ry1 > y1) ? y1 : ry1;
    if (cx0 >= cx1 || cy0 >= cy1) {
        return;
    }
    for (int py = cy0; py < cy1; ++py) {
        uint8_t* row = lumBuf + static_cast<size_t>(py - y0) * kDisplayWidth;
        for (int px = cx0; px < cx1; ++px) {
            if (val > row[px]) {
                row[px] = val;
            }
        }
    }
}

} // namespace

void HudMidiSeqView::reset() noexcept {
    for (auto& lane : lanes_) {
        for (auto& bar : lane) {
            bar = NoteBar{};
        }
    }
    writeIdx_.fill(0u);
    lastStrikeSeq_.fill(0u);
    voiceGlow_.fill(0.0f);
    laneMidPitch_.fill(52.0f);
    lastNoteMode_ = MidiNoteMode::ChordGate;
    barPhase01_ = 0.0f;
    barSec_ = 2.0f;
    dtMsRem_ = 0.0f;
    phase_ = 0.0f;
}

void HudMidiSeqView::clearImmediate() noexcept {
    phase_ = 0.0f;
}

void HudMidiSeqView::closeHeldBars(size_t v) noexcept {
    for (auto& bar : lanes_[v]) {
        if ((bar.flags & (kBarActive | kBarHeld)) == (kBarActive | kBarHeld)) {
            bar.flags = static_cast<uint8_t>(bar.flags & ~kBarHeld);
            bar.ageEndMs = 0u;
        }
    }
}

void HudMidiSeqView::pushBar(size_t v, int8_t note, uint8_t vel7, bool held) noexcept {
    closeHeldBars(v);
    NoteBar& slot = lanes_[v][writeIdx_[v]];
    writeIdx_[v] = static_cast<uint8_t>((writeIdx_[v] + 1u) % kBarsPerLane);
    slot.ageStartMs = 0u;
    slot.ageEndMs = 0u;
    slot.note = note;
    slot.vel7 = (vel7 > 0u) ? vel7 : 64u;
    slot.flags = static_cast<uint8_t>(kBarActive | (held ? kBarHeld : 0u));
}

void HudMidiSeqView::update(float dtClamped, const HudState& hud, float rhythmPhase01) noexcept {
    const bool want = isActive(hud);
    phase_ = stepHudFadeLinear(phase_, want, dtClamped);

    if (hud.config.midiNoteMode != lastNoteMode_) {
        lastNoteMode_ = hud.config.midiNoteMode;
        for (auto& lane : lanes_) {
            for (auto& bar : lane) {
                bar.flags = 0u;
            }
        }
        voiceGlow_.fill(0.0f);
    }

    const float effBpm = clampf(hud.effectiveClockBpm, kMinMidiClockBpm, kMaxMidiClockBpm);
    barSec_ = 240.0f / effBpm; // 1 bar = 4 quarter notes
    barPhase01_ = wrapLfoPhase01(rhythmPhase01);
    dtMsRem_ += dtClamped * 1000.0f;
    const uint32_t stepMs = static_cast<uint32_t>(dtMsRem_);
    dtMsRem_ -= static_cast<float>(stepMs);
    const uint32_t expireMs = static_cast<uint32_t>(barSec_ * 1000.0f + 150.0f);

    const float decaySec = clampf(midiLpgDecayCc72ToSec(hud.config.midiLpgDecayCc72), 0.04f, 1.50f);
    const float glowDec = fastExpNeg(dtClamped / decaySec);
    const bool isPing = (hud.config.midiNoteMode == MidiNoteMode::PingVoices);
    const bool isDrone = (hud.config.midiNoteMode == MidiNoteMode::ChordDrone);

    for (size_t v = 0u; v < kNumOscillators; ++v) {
        const bool isHeld = ((hud.midiVoiceHeldMask & static_cast<uint8_t>(1u << v)) != 0u);
        for (auto& bar : lanes_[v]) {
            if ((bar.flags & kBarActive) == 0u) {
                continue;
            }
            const uint32_t nextStart = static_cast<uint32_t>(bar.ageStartMs) + stepMs;
            bar.ageStartMs = static_cast<uint16_t>((nextStart > 60000u) ? 60000u : nextStart);
            if ((bar.flags & kBarHeld) == 0u) {
                const uint32_t nextEnd = static_cast<uint32_t>(bar.ageEndMs) + stepMs;
                bar.ageEndMs = static_cast<uint16_t>((nextEnd > 60000u) ? 60000u : nextEnd);
            }
            if (static_cast<uint32_t>(bar.ageEndMs) > expireMs) {
                bar.flags = 0u;
            }
        }

        if (hud.midiVoiceStrikeSeq[v] != lastStrikeSeq_[v]) {
            lastStrikeSeq_[v] = hud.midiVoiceStrikeSeq[v];
            if (hud.config.midiNoteMode != MidiNoteMode::ClockOnly) {
                const uint8_t vel = hud.midiVoiceVel7[v];
                pushBar(v, hud.midiVoiceNote[v], vel, isHeld && !isPing);
                voiceGlow_[v] = clampf(0.35f + 0.65f * (static_cast<float>(vel) * (1.0f / 127.0f)),
                                       0.35f, 1.0f);
            }
        } else if (!isHeld && !isDrone) {
            closeHeldBars(v);
        }

        if (isHeld || (isDrone && hud.midiVoiceNote[v] >= 0)) {
            if (voiceGlow_[v] < 0.80f) {
                voiceGlow_[v] = 0.80f;
            }
        } else {
            voiceGlow_[v] *= glowDec;
            if (voiceGlow_[v] < 0.01f) {
                voiceGlow_[v] = 0.0f;
            }
        }

        // Gentle auto-centered pitch midpoint across active bars in this lane
        int8_t lo = 127;
        int8_t hi = 0;
        bool hasAny = false;
        for (const auto& bar : lanes_[v]) {
            if ((bar.flags & kBarActive) != 0u && bar.note >= 0) {
                if (bar.note < lo) {
                    lo = bar.note;
                }
                if (bar.note > hi) {
                    hi = bar.note;
                }
                hasAny = true;
            }
        }
        if (hasAny) {
            const float tgtMid =
                0.5f * static_cast<float>(static_cast<int>(lo) + static_cast<int>(hi));
            const float alphaMid = 1.0f - fastExpNeg(dtClamped * 4.5f);
            laneMidPitch_[v] += (tgtMid - laneMidPitch_[v]) * alphaMid;
        }
    }
}

void HudMidiSeqView::compositeStrip(int y0, int y1, uint8_t* lumBuf, uint8_t uiAlpha8,
                                    uint8_t vizAlpha8, const HudState& hud,
                                    CoProcYieldFn coProcYield) const noexcept {
    if (uiAlpha8 == 0u || y1 <= 30 || y0 >= 186) {
        return;
    }
    const bool isClockOnly = (hud.config.midiNoteMode == MidiNoteMode::ClockOnly);
    const bool isPing = (hud.config.midiNoteMode == MidiNoteMode::PingVoices);
    const MonoStripCanvas uiCv{lumBuf, y0, y1, uiAlpha8};

    // 0a. Clean empty state when no MIDI signal is present (`NO SIGNAL`)
    if (!isMidiSeqActive(hud)) {
        if (y1 > 100 && y0 < 144) {
            uiCv.drawSansCentered(kTypoSectionHeadingFont, 120, 106, "WAITING FOR MIDI",
                                  kTypoSectionHeadingLum, 0);
            uiCv.drawSansCentered(kTypoSubtitleFont, 120, 126, "CONNECT TRS OR USB MIDI",
                                  kTypoSubtitleLum, 0);
        }
        return;
    }

    // Second-line SELECT guidance (`y = 35`, shown only once a live MIDI signal is present)
    if (y1 > 32 && y0 < 48) {
        uiCv.drawSansCentered(kTypoSubtitleFont, 120, kTypoTopSubtitleY,
                              "TURN SELECT FOR NOTE MODE", kTypoSubtitleLum, 0);
    }

    // 0b. `CLOCK ONLY` mode: incoming MIDI notes are ignored while MIDI Clock & Run/Stop stay live
    if (isClockOnly) {
        if (y1 > 96 && y0 < 140) {
            const bool clkLive = (hud.config.clockSync == ClockSyncMode::Auto);
            const char* mainMsg =
                (clkLive && hud.midiClockSynced) ? "CLOCK SYNC ACTIVE" : "MIDI NOTES IGNORED";
            const char* subMsg = clkLive ? "INCOMING NOTES IGNORED" : "TURN CLOCK FOR MIDI CLOCK";
            uiCv.drawSansCentered(kTypoSectionHeadingFont, 120, 102, mainMsg,
                                  kTypoSectionHeadingLum, 0);
            uiCv.drawSansCentered(kTypoSubtitleFont, 120, 122, subMsg, kTypoSubtitleLum, 0);
        }
        return;
    }
    if (vizAlpha8 == 0u) {
        return;
    }
    const MonoStripCanvas cv{lumBuf, y0, y1, vizAlpha8};
    const float a01 = static_cast<float>(vizAlpha8) * (1.0f / 255.0f);

    // 1. Beat-locked vertical grid + right-edge "now" entry hairline (`x = 46..198`)
    {
        const int gy0 = (kGridTopY < y0) ? y0 : kGridTopY;
        const int gy1 = (kGridBotY > y1) ? y1 : kGridBotY;
        if (gy0 < gy1) {
            const auto nowLum = static_cast<uint8_t>(56.0f * a01 + 0.5f);
            for (int py = gy0; py < gy1; ++py) {
                addLumMax(lumBuf, y0, y1, kTrackX1, py, nowLum);
            }
            const float beatPhase = barPhase01_ * 4.0f;
            const int curBeat = static_cast<int>(beatPhase) & 3;
            const float beatFrac = beatPhase - static_cast<float>(static_cast<int>(beatPhase));
            for (int b = 0; b < 4; ++b) {
                const float ageBeats = beatFrac + static_cast<float>(b);
                if (ageBeats > 4.0f) {
                    continue;
                }
                const int bx = kTrackX1 - static_cast<int>(ageBeats * (kTrackSpanX * 0.25f) + 0.5f);
                if (bx < kTrackX0 || bx > kTrackX1) {
                    continue;
                }
                const bool isDownbeat = (((curBeat - b) & 3) == 0);
                const auto gridLum =
                    static_cast<uint8_t>((isDownbeat ? 86.0f : 50.0f) * a01 + 0.5f);
                for (int py = gy0; py < gy1; ++py) {
                    if (isDownbeat || ((py & 3) < 2)) {
                        addLumMax(lumBuf, y0, y1, bx, py, gridLum);
                    }
                }
            }
        }
    }

    // 2. Four Oscillator Note Tracks (`OSC 1..4` left, gate bars + pitch contour center, note
    // right)
    const float barMsF = clampf(barSec_ * 1000.0f, 200.0f, 10000.0f);
    const uint32_t barMsU = static_cast<uint32_t>(barMsF + 0.5f);
    const float invBarMs = 1.0f / barMsF;
    for (size_t v = 0u; v < kNumOscillators; ++v) {
        if (coProcYield != nullptr && v == 2u) {
            coProcYield();
        }
        const int cy = kLaneCenterY[v];
        if (cy + 16 < y0 || cy - 16 > y1) {
            continue;
        }
        const float glow = voiceGlow_[v];
        const bool active = glow > 0.04f;

        // Center baseline hairline
        const auto baseLum = static_cast<uint8_t>((active ? 64.0f : 48.0f) * a01 + 0.5f);
        fillRectMax(lumBuf, y0, y1, kTrackX0, cy, kTrackX1 + 1, cy + 1, baseLum);

        // Left: Oscillator label (`OSC 1` .. `OSC 4`)
        char oscLbl[8]{};
        size_t op = appendStr(oscLbl, 0u, sizeof(oscLbl), "OSC ");
        appendUInt(oscLbl, op, sizeof(oscLbl), static_cast<uint32_t>(v + 1u));
        const auto oscLum =
            active ? static_cast<uint8_t>(
                         static_cast<float>(kTypoSubtitleLum) +
                         static_cast<float>(kTypoActiveLum - kTypoSubtitleLum) * glow + 0.5f)
                   : kTypoDisabledValueLum;
        cv.drawSansFlushLeft(kTypoLabelFont, 10, cy - 4, oscLbl, oscLum, 0);

        // Center: Real received MIDI Note On -> Off bars
        for (const auto& bar : lanes_[v]) {
            if ((bar.flags & kBarActive) == 0u || static_cast<uint32_t>(bar.ageEndMs) > barMsU) {
                continue;
            }
            const float uStart = clampf(static_cast<float>(bar.ageStartMs) * invBarMs, 0.0f, 1.0f);
            const float uEnd = clampf(static_cast<float>(bar.ageEndMs) * invBarMs, 0.0f, 1.0f);
            const int px0 = kTrackX1 - static_cast<int>(uStart * kTrackSpanX + 0.5f);
            int px1 = kTrackX1 - static_cast<int>(uEnd * kTrackSpanX + 0.5f);
            if (px1 < px0 + 2) {
                px1 = px0 + 2;
            }
            if (px1 > kTrackX1) {
                px1 = kTrackX1;
            }

            const float velNorm =
                clampf(static_cast<float>(bar.vel7) * (1.0f / 127.0f), 0.28f, 1.0f);
            const float recency = 0.28f + 0.72f * (1.0f - uEnd);
            const auto barLum =
                static_cast<uint8_t>(clampf(255.0f * velNorm * recency * a01, 0.0f, 255.0f) + 0.5f);

            if (isPing) {
                const int tickH = 4 + static_cast<int>(velNorm * 7.0f + 0.5f);
                fillRectMax(lumBuf, y0, y1, px0, cy - tickH, px0 + 3, cy + tickH + 1, barLum);
                if (bar.ageEndMs < 140u) {
                    cv.drawOpticalBead(static_cast<float>(px0 + 1), static_cast<float>(cy), 0.90f,
                                       2.5f);
                }
            } else {
                const float pitchDelta =
                    (bar.note >= 0) ? (static_cast<float>(bar.note) - laneMidPitch_[v]) : 0.0f;
                const int pitchOff = static_cast<int>(clampf(pitchDelta * 1.15f, -9.0f, 9.0f) +
                                                      ((pitchDelta >= 0.0f) ? 0.5f : -0.5f));
                const int py = cy - pitchOff;
                fillRectMax(lumBuf, y0, y1, px0, py - 1, px1, py + 2, barLum);
                if ((bar.flags & kBarHeld) != 0u) {
                    cv.drawOpticalBead(static_cast<float>(px1), static_cast<float>(py), 0.95f,
                                       2.5f);
                }
            }
        }

        // Right: Exact live received MIDI note readout (`C3`, `G2`, `-`)
        char noteBuf[12]{};
        if (hud.midiVoiceNote[v] >= 0) {
            formatMidiNoteNum(noteBuf, sizeof(noteBuf), hud.midiVoiceNote[v]);
        } else {
            appendStr(noteBuf, 0u, sizeof(noteBuf), "-");
        }
        const auto noteLum =
            (hud.midiVoiceNote[v] >= 0)
                ? static_cast<uint8_t>(
                      static_cast<float>(kTypoDisabledValueLum) +
                      static_cast<float>(kTypoActiveLum - kTypoDisabledValueLum) * glow + 0.5f)
                : kTypoMutedFloorLum;
        cv.drawSansRight(kTypoLabelFont, 230, cy - 4, noteBuf, noteLum, 0);
    }
}

} // namespace ruido
