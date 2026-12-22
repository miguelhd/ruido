#include "ui/HudKeyLoopView.h"

#include "core/DspMath.h"
#include "core/HudEnvelope.h"
#include "ui/FontSansAA.h"
#include "ui/GraphStyle.h"
#include "ui/HudKeybedView.h"
#include "ui/MonoCanvas.h"

#include <cstring>

namespace ruido {

namespace {

constexpr float kFullSpanW = static_cast<float>(kDisplayWidth - 1u);
constexpr float kCurveMaxH = 107.0f;
constexpr float kRefHorizonY = kGraphBaselineY - 0.5f * kCurveMaxH;

inline float sampleLoopBin01(const std::array<float, kKeyLoopWaveBins>& bins01, int idx,
                             bool cyclic, int maxRecIdx) noexcept {
    constexpr int kN = static_cast<int>(kKeyLoopWaveBins);
    if (cyclic) {
        int w = idx % kN;
        if (w < 0) {
            w += kN;
        }
        return bins01[static_cast<size_t>(w)];
    }
    if (idx < 0) {
        return bins01[0];
    }
    if (idx > maxRecIdx) {
        return 0.0f;
    }
    return bins01[static_cast<size_t>(idx)];
}

inline float evalMonotoneHeight01(const std::array<float, kKeyLoopWaveBins>& bins01, float xPx,
                                  KeyLoopState st, float headX) noexcept {
    if (st == KeyLoopState::Recording && xPx > headX + 0.5f) {
        return 0.0f;
    }
    const float normX = clampf(xPx * (1.0f / kFullSpanW), 0.0f, 1.0f);
    const float u = normX * static_cast<float>(kKeyLoopWaveBins) - 0.5f;
    const float fl = (u >= 0.0f) ? static_cast<float>(static_cast<int>(u))
                                 : static_cast<float>(static_cast<int>(u) - 1);
    const int i1 = static_cast<int>(fl);
    const float t = clampf(u - fl, 0.0f, 1.0f);
    const bool cyclic = (st != KeyLoopState::Recording);
    const float recNorm = clampf(headX * (1.0f / kFullSpanW), 0.0f, 1.0f);
    int maxRecIdx = static_cast<int>(recNorm * static_cast<float>(kKeyLoopWaveBins));
    if (maxRecIdx >= static_cast<int>(kKeyLoopWaveBins)) {
        maxRecIdx = static_cast<int>(kKeyLoopWaveBins) - 1;
    }

    const float p0 = sampleLoopBin01(bins01, i1 - 1, cyclic, maxRecIdx);
    const float p1 = sampleLoopBin01(bins01, i1, cyclic, maxRecIdx);
    const float p2 = sampleLoopBin01(bins01, i1 + 1, cyclic, maxRecIdx);
    const float p3 = sampleLoopBin01(bins01, i1 + 2, cyclic, maxRecIdx);

    const float d0 = p1 - p0;
    const float d1 = p2 - p1;
    const float d2 = p3 - p2;
    float m1 = (d0 * d1 <= 0.0f) ? 0.0f : 0.5f * (d0 + d1);
    float m2 = (d1 * d2 <= 0.0f) ? 0.0f : 0.5f * (d1 + d2);
    if (absf(d1) <= 1.0e-5f) {
        m1 = 0.0f;
        m2 = 0.0f;
    } else {
        const float maxSlope = 3.0f * absf(d1);
        m1 = clampf(m1, -maxSlope, maxSlope);
        m2 = clampf(m2, -maxSlope, maxSlope);
    }

    const float t2 = t * t;
    const float t3 = t2 * t;
    const float h = (2.0f * t3 - 3.0f * t2 + 1.0f) * p1 + (t3 - 2.0f * t2 + t) * m1 +
                    (-2.0f * t3 + 3.0f * t2) * p2 + (t3 - t2) * m2;
    return clampf(h, 0.0f, 1.0f);
}

// Top-feathered 1 px CRT hairline (solid or 2 px micro-dashed), composited via luminance-max so
// vertical lines never form bright intersection knots against the baseline, horizon, or curve.
void drawFeatheredLoopHairline(const MonoStripCanvas& cv, float xCenter, float yTop, float yBot,
                               float fadeSpan, float peakLum, bool dashed) noexcept {
    const float effPeak = peakLum * (static_cast<float>(cv.masterAlpha8) * (1.0f / 255.0f));
    if (effPeak <= 0.5f || yBot <= yTop) {
        return;
    }
    const int pxStart = static_cast<int>(xCenter) - 1;
    const int pxEnd = static_cast<int>(xCenter) + 2;
    int pyStart = static_cast<int>(yTop);
    int pyEnd = static_cast<int>(yBot);
    if (pyStart < cv.y0) {
        pyStart = cv.y0;
    }
    if (pyEnd > cv.y1 - 1) {
        pyEnd = cv.y1 - 1;
    }
    const float invFade = (fadeSpan > 1.0f) ? (1.0f / fadeSpan) : 1.0f;
    for (int py = pyStart; py <= pyEnd; ++py) {
        if (dashed && (((static_cast<int>(yBot) - py) & 3) >= 2)) {
            continue;
        }
        const float vEnv =
            (fadeSpan > 0.5f)
                ? smoothstep01(clampf((static_cast<float>(py) - yTop) * invFade, 0.0f, 1.0f))
                : 1.0f;
        const float rowPeak = effPeak * vEnv;
        if (rowPeak <= 0.5f) {
            continue;
        }
        uint8_t* row = cv.lum + static_cast<size_t>(py - cv.y0) * kDisplayWidth;
        for (int px = pxStart; px <= pxEnd; ++px) {
            if (px < 0 || px >= static_cast<int>(kDisplayWidth)) {
                continue;
            }
            const float dx = static_cast<float>(px) - xCenter;
            const float wx = fastExpNeg(dx * dx * 5.6f);
            if (wx > 0.02f) {
                const uint32_t v = static_cast<uint32_t>(rowPeak * wx + 0.5f);
                const uint8_t c8 = static_cast<uint8_t>((v > 255u) ? 255u : v);
                if (c8 > row[px]) {
                    row[px] = c8;
                }
            }
        }
    }
}

void compositeQuantizeScaleGrid(const MonoStripCanvas& vizCv, const HudState& hud, float start01,
                                float end01, float startX, float endX, bool hasLeftEdgeMarker,
                                bool hasRightEdgeMarker, float modeScale) noexcept {
    if (hud.keyLoopQuantPct == 0u || hud.keyLoopCycleMs == 0u) {
        return;
    }
    const float strength01 = clampf(static_cast<float>(hud.keyLoopQuantPct) * 0.01f, 0.0f, 1.0f);
    const float winSpanPx = endX - startX;
    const float bpm = clampf(hud.effectiveClockBpm, 20.0f, 3000.0f);
    float effWindowBeats = 0.0f;
    if (hud.keyLoopClockSynced) {
        effWindowBeats = (static_cast<float>(hud.keyLoopCycleMs) * 0.001f) * (bpm * (1.0f / 60.0f));
    } else {
        const float takeSec = static_cast<float>(hud.keyLoopTakeMs) * 0.001f;
        const float rawTakeBeats = takeSec * (bpm * (1.0f / 60.0f));
        const float wholeTakeBeats =
            (rawTakeBeats >= 0.75f) ? static_cast<float>(static_cast<uint32_t>(rawTakeBeats + 0.5f))
                                    : 1.0f;
        const float speedMul =
            fastExp2((static_cast<float>(hud.keyLoopSpeedU8) - 120.0f) * (1.0f / 60.0f));
        const float span01 = (end01 > start01 + 1.0e-4f) ? (end01 - start01) : 1.0e-4f;
        effWindowBeats = (wholeTakeBeats * span01) / speedMul;
    }
    if (effWindowBeats <= 0.02f || winSpanPx <= 4.0f) {
        return;
    }

    float drawBeats = 0.25f; // 1/16-note base grid
    float stepPx = winSpanPx * (drawBeats / effWindowBeats);
    while (stepPx < 5.5f && drawBeats < 4.0f) {
        drawBeats *= 2.0f;
        stepPx *= 2.0f;
    }
    if (stepPx < 3.5f) {
        return;
    }

    const bool quantFocused =
        (hud.keyLoopState == KeyLoopState::Playing || hud.keyLoopState == KeyLoopState::Paused) &&
        isHudColumnFocused(hud, 2u);
    const float strengthVis = 0.34f + 0.66f * strength01;
    const float gridScale = modeScale * strengthVis * (quantFocused ? 1.16f : 1.0f);

    for (int k = 0; k <= 64; ++k) {
        const float gx = startX + static_cast<float>(k) * stepPx;
        if (gx > endX + 0.6f) {
            break;
        }
        float drawX = gx;
        if (k == 0) {
            if (hasLeftEdgeMarker) {
                continue;
            }
            if (drawX < 1.0f) {
                drawX = 1.0f;
            }
        } else if (gx >= endX - 1.2f) {
            if (hasRightEdgeMarker || gx > endX + 0.6f) {
                continue;
            }
            if (drawX > kFullSpanW - 1.0f) {
                drawX = kFullSpanW - 1.0f;
            }
        }

        const int sixteenthIdx = static_cast<int>(static_cast<float>(k) * drawBeats * 4.0f + 0.5f);
        float yTop = 80.0f;
        float fadeSpan = 30.0f;
        float lum = 34.0f;
        bool dashed = true;
        if ((sixteenthIdx & 15) == 0) { // Barline (every 4 beats)
            yTop = 66.0f;
            fadeSpan = 44.0f;
            lum = 74.0f;
            dashed = false;
        } else if ((sixteenthIdx & 7) == 0) { // Half-bar (every 2 beats)
            yTop = 70.0f;
            fadeSpan = 40.0f;
            lum = 62.0f;
            dashed = false;
        } else if ((sixteenthIdx & 3) == 0) { // Quarter-note beat
            yTop = 73.0f;
            fadeSpan = 36.0f;
            lum = 52.0f;
            dashed = false;
        } else if ((sixteenthIdx & 1) == 0) { // 1/8 off-beat
            yTop = 77.0f;
            fadeSpan = 33.0f;
            lum = 42.0f;
            dashed = true;
        }
        drawFeatheredLoopHairline(vizCv, drawX, yTop, kGraphBaselineY, fadeSpan, lum * gridScale,
                                  dashed);
    }
}

void compositeCanonicalLoopGraph(int y0, int y1, uint16_t stripHeight, uint8_t* lumBuf,
                                 uint16_t* linScratch, const MonoStripCanvas& vizCv, bool masterRun,
                                 const HudState& hud, void (*coProcYield)() noexcept) noexcept {
    if (y1 <= kGraphStripMinY1 || y0 >= kGraphStripMaxY0) {
        return;
    }

    const KeyLoopState st = hud.keyLoopState;
    if (st == KeyLoopState::Empty) {
        return;
    }
    const bool loaded = isKeyLoopLoaded(st);
    const float modeScale = (st == KeyLoopState::Paused) ? 0.66f : 1.0f;
    const float start01 = loaded ? clampf(keyLoopStartNorm01(hud), 0.0f, 1.0f) : 0.0f;
    const float end01 = loaded ? clampf(keyLoopEndNorm01(hud), start01, 1.0f) : 1.0f;
    const float startX = start01 * kFullSpanW;
    const float endX = end01 * kFullSpanW;
    const float vizAlpha01 = static_cast<float>(vizCv.masterAlpha8) * (1.0f / 255.0f);

    const bool startTrimmed = loaded && (hud.keyLoopStartMs > 0u);
    const bool endTrimmed =
        loaded && (hud.keyLoopTakeMs > 0u && hud.keyLoopEndMs < hud.keyLoopTakeMs);
    const bool knobEditStage = (st == KeyLoopState::Playing || st == KeyLoopState::Paused);
    const bool startFocused = loaded && knobEditStage && isHudColumnFocused(hud, 0u);
    const bool endFocused = loaded && knobEditStage && isHudColumnFocused(hud, 3u);
    const bool showLeftMarker = startTrimmed || startFocused;
    const bool showRightMarker = endTrimmed || endFocused;

    // Option C: soft bottom-up active-window phosphor floor glow inside `[startX .. endX]`
    if (loaded && (showLeftMarker || showRightMarker) && y1 > 96 &&
        y0 < static_cast<int>(kGraphBaselineY)) {
        const int xLo = (static_cast<int>(startX + 0.5f) < 0) ? 0 : static_cast<int>(startX + 0.5f);
        const int xHi = (static_cast<int>(endX + 0.5f) >= static_cast<int>(kDisplayWidth))
                            ? (static_cast<int>(kDisplayWidth) - 1)
                            : static_cast<int>(endX + 0.5f);
        const int pyLo = (y0 > 96) ? y0 : 96;
        const int pyHi =
            (y1 < static_cast<int>(kGraphBaselineY)) ? y1 : static_cast<int>(kGraphBaselineY);
        const float stageScale = 16.0f * vizAlpha01 * modeScale;
        for (int py = pyLo; py < pyHi; ++py) {
            const float distFromBase = kGraphBaselineY - static_cast<float>(py);
            const auto g8 =
                static_cast<uint8_t>(stageScale * fastExpNeg(distFromBase * 0.032f) + 0.5f);
            if (g8 == 0u) {
                continue;
            }
            uint8_t* row = lumBuf + static_cast<size_t>(py - y0) * kDisplayWidth;
            for (int px = xLo; px <= xHi; ++px) {
                if (g8 > row[px]) {
                    row[px] = g8;
                }
            }
        }
    }

    if (!loaded) {
        drawGraphBaseline(vizCv);
        drawGraphRefHorizon(vizCv, kRefHorizonY);
    } else {
        vizCv.drawHorizontalFilament(0.0f, kFullSpanW, kGraphBaselineY, 16.0f * modeScale,
                                     kGraphBaselineHalfSigma, false);
        vizCv.drawHorizontalFilament(startX, endX, kGraphBaselineY, 68.0f * modeScale, 0.48f,
                                     false);
        vizCv.drawHorizontalFilament(0.0f, kFullSpanW, kRefHorizonY, 9.0f * modeScale,
                                     kGraphRefLineHalfSigma, false);
        vizCv.drawHorizontalFilament(startX, endX, kRefHorizonY, kGraphRefLinePeakLum * modeScale,
                                     kGraphRefLineHalfSigma, false);
        compositeQuantizeScaleGrid(vizCv, hud, start01, end01, startX, endX, showLeftMarker,
                                   showRightMarker, modeScale);
    }

    std::array<float, kKeyLoopWaveBins> bins01{};
    bool anyNonZero = false;
    for (size_t b = 0u; b < kKeyLoopWaveBins; ++b) {
        const uint8_t nib = unpackKeyLoopWaveNibble(hud.keyLoopWavePacked, b);
        if (nib > 0u) {
            bins01[b] = 0.08f + 0.92f * (static_cast<float>(nib) * (1.0f / 15.0f));
            anyNonZero = true;
        }
    }

    const float phase01 = static_cast<float>(hud.keyLoopPhaseQ8) * (1.0f / 255.0f);
    const float headX = phase01 * kFullSpanW;

    if (anyNonZero) {
        if (linScratch != nullptr) {
            std::memset(linScratch, 0,
                        static_cast<size_t>(stripHeight) * kDisplayWidth * sizeof(uint16_t));
        }

        float prevY = kGraphBaselineY - evalMonotoneHeight01(bins01, -0.5f, st, headX) * kCurveMaxH;
        for (size_t colX = 0u; colX < kDisplayWidth; ++colX) {
            yieldCoProcEvery(coProcYield, colX, 63u);
            const float cx = static_cast<float>(colX);
            const float nextY =
                kGraphBaselineY - evalMonotoneHeight01(bins01, cx + 0.5f, st, headX) * kCurveMaxH;
            if (st == KeyLoopState::Recording && cx > headX + 0.5f) {
                prevY = nextY;
                continue;
            }
            const bool insideWindow = (cx >= startX - 0.25f) && (cx <= endX + 0.25f);
            float drawPrevY = prevY;
            float drawNextY = nextY;
            if (loaded && insideWindow && (showLeftMarker || showRightMarker) &&
                (endX - startX) > 6.0f) {
                const float loX = showLeftMarker ? (startX + 1.5f) : 0.0f;
                const float hiX = showRightMarker ? (endX - 3.5f) : kFullSpanW;
                if (hiX > loX) {
                    drawPrevY =
                        kGraphBaselineY -
                        evalMonotoneHeight01(bins01, clampf(cx - 0.5f, loX, hiX), st, headX) *
                            kCurveMaxH;
                    drawNextY =
                        kGraphBaselineY -
                        evalMonotoneHeight01(bins01, clampf(cx + 0.5f, loX, hiX), st, headX) *
                            kCurveMaxH;
                }
            }
            if (insideWindow) {
                shadeUnipolarGraphColumn(colX, drawPrevY, drawNextY, kRefHorizonY, 84.0f,
                                         vizAlpha01 * modeScale, y0, y1, lumBuf);
            }
            if (linScratch != nullptr) {
                const float spineW = (insideWindow ? 1.04f : 0.20f) * modeScale * vizAlpha01;
                splatUnipolarGraphSegment(colX, drawPrevY, drawNextY, spineW, y0, y1, linScratch);
            }
            prevY = nextY;
        }

        if (linScratch != nullptr) {
            screenBlendLinearStrip(stripHeight, 0u, kDisplayWidth, linScratch, lumBuf, coProcYield);
        }
    }

    if (loaded) {
        const float markerTopY = knobEditStage ? 66.0f : 60.0f;
        if (showLeftMarker) {
            const float lum = (startFocused ? 128.0f : 82.0f) * modeScale;
            drawFeatheredLoopHairline(vizCv, startX, markerTopY, kGraphBaselineY, 54.0f, lum,
                                      false);
        }
        if (showRightMarker) {
            const float lum = (endFocused ? 128.0f : 82.0f) * modeScale;
            drawFeatheredLoopHairline(vizCv, endX, markerTopY, kGraphBaselineY, 54.0f, lum, false);
        }
    }

    if (masterRun || st == KeyLoopState::Paused) {
        float sampleHeadX = headX;
        if (loaded && (showLeftMarker || showRightMarker) && (endX - startX) > 6.0f) {
            const float loX = showLeftMarker ? (startX + 1.5f) : 0.0f;
            const float hiX = showRightMarker ? (endX - 3.5f) : kFullSpanW;
            if (hiX > loX) {
                sampleHeadX = clampf(headX, loX, hiX);
            }
        }
        const float headY =
            kGraphBaselineY - evalMonotoneHeight01(bins01, sampleHeadX, st, headX) * kCurveMaxH;
        const float beadInt = (st == KeyLoopState::Paused) ? 0.58f : 1.0f;
        const float beadRad = (st == KeyLoopState::Paused) ? 1.85f : 2.35f;
        vizCv.drawOpticalBead(headX, headY, beadInt, beadRad);
    }
}

} // namespace

bool HudKeyLoopView::isActive(const HudState& hud) noexcept {
    if (hud.opacity <= 0.004f) {
        return false;
    }
    const bool shiftBlocks =
        hud.shiftHeld && !(hud.mode == HudMode::KeyLoop && isRecLoopStayingOnShift(hud));
    if (shiftBlocks || hud.mode == HudMode::ShiftMap) {
        return false;
    }
    return hud.recPageOpen || (hud.mode == HudMode::KeyLoop && hud.opacity >= 0.99f);
}

void HudKeyLoopView::update(float dtClamped, const HudState& effectiveHud) noexcept {
    phase_ = stepHudFadeLinear(phase_, isActive(effectiveHud), dtClamped);
}

void HudKeyLoopView::compositeStrip(int y0, int y1, uint16_t stripHeight, uint8_t* lumBuf,
                                    uint16_t* linScratch, uint8_t uiAlpha8, uint8_t vizAlpha8,
                                    const EngineControlState& control, const HudState& frameHud,
                                    void (*coProcYield)() noexcept) const noexcept {
    if (lumBuf == nullptr || uiAlpha8 < 2u || phase_ <= 0.002f || y1 <= 16 || y0 >= 234) {
        return;
    }
    const float pEnv = smoothstep01(phase_);
    const uint8_t effUiAlpha8 = scaleAlpha8(uiAlpha8, pEnv);
    if (effUiAlpha8 < 2u) {
        return;
    }
    const uint8_t effVizAlpha8 = scaleAlpha8(vizAlpha8, pEnv);

    const MonoStripCanvas uiCv{lumBuf, y0, y1, effUiAlpha8};
    const MonoStripCanvas vizCv{lumBuf, y0, y1, effVizAlpha8};
    const KeyLoopState st = frameHud.keyLoopState;

    // 1. Top guidance:
    //    - `Playing` / `Paused` (4-knob strip occupies bottom): 2-line guidance at `y = 33 / 48`
    //    - `Overdub` (`REDO KEY LOOP`): 1-line subtitle at `y = 35`
    if ((st == KeyLoopState::Playing || st == KeyLoopState::Paused) && y1 > 30 && y0 < 62) {
        const char* topPrimary = (st == KeyLoopState::Paused)
                                     ? "SHIFT + REC TO PLAY, HOLD TO ERASE"
                                     : "TAP REC TO REDO, SHIFT + REC TO PAUSE";
        uiCv.drawSansCentered(kFontSansSmall, 120, 33, topPrimary, kHudTopSubtitleLum, 0);
        uiCv.drawSansCentered(kFontSansSmall, 120, 48, "TURN SELECT FOR DIRECTION",
                              kKeybedFooterLine2Lum, 0);
    } else if (st == KeyLoopState::Overdub && y1 > 32 && y0 < 48) {
        uiCv.drawSansCentered(kFontSansSmall, 120, kHudTopSubtitleY, "PRESS KEYS TO UPDATE LOOP",
                              kHudTopSubtitleLum, 0);
    } else if (st == KeyLoopState::Empty && y1 > 96 && y0 < 134) {
        if (control.global.masterRun) {
            uiCv.drawSansCentered(kFontSansSmall, 120, 104, "PRESS ANY PRESSURE KEY TO",
                                  kHudTopSubtitleLum, 0);
            uiCv.drawSansCentered(kFontSansSmall, 120, 119, "START CAPTURING KEY LOOP",
                                  kHudTopSubtitleLum, 0);
        } else {
            uiCv.drawSansCentered(kFontSansMedium, 120, 99, "AUDIO IS STOPPED", 172u, 0);
            uiCv.drawSansCentered(kFontSansSmall, 120, 119, "PRESS PLAY TO START AUDIO", 108u, 0);
        }
    }

    // 2. Canonical `GraphStyle.h` Viewport (`y = 26..183`)
    if (effVizAlpha8 >= 2u) {
        compositeCanonicalLoopGraph(y0, y1, stripHeight, lumBuf, linScratch, vizCv,
                                    control.global.masterRun, frameHud, coProcYield);
    }

    // 3. Bottom guidance in `Empty` (1-line exit), `Recording` & `Overdub` (2-line); in `Playing`
    //    and `Paused`, `HudChrome` renders the canonical `START · SPEED · QUANTIZE · END` strip.
    if (st == KeyLoopState::Empty && y1 > 202 && y0 < 224 &&
        frameHud.knobBank == KnobBankMode::None) {
        uiCv.drawSansCentered(kFontSansSmall, 120, kKeybedFooterSingleY, "TAP REC TO EXIT",
                              kKeybedFooterLine2Lum, 0);
    } else if ((st == KeyLoopState::Recording || st == KeyLoopState::Overdub) && y1 > 200 &&
               y0 < 234 && frameHud.knobBank == KnobBankMode::None) {
        const char* line1 =
            (st == KeyLoopState::Recording) ? "TAP REC TO PLAY LOOP" : "TAP REC TO EDIT LOOP";
        const char* line2 = (st == KeyLoopState::Overdub) ? "SHIFT + REC TO PAUSE, HOLD TO ERASE"
                                                          : "HOLD SHIFT + REC TO ERASE";
        uiCv.drawSansCentered(kFontSansSmall, 120, kKeybedFooterLine1Y, line1,
                              kKeybedFooterLine1Lum, 0);
        uiCv.drawSansCentered(kFontSansSmall, 120, kKeybedFooterLine2Y, line2,
                              kKeybedFooterLine2Lum, 0);
    }
}

} // namespace ruido
