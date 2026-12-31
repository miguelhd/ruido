#include "ui/HudKeyLoopView.h"

#include "core/DspMath.h"
#include "core/HudEnvelope.h"
#include "ui/GraphStyle.h"
#include "ui/MonoCanvas.h"
#include "ui/TypographyStyle.h"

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

// Evaluates Fritsch-Carlson monotone cubic Hermite height [0..1] from pre-wrapped `nodeQ8[0..23]`
// (`nodeQ8[idx + 2]` corresponds to bin `idx in [-2 .. +21]`, zero `% 20` divisions per column).
inline float evalMonotoneHeight01(const std::array<uint8_t, 24>& nodeQ8, float xPx, KeyLoopState st,
                                  float headX) noexcept {
    if (st == KeyLoopState::Recording && xPx > headX + 0.5f) {
        return 0.0f;
    }
    const float normX = clampf(xPx * (1.0f / kFullSpanW), 0.0f, 1.0f);
    const float u = normX * static_cast<float>(kKeyLoopWaveBins) - 0.5f;
    const float fl = (u >= 0.0f) ? static_cast<float>(static_cast<int>(u))
                                 : static_cast<float>(static_cast<int>(u) - 1);
    int i1 = static_cast<int>(fl);
    if (i1 < -1) {
        i1 = -1;
    } else if (i1 > 19) {
        i1 = 19;
    }
    const float t = clampf(u - fl, 0.0f, 1.0f);
    const auto base = static_cast<size_t>(i1 + 1); // base = i1 + 1 in [0..20] -> accesses [0..23]
    constexpr float kInv255 = 1.0f / 255.0f;
    const float p0 = static_cast<float>(nodeQ8[base]) * kInv255;
    const float p1 = static_cast<float>(nodeQ8[base + 1u]) * kInv255;
    const float p2 = static_cast<float>(nodeQ8[base + 2u]) * kInv255;
    const float p3 = static_cast<float>(nodeQ8[base + 3u]) * kInv255;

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

void compositeQuantizeScaleGrid(const MonoStripCanvas& vizCv, const HudState& hud, float startX,
                                float endX, float stepPx, float drawBeats, bool hasLeftEdgeMarker,
                                bool hasRightEdgeMarker, float modeScale) noexcept {
    if (stepPx < 3.5f) {
        return;
    }
    const float strength01 = clampf(static_cast<float>(hud.keyLoopQuantPct) * 0.01f, 0.0f, 1.0f);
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
                                 const HudState& hud, const std::array<uint8_t, 24>& nodeQ8,
                                 bool anyNonZero, uint8_t minCurveY, float gridStepPx,
                                 float gridDrawBeats, void (*coProcYield)() noexcept) noexcept {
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
        compositeQuantizeScaleGrid(vizCv, hud, startX, endX, gridStepPx, gridDrawBeats,
                                   showLeftMarker, showRightMarker, modeScale);
    }

    const float phase01 = static_cast<float>(hud.keyLoopPhaseQ8) * (1.0f / 255.0f);
    const float headX = phase01 * kFullSpanW;

    if (anyNonZero && y1 > static_cast<int>(minCurveY) - 4) {
        if (linScratch != nullptr) {
            std::memset(linScratch, 0,
                        static_cast<size_t>(stripHeight) * kDisplayWidth * sizeof(uint16_t));
        }

        float prevY = kGraphBaselineY - evalMonotoneHeight01(nodeQ8, -0.5f, st, headX) * kCurveMaxH;
        for (size_t colX = 0u; colX < kDisplayWidth; ++colX) {
            yieldCoProcEvery(coProcYield, colX, 63u);
            const float cx = static_cast<float>(colX);
            const float nextY =
                kGraphBaselineY - evalMonotoneHeight01(nodeQ8, cx + 0.5f, st, headX) * kCurveMaxH;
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
                        evalMonotoneHeight01(nodeQ8, clampf(cx - 0.5f, loX, hiX), st, headX) *
                            kCurveMaxH;
                    drawNextY =
                        kGraphBaselineY -
                        evalMonotoneHeight01(nodeQ8, clampf(cx + 0.5f, loX, hiX), st, headX) *
                            kCurveMaxH;
                }
            }
            if (insideWindow) {
                shadeUnipolarGraphColumn(colX, drawPrevY, drawNextY, kRefHorizonY,
                                         kGraphFillFocusScale * vizAlpha01 * modeScale, y0, y1,
                                         lumBuf);
            }
            if (linScratch != nullptr) {
                const float spineW =
                    (insideWindow ? kGraphVoiceSpineFocusWeight : 0.20f) * modeScale * vizAlpha01;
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
            kGraphBaselineY - evalMonotoneHeight01(nodeQ8, sampleHeadX, st, headX) * kCurveMaxH;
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

void HudKeyLoopView::update(float dtClamped, const HudState& hud) noexcept {
    phase_ = stepHudFadeLinear(phase_, isActive(hud), dtClamped);
    if (phase_ <= 0.002f) {
        return;
    }

    std::array<float, kKeyLoopWaveBins> bins01{};
    anyNonZero_ = false;
    float maxBin01 = 0.0f;
    for (size_t b = 0u; b < kKeyLoopWaveBins; ++b) {
        const uint8_t nib = unpackKeyLoopWaveNibble(hud.keyLoopWavePacked, b);
        if (nib > 0u) {
            bins01[b] = 0.08f + 0.92f * (static_cast<float>(nib) * (1.0f / 15.0f));
            if (bins01[b] > maxBin01) {
                maxBin01 = bins01[b];
            }
            anyNonZero_ = true;
        }
    }

    const KeyLoopState st = hud.keyLoopState;
    const bool cyclic = (st != KeyLoopState::Recording);
    const float recNorm = static_cast<float>(hud.keyLoopPhaseQ8) * (1.0f / 255.0f);
    int maxRecIdx = static_cast<int>(recNorm * static_cast<float>(kKeyLoopWaveBins));
    if (maxRecIdx >= static_cast<int>(kKeyLoopWaveBins)) {
        maxRecIdx = static_cast<int>(kKeyLoopWaveBins) - 1;
    }
    for (int idx = -2; idx <= 21; ++idx) {
        const float v = sampleLoopBin01(bins01, idx, cyclic, maxRecIdx);
        nodeQ8_[static_cast<size_t>(idx + 2)] =
            static_cast<uint8_t>(clampf(v * 255.0f + 0.5f, 0.0f, 255.0f));
    }
    const int minY =
        static_cast<int>(kGraphBaselineY - clampf(maxBin01 * 1.15f, 0.0f, 1.0f) * kCurveMaxH);
    minCurveY_ = static_cast<uint8_t>((minY < 26) ? 26 : ((minY > 183) ? 183 : minY));

    gridStepPx_ = 0.0f;
    gridDrawBeats_ = 0.25f;
    if (isKeyLoopLoaded(st) && hud.keyLoopQuantPct > 0u && hud.keyLoopCycleMs > 0u) {
        const float start01 = clampf(keyLoopStartNorm01(hud), 0.0f, 1.0f);
        const float end01 = clampf(keyLoopEndNorm01(hud), start01, 1.0f);
        const float winSpanPx = (end01 - start01) * kFullSpanW;
        const float bpm = clampf(hud.effectiveClockBpm, 20.0f, 3000.0f);
        float effWindowBeats = 0.0f;
        if (hud.keyLoopClockSynced) {
            effWindowBeats =
                (static_cast<float>(hud.keyLoopCycleMs) * 0.001f) * (bpm * (1.0f / 60.0f));
        } else {
            const float takeSec = static_cast<float>(hud.keyLoopTakeMs) * 0.001f;
            const float rawTakeBeats = takeSec * (bpm * (1.0f / 60.0f));
            const float wholeTakeBeats =
                (rawTakeBeats >= 0.75f)
                    ? static_cast<float>(static_cast<uint32_t>(rawTakeBeats + 0.5f))
                    : 1.0f;
            const float speedMul =
                fastExp2((static_cast<float>(hud.keyLoopSpeedU8) - 120.0f) * (1.0f / 60.0f));
            const float span01 = (end01 > start01 + 1.0e-4f) ? (end01 - start01) : 1.0e-4f;
            effWindowBeats = (wholeTakeBeats * span01) / speedMul;
        }
        if (effWindowBeats > 0.02f && winSpanPx > 4.0f) {
            float drawBeats = 0.25f;
            float stepPx = winSpanPx * (drawBeats / effWindowBeats);
            while (stepPx < 5.5f && drawBeats < 4.0f) {
                drawBeats *= 2.0f;
                stepPx *= 2.0f;
            }
            if (stepPx >= 3.5f) {
                gridStepPx_ = stepPx;
                gridDrawBeats_ = drawBeats;
            }
        }
    }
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
        uiCv.drawSansCentered(kTypoSubtitleFont, 120, 33, topPrimary, kTypoSubtitleLum, 0);
        uiCv.drawSansCentered(kTypoFooterFont, 120, 48, "TURN SELECT FOR DIRECTION", kTypoFooterLum,
                              0);
    } else if (st == KeyLoopState::Overdub && y1 > 32 && y0 < 48) {
        uiCv.drawSansCentered(kTypoSubtitleFont, 120, kTypoTopSubtitleY,
                              "PRESS KEYS TO UPDATE LOOP", kTypoSubtitleLum, 0);
    } else if (st == KeyLoopState::Empty && y1 > 96 && y0 < 134) {
        if (control.global.masterRun) {
            uiCv.drawSansCentered(kTypoSubtitleFont, 120, 104, "PRESS ANY PRESSURE KEY TO",
                                  kTypoSubtitleLum, 0);
            uiCv.drawSansCentered(kTypoSubtitleFont, 120, 119, "START CAPTURING KEY LOOP",
                                  kTypoSubtitleLum, 0);
        } else {
            uiCv.drawSansCentered(kTypoSectionHeadingFont, 120, 99, "AUDIO IS STOPPED",
                                  kTypoSectionHeadingLum, 0);
            uiCv.drawSansCentered(kTypoSubtitleFont, 120, 119, "PRESS PLAY TO START AUDIO",
                                  kTypoSubtitleLum, 0);
        }
    }

    // 2. Canonical `GraphStyle.h` Viewport (`y = 26..183`)
    if (effVizAlpha8 >= 2u) {
        compositeCanonicalLoopGraph(y0, y1, stripHeight, lumBuf, linScratch, vizCv,
                                    control.global.masterRun, frameHud, nodeQ8_, anyNonZero_,
                                    minCurveY_, gridStepPx_, gridDrawBeats_, coProcYield);
    }

    // 3. Bottom guidance in `Empty` (1-line exit), `Recording` & `Overdub` (2-line); in `Playing`
    //    and `Paused`, `HudChrome` renders the canonical `START · SPEED · QUANTIZE · END` strip.
    if (st == KeyLoopState::Empty && y1 > 202 && y0 < 224 &&
        frameHud.knobBank == KnobBankMode::None) {
        uiCv.drawSansCentered(kTypoFooterFont, 120, kTypoFooterSingleY, "TAP REC TO EXIT",
                              kTypoFooterLum, 0);
    } else if ((st == KeyLoopState::Recording || st == KeyLoopState::Overdub) && y1 > 200 &&
               y0 < 234 && frameHud.knobBank == KnobBankMode::None) {
        const char* line1 =
            (st == KeyLoopState::Recording) ? "TAP REC TO PLAY LOOP" : "TAP REC TO EDIT LOOP";
        const char* line2 = (st == KeyLoopState::Overdub) ? "SHIFT + REC TO PAUSE, HOLD TO ERASE"
                                                          : "HOLD SHIFT + REC TO ERASE";
        uiCv.drawSansCentered(kTypoFooterFont, 120, kTypoFooterLine1Y, line1, kTypoSubtitleLum, 0);
        uiCv.drawSansCentered(kTypoFooterFont, 120, kTypoFooterLine2Y, line2, kTypoFooterLum, 0);
    }
}

} // namespace ruido
