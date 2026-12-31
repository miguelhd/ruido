# Ruido — Technical & Hardware Architecture

## 1. Target Hardware Profile (`M-VAVE FM-1`)

| Subsystem | Hardware Component | Key Constraints & Notes |
| :--- | :--- | :--- |
| **SoC** | Zhuhai JieLi **AC791N** (`WL82`) | Dual-core 32-bit `pi32v2` @ `240–320 MHz`, single-precision hardware FPU (`-mcpu=r3 -mfprev1`, strict IEEE-754 `-fno-math-errno -ffp-contract=off`, never `-ffast-math`) |
| **SRAM** | **~578 KB internal SRAM** | Hosts `Core 1` `.c1_text` DSP code + `.rodata` (`68.9 KiB` @ `0x01C0E000`, `0` XIP refs), cache-line-isolated `.pool` arenas (`225.2 KiB` for audio ring, filter co-processor, UI/controller state), and `.data+.bss` (`18.9 KiB`) |
| **Flash** | **1 MB XIP NOR Flash** (`0x02000000`; `P25Q80` & `UC25HQ80`) | `Core 0` XIP app (`454.6 KiB`, `80.0%` of `567.9 KiB` `APP_SLOT`; `599.9 KiB < 600 KiB` `.fwsc`), plus append-only CRC-32 `USR` NVS (`0xF4000–0xF9FFF` for `Scenes 1–4`, `GLOBAL CONFIG`, and `LIVE` scratchpad) |
| **Audio I/O** | **`44,118 Hz` stereo, `64`-frame blocks** | `~1.45 ms` block budget paced by `ALNK0` I2S `24 MHz` crystal DMA (`±1.45f` headroom + 1-LSB TPDF dither shifted `<< 8` to 24-bit analog DAC scale). Stereo 3.5 mm TRS out, auto-muting internal speaker, plus `1024`-frame Hermite-interpolated USB-C digital stereo audio (`44.1 / 48 kHz`) |
| **Display** | **1.54" `240x240` RGB565 TFT (`ST7789V`)** | Factory M-VAVE gamma/VCOM calibration over `30 MHz` `SPI1` (`12 MHz` in updater), `~25–29 FPS` via non-blocking ping-pong `240x16` strip DMA with explicit D-Cache writeback/invalidation |
| **Controls** | **`1` analog pot + `7` endless encoders + `14` buttons + `27` keys** | Left: `MASTER` pot (`PB6`), `SELECT`, `PRESETS`, `ALGORITHM`, `OCT-`/`OCT+`; Right: `KNOB 1–4` + `2x6` button matrix; Bottom: `11` black + `16` white silicone keys (`F3–G5`) |
| **Pressure** | **Carbon-pill `SARADC` resistance sensing** | Matrix rows `PA7`/`PA8` (`SARADC` ch 0 & 1) across the left `20` keys (`F3..C5`, digital fallback on right `7` switches) yield continuous `[0..1]` per-key pressure |
| **LEDs** | **`42` physical LED channels** | Multiplexed `2 × 74HC595` scan at `909.1 Hz` via staggered-phase multi-tier (`2 µs / 4 µs / 95 µs`) 1st-order `ΔΣ` modulation: 27 white key LEDs, 12 white button LEDs, split Green `PLAY` + Red `STOP`, and Red `REC` |
| **MIDI & HAL** | **`Felucca` / `zvenson/dinghy` (`GPL-3.0-only`)** | Bare-metal HAL in `platforms/fm1/` (`0` JieLi BLE/RTOS blobs): `Hold OCT-` USB rescue, power-loss-safe OTA, USB-C Audio/MIDI (with flash-UID `iSerialNumber` and local-panel `MIDI Out`), and `3.5 mm TRS` MIDI IN (`PH8` UART1 DMA, `24 MHz` `TIMER4`-timestamped `24 PPQN` clock) |

> **3.5 mm Output Routing:** The 3.5 mm output is an AC-coupled (`~1–2 Vpp`) **stereo TRS** headphone/line driver. Always use a **3.5 mm TRS stereo breakout** rather than a mono TS cable (which shorts the Right ring to ground).

### 1.1 FM-1 1 MB SPI NOR Flash Map, Two-Stage OTA & Anti-Brick Safety Rules

The FM-1 has no separate factory USB DFU partition outside the application—USB firmware updates are served by the firmware itself. Respecting flash boundaries, dual-core bus quiescing, and early boot order is mandatory:

| Physical SPI Flash Offset | Size / Mapping | Role & Hardware Safety Rule |
| :--- | :--- | :--- |
| **`0x00000 – 0x03FFF`** | `16 KB` (Boot Head / U-Boot) | **Strictly off-limits.** Overwriting `< 0x4000` causes a hard brick requiring external RP2040 `D+`/`D-` hardware recovery. |
| **`0x04000 – 0xDFFFF`** | `567.9 KB` `APP_SLOT` (`0x02000120` XIP) | **Application XIP region (`ruido.bin`).** Linked at `_start = 0x02000120`. Portable `src/` emits standard `.text`/`.rodata`/`.bss` with zero custom section attributes. |
| **`0xE0000 – 0xE9FFF`** | `40 KB` (`19.75 KB` `OTA_MAX_BYTES` + `OTA_RES`) | **Two-stage USB-MIDI OTA staging (`ota.bin` / `loader.bin` @ `0x01C0A800` SRAM).** Stage 1 verifies the `.fwsc` package, writes `loader.bin` (`~10.9 KiB`) to `0xE0000`, and jumps to SRAM so Stage 2 programs `0x04000–0xDFFFF` (committing `0x04000` last with CRC-16 readback). |
| **`0xEA000 – 0xFBFFF`** | `72 KB` (`USR` NVS; `0xF4000–0xF9FFF` active) | **Append-only CRC-32 journaled storage (`Scenes 1–4`, `GLOBAL CONFIG`, `LIVE` scratchpad).** Accessed on `Core 0` via page writes with zero live `4 KiB` sector erases while audio runs. |
| **`0xFC000 – 0xFFFFF`** | `16 KB` (System Tail) | **Reserved SoC / calibration tail.** Never written by application code. |

1. **Power-On `Hold OCT-` USB Rescue (`0` `.init_array` Constructors):** At power-on, `OCT-` (or `bootguard.failed >= 2`) is checked *before* `app_main()` runs to enter a single-core USB-MIDI rescue updater. `src/` and `platforms/fm1/` enforce `-Wglobal-constructors -Wexit-time-destructors` under `-Werror`; C++ engine objects are constructed in `.pool` SRAM via placement `new` strictly *after* rescue clears.
2. **Dual Flash JEDEC Support (`P25Q80` `0x856014` + `UC25HQ80` `0xB36014`):** Both `loader.bin` and `ruido.bin` must recognize both `1 MiB` SPI NOR JEDEC IDs (`14 60 85 00` and `14 60 b3 00`, verified by `build_fm1.py`).
3. **`.fwsc` & `ota.bin` (`loader.bin`) Size Ceiling:** `fm1pkg_make.ufw()` packs a fixed `588 KiB` `flash.bin` payload plus `1,044 B` headers plus `ota.bin` (`11,154 B`), so total `.fwsc` size (`614,310 B` vs `< 614,400 B` ceiling) is governed by `loader.bin` (`<= 11,243 B`, `89 B` margin).
4. **Live USB OTA / U-Boot DFU Quiescing:** Before entering `ota_session()` or Mask-ROM DFU (`0x01E00004`), `Core 0` must flush pending NVS writes, park and halt `Core 1` (`SYS_CON` `0x01EEE004`: set bit 1, clear bit 3), disarm shared `JL_DBG` / `EMU` traps (`0x01EEE240..0x01EEF1A4`), drain `SPI1` LCD DMA, and zero `ALNK0` I2S DMA buffers.
5. **Core 1 `.c1_text` SRAM Isolation & NVS Flash-Hold Handshake:** `Core 1` (`0x01C0E000..0x01C1FFFF`) runs with `0` XIP references, `0` `idle` instructions, and `0` `lockset` / `__sync_*` calls. Cold-boot NVS restore/compaction runs *before* `Core 1` boots, and live NVS page writes bracket with `ruido_fm1_flash_hold_begin`/`end` so `Core 1` spins in SRAM during flash programming.
6. **`-Os` USB SIE Timing, Rail Step-Up & Fault Fallback:** Keep `platform.c` and `usb.c` at `-Os` to preserve USB SIE register timing; step `VDC14` (`1.60 V`) and `SYSVDD` (`1.38 V`) up at `100 µs`/step before SRAM/NVS/Core 1 init; and keep the 2-strike `bootguard` + `Core 1` SRAM POST fallback to Solo `Core 0` mode.
7. **Mandatory 6-Gate `fm1-emu` Verification:** Every `.fwsc` build (`make fm1-check`) must pass static audits and all 6 `joakimeriksson/fm1-emu` gates (`Timed LCD + Audio`, `Panel + SARADC + MIDI`, `3-Boot USR NVS`, `Flaky-C1 Survival`, `Hold OCT- Rescue`, `Live All-Modes Stress`) before physical flashing.

---

## 2. Dual-Core Execution Model

Real-time DSP (`Core 1`, executing from internal `.c1_text` SRAM) and UI/control scanning (`Core 0`, executing from XIP Flash and co-processing ZDF filter spans between LCD DMA slices) communicate solely through D-Cache-coherent lock-free triple buffers and SPSC rings:

```text
┌─────────────────────────────────────────────┐       Uncached         ┌─────────────────────────────────────────────┐
│        CORE 0 (UI & I/O — XIP Flash)        │    Lock-Free Bus       │      CORE 1 (Hard Real-Time DSP — SRAM)     │
│                                             │ ─────────────────────> │                                             │
│ • GPIO + Settled PA7/PA8 SARADC Pressure    │                        │ • ALNK0 24 MHz Crystal DMA Master Clock     │
│ • 7x Encoder Quadrature + 3-Gear Rate Scale │    Uncached SPSC +     │ • 44.118 kHz Modulation: 8x Dual Voice LFOs │
│ • 2x 74HC595 42-Ch Gamma/ΔΣ LED Multiplexer │  LFO/Gate Telemetry    │ • 4x Oversampled Domain (176,472 Hz):       │
│ • 240x16 Ping-Pong Scanline Strip Renderer  │ <───────────────────── │   - 4x Schmitt PolyBLEP + Rail Coupling     │
│ • LCD_IDLE SPI1 DMA + Inter-Slice ZDF Assist│                        │   - 8x Nodal ZDF MS-20 (HPF -> LPF)         │
│ • Circular Scene Morph & Journaled Flash NVS│                        │ • Bus Sag + FIR + 1-LSB TPDF 16-Bit DAC Out │
└─────────────────────────────────────────────┘                        └─────────────────────────────────────────────┘
```

---

## 3. DSP Pipeline (`src/dsp/`)

All synthesis and nonlinear filtering run at **`4x` oversampling (`176,472 Hz`)** in single-precision `float` before decimating once to `44,118 Hz`.

### 3.1 Schmitt-Trigger Oscillator Bank (`4` Voices, `0.05 Hz – 20 kHz`, `5–95%` Duty)
1. **Band-Limited Asymmetric Pulse Generation:** 32-bit unsigned integer phase accumulators (`41 µHz` resolution, Nyquist minimum-duty guard) use piecewise high/low phase slopes for pitch-invariant `5–95%` PWM and 4-point Integrated Cubic B-Spline PolyBLEP transitions (`< -108.5 dBc` alias floor `< 20 kHz`).
2. **RC Coupling (`1.5 Hz`) & Output Pole (`6.5 kHz`):** A `1.5 Hz` high-pass roof sag removes DC while preserving sub-bass weight, paired with a `6.5 kHz` passive RC pole that softens multi-oscillator coincidence spikes.
3. **`1/f` Thermal Drift (`0–100%`):** Per-voice dual-pole filtered random walk scaled from `0%` (`0.00 cents`) through `10%` default (`~±2.2 cents`) to `100%` (`~±120 cents`).
4. **Shared Power-Rail Coupling (`ALGORITHM`):** `0–45%` injects `CD40106` switching pulses into a shared `Vdd` sag bus; `45–100%` adds starved-rail phase pull, neighbor duty skew, and band-limited hard sync in the upper `14%` threshold window.

### 3.2 Per-Voice MS-20 Dual ZDF Filter (`8` Nodal Stages, `2 Hz – 28 kHz`) & Pre-Filter Overdrive
Each oscillator feeds an asymmetric **pre-filter overdrive (`1.0x–4.5x`, `LEVEL` `70–100%`) -> 2-pole Sallen-Key HPF -> 2-pole Sallen-Key LPF**:
- **Capacitive Nodal Topology:** Capacitive series `HPF` input (`-156 dB` DC rejection) with clickless linear AC-coupling when parked (`2.0 Hz`, `0%` resonance) under overdrive, feeding a differential-sensing `LPF` limiter that prevents bass quenching during dual `HPF + LPF` self-oscillation.
- **`Rev 2 -> Korg35` Resonance Staging:** `0–49%` stays below self-oscillation, `50–60%` enters `LM13600` OTA + `1S1588` sine self-oscillation (`<= 0.7%` pitch error through `8 kHz`), and `60–100%` transitions into asymmetric `Korg35` feedback clipping with an `8.2–12.2 kHz` OTA gain-bandwidth roll-off.
- **Analytical 1D Solver:** Reduces nonlinearities per stage to a 1D scalar root with Nyquist loop-gain bounding and paired 2-tick `pi32v2` ZDF secant stepping across cache-line-isolated `64 B` filter states.

### 3.3 Dual Per-Voice LFO Bank (`8` LFOs: `LFO A/B OSC 1..4`, `0.01 Hz – 2,000 Hz`)
Each voice owns two modulation oscillators stepped at `44,118 Hz` with `4x` sub-sample pitch and PWM interpolation into the `176,472 Hz` oscillator bank:
- **`LFO B -> LFO A` Cross-Modulation:** `LFO B` evaluates before `LFO A` for zero-delay modulation of `A RATE` (`±6 oct`) and `A DEPTH`. 32-bit phase accumulators (`~10.3 µHz` resolution) initialize at `45°` phase offsets with `1%` capacitor tolerances.
- **Continuous Shape Morph (`0–100%`):** Morphs across `Sine -> Triangle -> Sawtooth -> Slewed Square -> Smooth Cubic B-Spline Random`.
- **Clickless Target Crossfade:** Crossfades (`~12.5 ms` tau) across `FREQ`, `DUTY`, `LPF`, `LP RES`, `HPF`, `HP RES`, `LEVEL`, and `PAN` (plus `A RATE` and `A DEPTH` on `LFO B`), stacking additively when `A` and `B` share a target.

### 3.4 Mixing, Parameter Smoothing & Polyphase Decimation
- **2-Pole Critically-Damped Smoothers:** Logarithmic frequency controls (`freq`, `HPF`/`LPF`, `LFO` rates) and linear controls use `14 ms`/pole critically-damped cascades (`0%` overshoot); keybed filter/LPG pads use an asymmetric vactrol smoother (`4.5 ms` attack / `26 ms` release).
- **Master Bus & Decimation:** Soft-knee stereo summing bus followed by two cascaded 2x linear-phase symmetric polyphase half-band FIR decimators (`> 87 dB` stopband rejection to `20 kHz`, `0°` phase dispersion) and a post-FIR `±1.45f` DAC safety ceiling.

### 3.5 Target Cycle Budget (`fm1-emu` & `FM-1_312` Dual-Core)
Available budget per `44.118 kHz` stereo frame: `~5,013` cycles (`~221.2 MHz` stock silicon) to `5,442` cycles (`240 MHz`).
- **`Core 0` `ALNK0` `256`-Frame DMA ISR:** `~11.4` insns/frame (`0.21%` @ `240 MHz`) draining the 32-block (`46.4 ms`) SPSC audio ring (`0` underruns).
- **Dual-Core Idle:** `~2,032` insns/frame (`37.3%` @ `240 MHz`, `28.0%` @ `320 MHz`).
- **Dual-Core Full Stress (`4` voices `HPF+LPF` ZDF self-oscillation + overdrive + `8` LFOs, cross-block work-stealing filter co-processor):** `~3,892` insns/frame (`71.5%` @ `240 MHz`, `53.6%` @ `320 MHz`).

---

## 4. `SARADC` Pressure & `240x16` Scanline Strip UI (`src/ui/`)

- **Carbon-Pill Pressure Scanning (`Core 0`):** Between digital matrix scans, `Core 0` reads `SARADC` channels on rows `PA7`/`PA8` with GPIO settling delays, mapping conductive pill resistance through a 5-level sensitivity curve into `[0..1]` per-key pressure (matched in `platforms/sim/` via pointer drag/wheel and MIDI Aftertouch).
- **Zero-Framebuffer Strip Compositor:** Two `240x16` RGB565 ping-pong buffers (`15.36 KB`) plus `123.90 KB` static renderer state replace a `115.2 KB` full-frame buffer. `Core 0` prepares per-frame trigger lock, cached strand/curve/3D geometry, and a `60x60` separable bloom grid once per frame, then rasterizes stateless `<= 8`-row slices (`5.76 KB` stack) in linear photon space using XIP Flash lookup tables (`0 B` SRAM for fonts and gradient/tonemap LUTs).
- **Triggered 4-Voice Scope & Neutral Monochrome Dithering:** `Core 1` delays post-filter per-voice taps by `36` frames to match FIR group delay; `Core 0` locks onto sub-sample rising zero-crossings and multi-cycle harmonic super-periods across a `4096`-sample (`~93 ms`) ring, transitions between active overlays over `150 ms`, and outputs neutral monochrome RGB565 with `4x4` ordered Bayer dithering (`~496` effective gray shades) in native target endianness.

---

## 5. Layer Isolation & Cross-Platform Portability (`src/` <-> `platforms/`)

Handwritten source files in `src/` and `platforms/` are capped at `<= 700` lines and structured as an acyclic DAG (`src/core` <- `src/dsp` and `src/core` <- `src/ui`, zero cross-includes between `dsp` and `ui`, enforced by `tools/check_hygiene.py`):

- **`src/core/` (`RuidoController = 30.15 KB`):** Lock-free shared buses, page/encoder/modifier state machines, 3-model `KeyboardEngine`, 20-pad `60 Hz` `GestureLooper`, 4-slot `128 B` CRC-32 `SnapshotBank` & `360°` morphing, `AutoPatch` generator + 12-step undo, 6-mode `MidiNoteEngine`, external MIDI CC/Pickup/Macro/Out engines + `24 PPQN` clock PLL, zero-`libm` math helpers, and 42-channel LED engine.
- **`src/dsp/` (`DroneEngine = 45.44 KB`):** `4x` oversampled Schmitt oscillator bank, 8-slot per-voice LFO bank, dual MS-20 nodal ZDF filters, cross-block dual-core filter co-processor, master summing bus, and polyphase half-band FIR decimator.
- **`src/ui/` (`ScopeHudRenderer = 123.90 KB`):** `240x16` scanline compositor, boot intro, 4-voice triggered CRT scope, parameter graphs (`FILTER`, `LFO`, `LEVEL`, `DUTY`, `DRIFT`, `PAN`, `RAIL COUPLING`), `SEQ` MIDI monitor, `REC` key-loop editor, `ARP` D20 view, `SEL`/`SHIFT`/`SAVE` keybed views, `GLOBAL CONFIG`/`MIDI CONFIG` menus, and baked `HelveticaNeue` ROM typography.

```text
          ┌───────────────────────────────────────────┐
          │     Portable Modular Engine (src/)        │
          │  • src/dsp/  DroneEngine (45.44 KB)       │
          │  • src/ui/   ScopeHudRenderer (123.90 KB) │
          │  • src/core/ RuidoController (30.15 KB)   │
          └────────────────────┬──────────────────────┘
                               │  Pure C++17 Structs (Zero OS/SDK Headers)
             ┌─────────────────┴─────────────────┐
             ▼                                   ▼
┌──────────────────────────┐       ┌──────────────────────────┐
│     platforms/sim/       │       │     platforms/fm1/       │
│ • WebAudio / CoreAudio   │       │ • Felucca / Dinghy HAL   │
│ • FM-1 Front-Panel UI    │       │ • fm1_cpu1 Core 1 SRAM   │
│ • WebMIDI + SysEx Tools  │       │ • ALNK0 + TPDF + USB Aud │
│ • Bit-Exact 240x240 LCD  │       │ • LCD_IDLE DMA + ΔΣ LEDs │
└──────────────────────────┘       └──────────────────────────┘
```
