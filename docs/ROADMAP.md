# Ruido — Development Roadmap

## Milestone 0: Workspace & Architecture Baseline *(Complete)*
- [x] Standalone repository structure (`src/`, `platforms/`, `tests/`, `docs/`), C++17 formatting and layer-isolation checks (`AGENTS.md`, `tools/check_hygiene.py`), and baseline hardware/DSP architecture specs.

## Milestone 1: Core DSP Engine & Headless Verification (`src/dsp/`, `tests/`) *(Complete)*
- [x] Lock-free parameter buses and critically-damped / vactrol per-sample smoothers (`src/core/`).
- [x] `4x` oversampled (`176.47 kHz`) Schmitt-trigger oscillator bank (`0.05 Hz – 20 kHz`, `5–95%` PWM duty, 4-pt Cubic B-Spline PolyBLEP, RC coupling/output poles, `0–100%` `1/f` drift, shared power-rail coupling).
- [x] Per-oscillator MS-20 (`HPF -> LPF`, `2 Hz – 28 kHz`) nodal ZDF Sallen-Key filters with pre-filter overdrive (`1.0x–4.5x`), equal-power stereo panning, nonlinear master bus, and cascaded polyphase half-band FIR `4x -> 1x` decimator (`< -108.5 dBc` alias floor, `0` NaNs/denormals).

## Milestone 2: macOS & WebAssembly Simulator (`platforms/sim/`, `src/ui/`) *(Complete)*
- [x] Zero-framebuffer `240x16` RGB565 scanline strip compositor, triggered 4-voice monochrome CRT oscilloscope, parameter overlays, and 42-channel varibright LED engine.
- [x] Freestanding zero-`libm` WebAssembly + WebAudio front-panel simulator (`make serve`) and native macOS `CoreAudio` runner (`ruido_sim_macos`), verified by unit, UBSan, and V8 Wasm tests.

## Milestone 3: Dual Per-Voice LFOs, 3-Model Keybed & Scenes *(Complete)*
- [x] 8-slot per-voice LFO bank (`LFO A/B OSC 1..4`, `0.01–2,000 Hz`, stepless shape morph, `LFO B -> LFO A` cross-modulation) and `GLOBAL CONFIG` menu.
- [x] Three swappable pressure-sensitive keybed layouts (`1/3 LIVE MIXER`, `2/3 CIRCUIT LAB`, `3/3 RHYTHM LAB`), transport-agnostic `24 PPQN` MIDI Clock PLL, and 4-slot `128-byte` CRC-32 Scene bank with `360°` circular morphing.

## Milestone 4: M-VAVE FM-1 Firmware Target & Hardware Bring-Up (`platforms/fm1/`) *(Complete)*
- [x] **Gate 4.1 — Toolchain & Anti-Brick Audit:** Reproducible `linux/amd64` `pi32v2` Clang + `fm1-emu` Docker build (`-mcpu=r3 -mfprev1`, `0` soft-float, `0` global constructors, power-on `Hold OCT-` USB rescue).
- [x] **Gate 4.2 — Dual-Core SRAM DSP & Audio I/O:** `Core 1` `.c1_text` internal SRAM execution, lock-free ZDF filter work-stealing co-processor, `ALNK0` `24 MHz` crystal DMA + 16-bit TPDF dither, `44.1 / 48 kHz` USB-C UAC1 Hermite drift compensation, and `Core 1` fault fallback.
- [x] **Gate 4.3 — Scanline DMA, `SARADC` Pressure, LEDs, Wired MIDI & `USR` NVS:** `30 MHz` `SPI1` strip DMA, settled `PA7`/`PA8` `SARADC` pressure across 20 keys, `909.1 Hz` `ΔΣ` `74HC595` LED modulation, `3.5 mm TRS` + `USB-C` MIDI input, and dual-JEDEC (`P25Q80` + `UC25HQ80`) `USR` NVS persistence.
- [x] **Gate 4.4 — Hardware Sign-Off & `v0.7.0–v0.8.0` Release (`FM-1_312`):** `20 + 7` analog/digital keybed split, 5-level `Key Sensitivity`, erase-free append-only NVS tail journals, L1 D-Cache coherency, passive `6.5 kHz` RC pole + calibrated `50%` MS-20 self-oscillation, 3-step `SAVE / DELETE / INIT` scene manager, universal `SHIFT` layer, silent power-on + `PLAY/STOP` visual/LED freeze, and zero-underrun silicon verification.

## Milestone 5: Hardware Hardening, Modular MIDI Note Modes & `ARP` (`v0.8.1 – v0.9.4`) *(Complete)*
- [x] **Hardware, OTA & Navigation Hardening (`v0.8.1 – v0.8.2`):** Factory `ST7789V` panel calibration, `+6 dB` 24-bit TRS output scale, `1024`-frame single-servo USB audio + per-unit flash-UID `iSerialNumber`, `PA2` `/OE` rescue fix, first-sector-last power-loss-safe OTA, and consistent `SELECT` (`LEVEL <-> PAN`) stepping on `EDIT`.
- [x] **Modular MIDI Modes & `SEQ` Monitor (`v0.9.0`):** Five TRS/USB-C play modes (`4-CH GATE`, `CHORD DRONE`, `CHORD GATE`, `POLY HOCKET`, `PING 1-4`) with vactrol LPG loudness parity, 24-PPQN beat phase-lock, live 4-track `SEQ` note monitor, smooth `LEVEL` unmute from `0%`, and integer-milliHz LFO rate stepping.
- [x] **`AUTO RUIDO PATCH` & Whole-Hz Tuning (`v0.9.1 – v0.9.4`):** D20 random patch generator (`ARP`) with 12-step `SHIFT + ARP` undo, reversible whole-Hz `Standard` frequency detents, audio-off standby dimming, and restored 42-LED `LIVE MIXER` feedback.

## Milestone 6: Key Looper, External MIDI Control & `v1.0.0` Sign-Off (`v0.9.5 – v1.0.0`)
- [x] **20-Pad Pressure Looper (`REC`, `v0.9.5`):** `60 Hz` `20 s` `REC KEY LOOP` / `REDO KEY LOOP` across all 3 keyboards (`START`, `SPEED`, `1/16`-note `QUANTIZE`, `END`, `FORWARD / REVERSE / BOUNCE`, `SHIFT + REC` pause/erase), `CLOCK ONLY` MIDI mode + `TAP` external clock pulse, and immediate `ARP` knob tweaking with persistent undo.
- [x] **External MIDI CC/Macro Map, Visual Unification & `Core 0` Acceleration (`v0.9.6 beta`, `#2`):** `GLOBAL CONFIG -> MIDI` submenu (`Main Channel`, `Macro Channel` `CH 16`, `CC Mode` `PICKUP`/`JUMP`, `MIDI Out` `OFF`/`ON`), collision-safe Synth Patch CCs + 24 console switches, simultaneous 3-keyboard `8x8` polyphonic-aftertouch grid (`Notes 36–99` + `CC 36–99`), 22 hardware controller presets (`docs/assets/midi/`) + WebMIDI SysEx flasher (`midi-test.html`), unified screen typography/fills, Tuner `DRIFT` chart, face-up D20 coasting, XIP LUT + frame-cached LCD rendering, and cross-block dual-core ZDF filter streaming.
- [ ] **Onboard `AC791N` Wireless BLE-MIDI (`HOST` + `DEVICE`):** Clean-room dual-role Bluetooth LE MIDI supporting `DEVICE` (peripheral for macOS, iOS, Windows, Android) and `HOST` (central direct pairing to wireless controllers/sequencers without a USB host box) with radio mode control in `GLOBAL CONFIG`.
- [ ] **`v1.0.0` Hardware Soak & Release Sign-Off:** Long-run physical FM-1 stability check (NVS power cycles, USB-C DAW audio/MIDI, TRS MIDI, BLE-MIDI, `Hold OCT-` rescue) and final User Guide (`noisexrecords.com/ruido`) + repository documentation alignment.

## Post-`v1.0` (`v1.x+`)
- [ ] **Bidirectional MIDI Mode for Novation Controllers:** Optional two-way LED feedback for Novation controllers over USB or Bluetooth MIDI.
