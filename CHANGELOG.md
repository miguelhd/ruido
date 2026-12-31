# Changelog

User Guide: https://noisexrecords.com/ruido · Feedback: ruido@noisexrecords.com

## v0.9.6 (`FM-1_312`) — 2026-12-31

Adds full external MIDI CC control, a simultaneous 3-keyboard `Macro Channel` pad grid, optional `MIDI Out`, controller presets, unified screen styling, faster hardware LCD refresh rates, and zero-underrun `CIRCUIT LAB` filter streaming.

- **External MIDI CC & `Macro Channel` map (`GLOBAL CONFIG -> MIDI`):** Play melodic notes on `Main Channel` (`OMNI` default) while controlling all synth parameters, `LFO A1–B4`, `360°` scene morphing, and 24 console/scene/looper/`SHIFT` switches via MIDI CC and Program Change, plus all 60 pressure effects across `LIVE MIXER`, `CIRCUIT LAB`, and `RHYTHM LAB` simultaneously on `Macro Channel` (`CH 16` default, `Notes 36–99` polyphonic-aftertouch grid and `CC 36–99` macro overlays with `650 ms` `CLEAR MACROS` reset).
- **`PICKUP` soft-takeover, screen peek & `MIDI Out`:** External continuous CCs default to `PICKUP` soft-takeover (`JUMP` optional), waking the edited parameter's screen for `2.2 s` with a pickup position indicator before returning to any open page. Optional `MIDI Out = ON` transmits local FM-1 knob changes over USB-C for DAW automation and endless encoders. Includes preset files (`docs/assets/midi/`) for Novation Launch Control / XL, Launchpad X / Mini MK3, Launchkey Mini MK3, Midi Fighter Twister, and Korg nanoKONTROL2.
- **Screen polish & navigation updates:** Standardized screen typography and graph fills, replaced `DRIFT` with a 4-lane Tuner deviation chart, added `1 / 8` – `8 / 8` pagination to `LFO A1–B4`, restored latched-page step counters `1.5 s` after turning a knob, suppressed oscilloscope bleed during screen transitions, and updated the `AUTO RUIDO PATCH` D20 resting geometry and spin coasting.
- **Faster LCD refresh & zero-underrun `CIRCUIT LAB` holds:** Prebaked Flash lookup tables and per-frame geometry caches speed up `EDIT PAN`, `AUTO RUIDO PATCH`, `FILTER`, `LFO`, `EDIT LEVELS`, and `REC KEY LOOP` on hardware, while cross-block dual-core filter streaming prevents audio dropouts under heavy multi-pad `CIRCUIT LAB` holds.

## v0.9.5 (`FM-1_312`) — 2026-12-21

Adds the `REC` keybed pressure looper, live knob tweaking with persistent undo on `ARP`, and MIDI improvements.

- **Keybed pressure looper (`REC`):** Tap `REC` and press any of the 20 pressure keys across `LIVE MIXER`, `CIRCUIT LAB`, or `RHYTHM LAB` to capture up to 20 seconds of pressure performance and loop it hands-free with live keybed LED playback. Trim start and end points, adjust speed, groove quantize, and direction (`FORWARD`, `REVERSE`, `BOUNCE`), tap `REC` while playing to update keys live, or use `SHIFT + REC` to pause, resume, or hold to erase.
- **Direct `ARP` tweaking & persistent undo:** Turning `KNOB 1-4` or `ALGORITHM` on `AUTO RUIDO PATCH` now immediately adjusts the sound and exits the screen while keeping `SHIFT + ARP` undo available from anywhere until you load or save a Scene or reset the patch.
- **Cleaner `ARP` audio on hardware:** Eliminated audio static and dropouts on complex generated patches.
- **MIDI & clock improvements (`SEQ`):** `MIDI` now defaults to `CHORD GATE` with a `CLOCK ONLY` option to ignore incoming notes while staying clock-synced, a punchier note envelope, a clearer 4-track grid, and `TAP` key beat blinking across all 3 keyboards when external MIDI Clock is connected.

## v0.9.4 (`FM-1_312`) — 2026-12-16

- **Restored `LIVE MIXER` 42-LED feedback:** All 8 top black keys and all 3 bottom white-key banks (`FILTER 1-4`, `OCTAVE 5-8`, `DUTY 9-12`) now animate across keys, black row, and panel buttons with LIFO chord selection and `100%` held-key pinning while preserving `MUTE 1-4`, `LATCH`, and `SHIFT` console LEDs.

## v0.9.3 (`FM-1_312`) — 2026-12-16

- **Fixed spurious `ARP` die spin on entry:** Opening `AUTO RUIDO PATCH` after previous rolls no longer triggers an unintended spin animation; the die rests at `ORIGINAL` and only spins when rolling a new patch or stepping back with `SHIFT + ARP`.

## v0.9.2 (`FM-1_312`) — 2026-12-16

- **Removed redundant page-indicator dots:** Removed the 3-dot indicators below the titles on `SAVE SCENE` (`1 / 3` - `3 / 3`) and `SELECT KEYBOARD` (`1 / 3` - `3 / 3`).

## v0.9.1 (`FM-1_312`) — 2026-12-16

- **Random Patch Generator (`ARP`):** Tap `ARP` to open `AUTO RUIDO PATCH` and roll curated 4-oscillator patches on a tumbling 3D D20 die, with up to 12 steps of `SHIFT + ARP` undo back to `ORIGINAL`.
- **Whole-Hz `Standard` oscillator tuning:** `KNOB 1-4` now step cleanly along exact whole-number Hz detents (`1 Hz - 20 kHz`) in `Standard` gear while keeping continuous sub-Hz and micro-detune resolution on `FINE` (`OCT-`) and `COARSE` (`OCT+`).
- **Audio-off standby dimming & header polish:** Stopping audio with `PLAY/STOP` now dims active screen visualizations while keeping headers and utility screens legible; refined `SAVE / DELETE / INIT SCENE` (`1 / 3` - `3 / 3`), `SELECT KEYBOARD` (`1 / 3`), and `MIDI` headers.

## v0.9.0 (`FM-1_312`) — 2026-12-07

- **Play Ruido over MIDI (TRS & USB-C):** Five MIDI note modes on `SEQ` (`4-CH GATE`, `CHORD DRONE`, `CHORD GATE`, `POLY HOCKET`, `PING 1-4`) with matched loudness parity and CC control over tail (`CC 72`), filter darkening (`CC 74`), resonance (`CC 71`), and rail coupling (`CC 70`).
- **New `SEQ` (`MIDI`) Screen:** 4-track `OSC 1-4` note monitor with live note names, incoming BPM, and direct controls for `TAIL`, `CH`, `CLOCK`, and `RUN/STOP`.
- **24-PPQN MIDI Clock Phase-Lock:** `RHYTHM LAB` and `TAP` stay beat-locked to external hardware clocks.
- **Exact LFO Rates & Mixer Ergonomics:** Decade-aligned integer-milliHz LFO rate stepping across `FINE`, `STANDARD`, and `COARSE` (#1), smooth fade-in unmute when turning `LEVEL` clockwise from `0%`, and `LATCHING` default `Mute Mode`.

## v0.8.2 (`FM-1_312`) — 2026-12-01

- **Consistent `EDIT` navigation (`LEVEL <-> PAN`):** Turning `SELECT` on `EDIT` steps between `LEVEL` and `PAN`; `Output Routing` (`STEREO` / `MONO`) is configured in `GLOBAL CONFIG`.

## v0.8.1 (`FM-1_312`) — 2026-12-01

- **Display calibration & DMA coherency:** Full factory `ST7789V` panel init and explicit `SPI1` D-Cache writeback/invalidation.
- **Hotter analog output (+6 dB):** Full 24-bit DAC scale on 3.5 mm TRS output (USB-C digital audio level unchanged).
- **Hardened USB-C audio & serial ID:** `1024`-frame single-servo USB audio buffer, Audio-first USB descriptors, improved `SETUP` stall handling, and per-unit flash-UID USB `iSerialNumber`.
- **Safer OTA & recovery:** `PA2` `/OE` fix for power-on `Hold OCT-` rescue, first-sector-last OTA commit, `12 MHz` updater SPI clock, and SPI flash timeout reset recovery.

## v0.8.0 (`FM-1_312`) — 2026-11-25

- **Upgraded synthesis & filters:** Added `6.5 kHz` passive RC output pole, recalibrated MS-20 self-oscillation to `50%` resonance with high-frequency OTA roll-off, and eliminated overdrive/filter transition clicks and dual-core underruns.
- **`INIT SCENE` & multi-control HUD feedback:** Added single-slot `INIT SCENE` (`3 / 3` on `SAVE`), simultaneous multi-knob/multi-key column spotlighting, `FINE` / `COARSE` / `LATCH` center capsules, and 6-detent factory reset confirmation.

## v0.7.3 (`FM-1_312`) — 2026-11-23

- Improved keybed LED feedback during scene morphs, added firmware version to the boot screen, and added `noisexrecords.com/ruido` to `About`.

## v0.7.2 (`FM-1_312`) — 2026-11-20

- Silent power-on (`PLAY` green LED lit until `PLAY/STOP` is pressed), `SHIFT` label on `SEL` keyboard maps, clarified `SAVE` / `DELETE` labels, and initial web User Guide.

## v0.7.1 (`FM-1_312`) — 2026-11-17

- Updated Firmware Hub metadata (`fmhub.json`), hero screenshot, and product documentation.

## v0.7.0 (`FM-1_312`) — 2026-11-16

- Initial Firmware Hub release (`FM-1_312`) with 4 factory scenes, 3 pressure-sensitive keyboards (`LIVE MIXER`, `CIRCUIT LAB`, `RHYTHM LAB`), `SHIFT` layer, `360°` scene morphing, `SAVE` / `DELETE` scene manager, `Clean Init` reset, and visual/LED freeze when stopped.
