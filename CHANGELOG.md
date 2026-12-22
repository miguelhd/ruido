# Changelog

## v0.9.5 (`FM-1_312`) — 2026-12-21

Adds the `REC` keybed pressure looper, live knob tweaking with persistent undo on `ARP`, and MIDI improvements.

- **Keybed pressure looper (`REC`):** Tap `REC` and press any of the 20 pressure keys across `LIVE MIXER`, `CIRCUIT LAB`, or `RHYTHM LAB` to capture up to 20 seconds of pressure performance and loop it hands-free with live keybed LED playback. Trim start and end points, adjust speed, groove quantize, and direction (`FORWARD`, `REVERSE`, `BOUNCE`), tap `REC` while playing to update keys live, or use `SHIFT + REC` to pause, resume, or hold to erase.
- **Direct `ARP` tweaking & persistent undo:** Turning `KNOB 1-4` or `ALGORITHM` on `AUTO RUIDO PATCH` now immediately adjusts the sound and exits the screen while keeping `SHIFT + ARP` undo available from anywhere until you load or save a Scene or reset the patch.
- **Cleaner `ARP` audio on hardware:** Eliminated audio static and dropouts on complex generated patches.
- **MIDI & clock improvements (`SEQ`):** `MIDI` now defaults to `CHORD GATE` with a `CLOCK ONLY` option to ignore incoming notes while staying clock-synced, a punchier note envelope, a clearer 4-track grid, and `TAP` key beat blinking across all 3 keyboards when external MIDI Clock is connected.

User Guide: https://noisexrecords.com/ruido

Questions, ideas, or feedback? Reach out at [ruido@noisexrecords.com](mailto:ruido@noisexrecords.com).

## v0.9.4 (`FM-1_312`) — 2026-12-16

Restores full 42-LED keybed and panel feedback on `1/3 LIVE MIXER`.

- **Restored `LIVE MIXER` 42-LED feedback:** All 8 top black keys (`OP1` Drive plasma surge + VU + red `REC`, `OP2` 2 Hz Sub Octave gravity throb, `OP3` Ratio Lock beating-to-lock columns fixing Bank A visibility, `OP4`/`OP5` 3-row L↔R filter curtains, `OP6`/`GLO` 3-row mono collapse / stereo wing flare, `PIT` counter-flowing chorus waves) and all 3 bottom white-key banks (`FILTER 1-4` resonant sweep, `OCTAVE 5-8` harmonic siren comet + beam, `DUTY 9-12` narrowing pulse-width window) now animate across keys, black row, and panel buttons with LIFO chord selection and `100%` held-key pinning while preserving authoritative `MUTE 1-4`, `LATCH`, and `SHIFT` console LEDs.

User Guide: https://noisexrecords.com/ruido

Questions, ideas, or feedback? Feel free to reach out at [ruido@noisexrecords.com](mailto:ruido@noisexrecords.com).

## v0.9.3 (`FM-1_312`) — 2026-12-16

Fixes a spurious die-spin animation on the `AUTO RUIDO PATCH` screen.

- **Fixed spurious `ARP` die spin on entry:** Opening `AUTO RUIDO PATCH` from another screen or from the idle oscilloscope after previous rolls no longer triggers an unintended spin animation. The die now stays still on entry (`ORIGINAL`) and only spins when generating a new patch or stepping back with `SHIFT + ARP`.

User Guide: https://noisexrecords.com/ruido

Questions, ideas, or feedback? Feel free to reach out at [ruido@noisexrecords.com](mailto:ruido@noisexrecords.com).

## v0.9.2 (`FM-1_312`) — 2026-12-16

UI cleanup on multi-page headers.

- **Removed redundant page-indicator dots:** Removed the 3-dot indicators below the titles on `SAVE SCENE` (`1 / 3` - `3 / 3`) and `SELECT KEYBOARD` (`1 / 3` - `3 / 3`) so both layouts have cleaner vertical spacing alongside the top-right step counter.

User Guide: https://noisexrecords.com/ruido

Questions, ideas, or feedback? Feel free to reach out at [ruido@noisexrecords.com](mailto:ruido@noisexrecords.com).

## v0.9.1 (`FM-1_312`) — 2026-12-16

Adds the `ARP` random patch generator, whole-number standard frequency detents, audio-off visualization dimming, and screen title/label cleanup across `SAVE`, `SEL`, and `SEQ`.

- **Random Patch Generator (`ARP` / `AUTO RUIDO PATCH`):** First tap on `ARP` opens the `AUTO RUIDO PATCH` screen at `ORIGINAL` without altering audio; each subsequent tap while open generates a new random 4-oscillator patch (`#1`, `#2`, ...) with a tumbling 3D polyhedral die graphic and roll history dots. Hold `SHIFT + ARP` while on the screen to step backward through up to 12 rolls back to `ORIGINAL`; tapping `HOME`, switching pages, pressing `SAVE`, or turning any synthesis knob keeps the sound, closes the screen, and clears undo history.
- **Whole-Number Standard Frequency Tuning (`KNOB 1-4`):** Standard-rate turns on `KNOB 1-4` now step cleanly through whole-number Hz values across `1 Hz - 20,000 Hz` (snapping fractional values onto exact integer Hz stops), while holding `OCT-` (`FINE`) or `OCT+` (`COARSE`) retains continuous sweeps across `0.05 Hz - 20,000 Hz`.
- **Audio-Off Visualization Dimming (`PLAY/STOP`):** Stopping audio with `PLAY/STOP` now smoothly dims active visualizations across all feature screens (oscilloscope, Filter, LFO, Level, Duty, Drift, Pan, Rail Coupling, active MIDI monitor, and Auto Ruido Patch) while keeping headers, bottom knob strips, instruction footers, `WAITING FOR MIDI`, and utility screens (`GLOBAL CONFIG`, `SELECT KEYBOARD`, `SAVE SCENE`) at full brightness.
- **Screen Titles, Labels & Guidance Cleanup:** Unified `SAVE` scene manager wording from `STORE SCENE` / `STORED` to `SAVE SCENE` / `SAVED` with dynamic `SAVE SCENE` (`1 / 3`), `DELETE SCENE` (`2 / 3`), and `INIT SCENE` (`3 / 3`) headers and one-line action descriptions (`SAVE CURRENT SOUND TO A SLOT`, `CLEAR A SAVED SCENE SLOT`, `START A SLOT FROM SCRATCH`); renamed the `SEL` header to `SELECT KEYBOARD` (`1 / 3` - `3 / 3`); simplified the idle `SEQ` header from `MIDI OFF` to `MIDI`; and tightened footer guidance across `SAVE` and `SEL`.

User Guide: https://noisexrecords.com/ruido

Questions, ideas, or feedback? Feel free to reach out at [ruido@noisexrecords.com](mailto:ruido@noisexrecords.com).

## v0.9.0 (`FM-1_312`) — 2026-12-07

Play Ruido from external MIDI gear, monitor incoming notes live on the new `SEQ` screen, and enjoy tighter clock sync and smoother controls.

- **Play Ruido over MIDI (TRS & USB-C):** Connect an external sequencer, keyboard, or DAW and choose from five MIDI modes on the `SEQ` page (`4-CH GATE`, `CHORD DRONE`, `CHORD GATE`, `POLY HOCKET`, `PING 1-4`) with balanced loudness across modes and MIDI CC control over tail (`CC 72`), filter darkening (`CC 74`), resonance (`CC 71`), and rail coupling (`CC 70`).
- **New `SEQ` (`MIDI`) Screen:** Tap `SEQ` to see incoming notes across `OSC 1-4` on a beat-synced 4-track monitor with live note names, incoming BPM, and direct controls for `TAIL`, `CH`, `CLOCK`, and `RUN/STOP` (synced with `GLOBAL CONFIG`). When playing standalone with no MIDI connected, the `SEQ` LED stays off and out of the way.
- **Tighter MIDI Clock Sync:** `RHYTHM LAB` and `TAP` now stay phase-locked to external MIDI clocks so beats stay tight with hardware sequencers.
- **Exact LFO Rates:** Every LFO now lands cleanly on exact whole numbers (`1.0 Hz`, `2.0 Hz`, `10.0 Hz`, etc.) across `FINE`, `STANDARD`, and `COARSE` (thanks to @matreve for reporting #1).
- **Smoother Mixing & Muting:** Turning a muted oscillator's `LEVEL` knob up now unmutes and fades it in smoothly from `0%`, and `Mute Mode` now defaults to `LATCHING`.

User Guide: https://noisexrecords.com/ruido

Questions, ideas, or feedback? Feel free to reach out at [ruido@noisexrecords.com](mailto:ruido@noisexrecords.com).

## v0.8.2 (`FM-1_312`) — 2026-12-01

Consistent `SELECT` encoder navigation on the `EDIT` page.

- **Consistent `EDIT` navigation (`LEVEL <-> PAN`):** Turning `SELECT` on the `EDIT` page now steps cleanly between `LEVEL` and `PAN` (matching `HOME`, `FX`, `LFO`, `SEL`, and `SAVE`). `Output Routing` (`STEREO` / `MONO`) is now controlled exclusively in `GLOBAL CONFIG`, preventing accidental stereo-to-mono switches while browsing `PAN`.

User Guide: https://noisexrecords.com/ruido

Questions, ideas, or feedback? Feel free to reach out at [ruido@noisexrecords.com](mailto:ruido@noisexrecords.com).

## v0.8.1 (`FM-1_312`) — 2026-12-01

Hardware reliability, display calibration, and USB audio/MIDI improvements for the M-VAVE FM-1.

- **Display calibration & rendering reliability:** Switched to M-VAVE's full factory `ST7789V` panel setup for consistent contrast across FM-1 display batches and tightened display DMA cache coherency.
- **Hotter analog output (+6 dB):** Uses the full 24-bit DAC range on the 3.5 mm TRS output for stronger level into pedals, mixers, and modular rigs (USB-C digital audio level unchanged).
- **More resilient USB-C audio & DAW routing:** Doubled the USB audio buffer with a single drift-control loop, placed Audio ahead of MIDI in USB descriptors, improved control-endpoint stall handling, and added a unique per-unit USB serial number so macOS/Windows/DAWs keep consistent routing across ports and hubs.
- **Safer firmware updates & recovery:** Fixed power-on `Hold OCT-` USB Rescue detection across all FM-1 units, made OTA updates erase and verify the boot sector last for power-loss safety, lowered the updater screen SPI clock to 12 MHz, and added SPI flash timeout reset recovery.

User Guide: https://noisexrecords.com/ruido

Questions, ideas, or feedback? Feel free to reach out at [ruido@noisexrecords.com](mailto:ruido@noisexrecords.com).

## v0.8.0 (`FM-1_312`) — 2026-11-25

Major sound engine upgrade with warmer analog synthesis and smoother performance across the instrument.

- **Upgraded synthesis & filters:** Reworked the oscillators, overdrive, and resonant filters to behave closer to analog hardware. Multi-voice drones sound thicker without harsh digital edges, filter resonance sweeps cleanly from warm shaping into self-oscillation without high-end fizz, and drive sounds richer.
- **Click-free performance:** Eliminated clicks and audio dropouts when sweeping filters, pushing levels into heavy drive, morphing scenes, or layering keyboard effects.
- **Initialize single scenes (`INIT SCENE`):** Reset any scene slot to a clean starting drone from the `SAVE` menu without wiping your other saved scenes.
- **Better visual feedback:** Turning multiple knobs or holding multiple keys now highlights every active voice on screen at once, with clear indicators for `FINE`, `COARSE`, and `LATCH`, and safer factory reset confirmation.

User Guide: https://noisexrecords.com/ruido

Questions, ideas, or feedback? Feel free to reach out at [ruido@noisexrecords.com](mailto:ruido@noisexrecords.com).

## v0.7.3 (`FM-1_312`) — 2026-11-23

User Guide: https://noisexrecords.com/ruido

- **UX refinements:** Improved keybed LED feedback when morphing scenes and added the firmware version to the boot screen.
- **User Guide:** Added `noisexrecords.com/ruido` to the `About` screen and documentation.

## v0.7.2 (`FM-1_312`) — 2026-11-20

User Guide: https://noisexrecords.com/ruido

- **Silent power-on:** Boots with audio output muted (`PLAY` green LED lit) until `PLAY/STOP` is pressed.
- **UI clarity:** Added the `SHIFT` label to all `SEL` keyboard maps and clarified `SAVE` / `DELETE` scene labels.
- **User Guide & screenshots:** Published the web User Guide and updated documentation screenshots.

## v0.7.1 (`FM-1_312`) — 2026-11-17

- Updated Firmware Hub card metadata (`fmhub.json`), hero screenshot selection, and product documentation.

## v0.7.0 (`FM-1_312`) — 2026-11-16

- Initial Firmware Hub public release (`FM-1_312`) with 4 factory scenes, 3 pressure-sensitive performance keyboards (`LIVE MIXER`, `CIRCUIT LAB`, `RHYTHM LAB`), universal `SHIFT` layer, circular scene morphing, `SAVE` / `DELETE` scene manager, `Clean Init` reset mode, and paused visual/LED freeze when stopped.
