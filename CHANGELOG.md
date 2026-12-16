# Changelog

## v0.9.2 (`FM-1_312`) — 2026-12-16

Adds a random patch generator along with tuning, display, and UI fixes.

- **Random patch generator (`ARP`):** Tap `ARP` to open `AUTO RUIDO PATCH`, then tap again to generate a new sound. Hold `SHIFT + ARP` to undo back to your original patch.
- **Whole-number frequency tuning:** Fixed standard knob turns to land on whole-number Hz values, keeping `FINE` and `COARSE` continuous.
- **Audio-off display dimming:** Active screen visuals now dim cleanly when audio is stopped while keeping headers and menus bright.
- **UI cleanup:** Clearer titles and guidance across the Save Scene, Keyboard Select, and MIDI screens, and removed redundant page-indicator dots on Save Scene and Keyboard Select.

User Guide: https://noisexrecords.com/ruido

Questions, ideas, or feedback? Reach out at [ruido@noisexrecords.com](mailto:ruido@noisexrecords.com).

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
