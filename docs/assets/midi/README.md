# Ruido MIDI Controller Templates

Ready-to-load hardware presets for Ruido's external MIDI map ([`docs/MIDI_CONTROLLERS.md`](../../MIDI_CONTROLLERS.md): `Main Channel` default `OMNI`, `Macro Channel` default `CH 16`).

## Included Presets

| Controller | File(s) | Target Slot(s) | Layout Summary |
| :--- | :--- | :--- | :--- |
| **Novation Launch Control (MK1)** | `ruido-launch-control-slots1-4.syx`<br>*(or `slot1`..`slot4` individual `.syx`)* | User Templates `1–4` | **Slot 1:** `LPF 1–4`, `LP RES 1–4`, `LEVEL 1–4`, `COUPLING / GLO HPF / GLO LPF / MORPH`<br>**Slot 2:** `PITCH 1–4`, `FINE 1–4`, `LFO A RATE 1–4`, `LFO A DEPTH 1–4`<br>**Slot 3:** `CH 16` Circuit Lab<br>**Slot 4:** `CH 16` Rhythm Lab |
| **Novation Launch Control XL (MK1 / MK2)** | `ruido-launch-control-xl-slots1-4.syx`<br>*(or `slot1`..`slot4` individual `.syx`)* | User Templates `1–4` | **Faders (all pages):** `LEVEL 1–4`, `COUPLING`, `GLO HPF`, `GLO LPF`, `360° MORPH`<br>**Buttons (all pages):** `SOLO 1–4`, `SCENE 1–4`, `MUTE 1–4`, `LATCH / TAP / CLEAR MACROS / PLAY`, `Device = SHIFT`, `Mute/Solo = Clear`, `Record = REC LOOP`, `Send/Track = View/Track`<br>**Slot 1:** Pitch, Fine, Dual HPF/LPF Cutoff & Res · **Slot 2:** `LFO A`, Pan & `±4` Octave · **Slot 3:** `CH 16` Circuit Lab · **Slot 4:** `CH 16` Rhythm Lab |
| **Novation Launchpad X** | `ruido-launchpad-x-ch16-grid.syx`<br>`ruido-launchpad-x-slot2-console.syx`<br>`ruido-launchpad-x-slot3-faders.syx` | Custom Slots `1–3` (`Volume` / `Pan` / `Send A`) | **Slot 1 (`Ruido Keybed`):** `8×8` `CH 16` `Notes 36–99` grid with Velocity + Polyphonic Aftertouch<br>**Slot 2 (`Ruido Console`):** 24 switches (`CH 16 Notes 12–35`) + 5 horizontal touch faders (`LEVEL 1–4` & `360° MORPH`)<br>**Slot 3 (`Ruido Faders`):** 8 vertical touch faders (`LEVEL 1–4`, `COUPLING`, `GLO HPF`, `GLO LPF`, `360° MORPH`) |
| **Novation Launchpad Mini MK3** | `ruido-launchpad-mini-mk3-slot1-filter.syx`<br>`ruido-launchpad-mini-mk3-slot2-console.syx`<br>`ruido-launchpad-mini-mk3-slot3-faders.syx` | Custom Slots `1–3` (`Drums` / `Keys` / `User`) | **Slot 1 (`Ruido Filter`):** 8 vertical touch faders (`LPF 1–4` & `LP RES 1–4`)<br>**Slot 2 (`Ruido Console`):** 24 switches (`CH 16 Notes 12–35`) + 5 horizontal touch faders<br>**Slot 3 (`Ruido Faders`):** 8 vertical mix/morph touch faders |
| **Novation Launchkey Mini MK3** | `ruido-launchkey-mini-mk3-pots.syx`<br>`ruido-launchkey-mini-mk3-pads-ch16.syx` | Custom Pot Mode + Custom Pad Mode | **8 Pots:** `LPF 1–4` + `LP RES 1–4`<br>**16 Pads (`CH 16`):** Top = `SCENE 1–4`, `LATCH`, `TAP`, `REC LOOP`, `PLAY/STOP`; Bottom = `MUTE 1–4`, `SOLO 1–4` |
| **DJ TechTools Midi Fighter Twister** | `ruido-midi-fighter-twister.mfs`<br>`ruido-midi-fighter-twister.syx` | Banks `1–4` | **Bank 1:** `LPF`, `LP RES`, `HPF`, `LEVEL` · **Bank 2:** `PITCH`, `LFO A RATE`, `LFO A DEPTH`, `±4 OCTAVE` · **Bank 3:** `CH 16` Circuit Lab · **Bank 4:** `CH 16` Rhythm Lab · **Push Switches:** `SOLO 1–4`, `MUTE 1–4`, `LATCH / TAP / CLEAR MACROS / PLAY`, `SCENE 1–4` |
| **Korg nanoKONTROL2** | `ruido-korg-nanokontrol2.nktrl2_data`<br>`ruido-korg-nanokontrol2.syx` | Global `CH 1` | **Knobs 1–8:** `LPF 1–4`, `LP RES 1–4` · **Sliders 1–8:** `LEVEL 1–4`, `COUPLING`, `GLO HPF`, `GLO LPF`, `360° MORPH` · **Buttons:** `S/M 1–4` Solo/Mute, `S/M 5` Clear, `R 5–8` `SCENE 1–4`, transport mapped to `TRACK`, `LATCH`, `CLEAR MACROS`, `VIEW`, `SHIFT`, `TAP`, `PLAY/STOP`, `REC LOOP` |

## Loading Presets

1. **Vendor Desktop Editors or Local WebMIDI Flasher:** Load `.syx` files via Novation Components, `.mfs` via Midi Fighter Utility, or `.nktrl2_data` via Korg Kontrol Editor—or run `make serve`, open `http://127.0.0.1:8080/midi-test.html` in Chrome/Edge, and flash directly over WebMIDI SysEx.
2. **Selecting Custom Modes on Hardware:**
   - **Launch Control / Launch Control XL:** Hold **`User`** and press **`1–4`**.
   - **Launchpad X:** Press **`Custom`**, then **`Volume`** (Slot 1), **`Pan`** (Slot 2), or **`Send A`** (Slot 3).
   - **Launchpad Mini MK3:** Press **`Drums`** (Slot 1), **`Keys`** (Slot 2), or **`User`** (Slot 3).
   - **Launchkey Mini MK3:** Hold **`Shift` + Top Pad 5 (`Custom`)** for Pots and **`Shift` + Bottom Pad 3 (`Custom`)** for Pads.
   - **Midi Fighter Twister:** Use the **Left / Right side buttons** to step **Banks 1–4** (enable `GLOBAL CONFIG → MIDI → MIDI Out = ON` on the FM-1 if you want local FM-1 tweaks to update the encoder LED rings).
