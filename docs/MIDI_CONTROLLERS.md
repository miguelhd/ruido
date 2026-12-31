# Ruido — External MIDI Specification

Ruido uses standard MIDI 1.0 over **USB-C** and **3.5 mm TRS Type A** (`MIDI IN`). Incoming traffic splits across two configurable channels (`GLOBAL CONFIG → MIDI`) so melodic notes, continuous synth controls, and pad grids can run simultaneously without collision.

---

## 1. Channels & MIDI Settings (`GLOBAL CONFIG → MIDI`)

| Setting | Default | Options | Function |
| :--- | :--- | :--- | :--- |
| **`Main Channel`** | **`OMNI`** | `OMNI`, `CH 1–16` | Melodic notes (`SEQ` modes), Pitch Bend (`±2` st), Mod Wheel (`CC 1`), Aftertouch, Sustain (`CC 64`), All Sound/Notes Off (`CC 120/123`), overlays (`CC 71–74`, `CC 121`), Synth Patch CCs, 24 Console Switch CCs, and `Program Change 0–3` (`Scene 1–4`). |
| **`Macro Channel`** | **`CH 16`** | `OFF`, `CH 1–16` | 24 Console Switch pads (`Notes 12–35`), simultaneous 3-keyboard `8×8` pressure grid (`Notes 36–99` + Velocity + Poly/Channel Aftertouch), continuous macro overlays (`CC 36–99`), and `LFO B 1–4` (`CC 102–117`). Processed before `OMNI` note routing so `CH 16` pads never trigger melodic notes. |
| **`Clock In`** | **`AUTO`** | `AUTO`, `OFF` | Syncs `RHYTHM LAB` and `TAP` to external `24 PPQN` MIDI Clock (`30–300 BPM`); returns to internal tempo after `1.5 s` without clock ticks. |
| **`Run/Stop`** | **`OFF`** | `OFF`, `BEAT 1`, `SYNC` | `BEAT 1` aligns phase on MIDI Start without stopping audio; `SYNC` starts and stops audio output with MIDI Start/Continue/Stop. |
| **`CC Mode`** | **`PICKUP`** | `PICKUP`, `JUMP` | `PICKUP` waits until an incoming pot/fader crosses the live parameter value before changing audio; `JUMP` applies incoming CC values immediately. |
| **`MIDI Out`** | **`OFF`** | `OFF`, `ON` | When `ON`, transmits `0–127` continuous CCs over USB-C (`Main Channel`, or `CH 1` when `OMNI`, plus `LFO B` on `Macro Channel`) when parameters are edited on the FM-1. Incoming MIDI is never echoed back out. |

Standard General MIDI, pedal, bank-select, and RPN/NRPN CCs (`CC 0, 2, 4–8, 10–11, 32, 38, 65–69, 88, 91–101, 120, 122–127`) are left unassigned so external keyboards and DAWs do not cause unintended parameter changes in `OMNI`.

---

## 2. Continuous Synth & Performance CCs

| Parameter Group | CC Numbers | Channel | Range & Notes |
| :--- | :--- | :--- | :--- |
| **Expression & Global Overlays** | `1`, `64`, `71–74`, `121` | `Main Channel` | `1` Formant Mod · `64` Sustain · `71` Scream · `72` Note Tail (`15 ms–1.5 s`) · `73` Global HPF · `74` Global LPF · `121` Clear Macros (inbound only) |
| **Level & Overdrive `1–4`** | `CC 12–15` | `Main Channel` | `0–70%` clean level, `70–100%` `1.0×–4.5×` pre-filter overdrive (raising above `0` unmutes voice) |
| **Coarse Pitch `1–4`** | `CC 16–19` | `Main Channel` | Chromatic MIDI note semitones `0–127` |
| **Fine Detune `1–4`** | `CC 20–23` | `Main Channel` | `±100 cents` (`64 = 0c`) |
| **Pulse Duty `1–4`** | `CC 24–27` | `Main Channel` | `5–95%` pulse width (`64 = 50%`) |
| **Stereo Pan `1–4`** | `CC 28–31` | `Main Channel` | `L100 .. C (64) .. R100` |
| **Thermal Drift `1–4`** | `CC 33–36` | `Main Channel` | `0–100%` pitch drift |
| **HPF Cutoff & Resonance `1–4`** | `CC 39–42` · `43–46` | `Main Channel` | `2 Hz – 28 kHz` cutoff · `0–100%` resonance |
| **LPF Cutoff & Resonance `1–4`** | `CC 47–50` · `51–54` | `Main Channel` | `2 Hz – 28 kHz` cutoff · `0–100%` resonance |
| **Stepped Octave `1–4`** | `CC 55–58` | `Main Channel` | `9` octave steps (`-4..+4`, `64` = center `232–463 Hz` octave, preserving note & fine tune) |
| **Power-Rail Coupling** | `CC 70` | `Main Channel` | `0–100%` (`ALGORITHM`) |
| **`360°` Scene Morph** | `CC 87` | `Main Channel` | Continuous `1 → 2 → 3 → 4 → 1` loop |
| **`LFO A` Rate · Depth · Shape · Target `1–4`** | `102–105` · `106–109` · `110–113` · `114–117` | `Main Channel` | `0.01–2,000 Hz` rate · `0–100%` depth & shape · `8` targets (`FREQ..PAN`) |
| **`LFO B` Rate · Depth · Shape · Target `1–4`** | `102–105` · `106–109` · `110–113` · `114–117` | `Macro Channel` | Mirrors `LFO A` CC numbers on `Macro Channel` (`10` targets, adding `A RATE` & `A DEPTH`) |
| **60 Performance Macro Overlays** | `CC 36–99` *(excl. `56–59`)* | `Macro Channel` | Continuous hands-free overlays matching the `Notes 36–99` pad numbers 1:1 |

---

## 3. Console & Navigation Switches (`Main Channel` CCs & `Macro Channel` `Notes 12–35`)

Switch CCs expect **`Momentary`** button behavior (`>= 64` press, `< 64` release) so external buttons stay in sync with FM-1 panel changes and Scene recalls. Pad controllers can trigger the same 24 actions via `Notes 12–35` (`C0–B1`) on `Macro Channel`:

| Function | `Main Channel` CC | `Macro Channel` Note | Behavior |
| :--- | :--- | :--- | :--- |
| **`SCENE 1–4` Immediate** | `CC 83–86` *(+ `PC 0–3`)* | `Notes 12–15` | Direct scene switch without morphing (saves when `SAVE` is armed) |
| **Clear All Mutes** | `CC 59` | `Note 16` | Unmutes all voices if any voice is muted; otherwise mutes all 4 |
| **Clear All Solos** | `CC 60` | `Note 17` | Clears active solos; otherwise solos the focused voice |
| **`REC KEY LOOP`** | `CC 89` | `Note 18` | `Arm → Play → Overdub` (`SHIFT + Rec`: tap to Pause/Resume, hold `1.0 s` to Erase) |
| **`SHIFT` Hold Modifier** | `CC 90` | `Note 19` | Momentary `SHIFT` (`+ Rec` pause/erase; `+ Track ◄/►` keyboard `1–3`; `+ Mute` solo) |
| **`FM-1 VIEW ▲ / ▼`** | `CC 3` · `CC 9` | `Notes 20–21` | Steps FM-1 views (`Scope ↔ HOME ↔ EDIT ↔ FX ↔ LFO`) |
| **`TRACK / SELECT ◄ / ►`** | `CC 37` · `CC 118` | `Notes 22–23` | Steps `OSC 1–4` or active sub-page (`SHIFT + ◄/►` switches keyboard `1–3`) |
| **`MUTE 1–4`** | `CC 75–78` | `Notes 24–27` | Momentary or latching mute per `Mute Mode` (`SHIFT + Mute` solos) |
| **`SOLO 1–4`** | `CC 79–82` | `Notes 28–31` | Momentary or latching solo with pre-solo mute memory |
| **`LATCH`** | `CC 61` | `Note 32` | Holds or releases active keybed pads |
| **`TAP TEMPO`** | `CC 62` | `Note 33` | Tap tempo (`>= 4`-tap average) & Beat-1 phase alignment |
| **`PLAY / STOP`** | `CC 63` | `Note 34` | Toggles master audio output on/off |
| **`CLEAR MACROS`** | `CC 119` *(+ `CC 121` in)* | `Note 35` | Smoothly resets active performance overlays & `Macro Channel` CCs over `650 ms` |

---

## 4. `Macro Channel` `8×8` Pressure Grid (`Notes 36–99` / `C2–D#7`)

Exposes all 60 expressive actions across `LIVE MIXER`, `CIRCUIT LAB`, and `RHYTHM LAB` plus `SCENE 1–4` morphing at once. Pads respond to **Note-On Velocity + Polyphonic Aftertouch** (and Channel Aftertouch). Left columns `1–4` follow `[Osc 1–4]`:

| `8×8` Row (Top → Bottom) | Notes / CCs | Cols `1–4` | Cols `5–8` | Template Color |
| :--- | :--- | :--- | :--- | :--- |
| **Row 8** — Filters | **`92–99`** | `92–95` `FILTER 1–4` | `96` `LOW PASS` · `97` `HIGH PASS` · `98` `SCREAM` · `99` `FEEDBACK` | Green |
| **Row 7** — Pitch & Harmony | **`84–91`** | `84–87` `OCTAVE 1–4` | `88` `SUB OCTAVE` · `89` `RATIO LOCK` · `90` `UNISON` · `91` `HARD SYNC` | Blue |
| **Row 6** — Mod, FM & Space | **`76–83`** | `76–79` `CROSS-PIN 1–4` | `80` `RING MOD` · `81` `TURBO LFO` · `82` `DETUNE` · `83` `SPREAD` | Purple |
| **Row 5** — Duty & Drive | **`68–75`** | `68–71` `DUTY 1–4` | `72` `DRIVE` · `73` `STARVE` · `74` `SUB-XOR` · `75` `SCATTER` | Red |
| **Row 4** — Waveshaping | **`60–67`** | `60–63` `FOLD 1–4` | `64–67` `CRUSH 1–4` | Red |
| **Row 3** — Stutter & Scenes | **`52–59`** | `52–55` `STUTTER 1–4` | `56–59` **`SCENE 1–4`** *(pressure-morph / recall; Notes only)* | Yellow / White |
| **Row 2** — Clock Gates | **`44–51`** | `44–47` `DIVIDE 1–4` | `48–51` `EUCLID 1–4` | Yellow |
| **Row 1** — Rhythm Globals | **`36–43`** | `36` `PUMP` · `37` `CHASE` · `38` `SPEED` · `39` `PLUCK` | `40` `SHORT` · `41` `SHUFFLE` · `42` `PING-PONG` · `43` `ROLL` | Yellow |

---

## 5. Soft-Takeover (`PICKUP`), Screen Peek & Controller Templates

- **`PICKUP` & `2.2 s` Screen Peek:** Moving an external pot or fader temporarily opens that parameter's screen on the FM-1 for `2.2 s` before returning to any open page. In `PICKUP` mode, uncaught controls display a pickup marker at the physical wiper position without changing audio until the wiper crosses the live value.
- **Controller Bank/Page Jumps:** Scene recalls, `360°` morphs, `ARP` rolls, local FM-1 knob turns, and sudden incoming CC jumps after an idle gap (`>= 0.40 s` and `> 8` CC steps) automatically un-catch the control so switching banks on multi-page hardware never snaps the sound.
- **Hardware Controller Templates:** Ready-to-load preset files (`.syx`, `.mfs`, `.nktrl2_data`) for Novation Launchpad X / Mini MK3, Launch Control / Launch Control XL, Launchkey Mini MK3, DJ TechTools Midi Fighter Twister, and Korg nanoKONTROL2 are available in [`docs/assets/midi/`](assets/midi/README.md).
