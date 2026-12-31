#!/usr/bin/env python3
"""Generate byte-verified MIDI controller templates (.syx / .mfs / .nktrl2_data).

Targets:
  1. Novation Launch Control (Original MK1, Product ID 0x0A) — User Slots 1..4 (177 B each)
  2. Novation Launch Control XL (MK1 / MK2, Product ID 0x11) — User Slots 1..4 (417 B each)
  3. Novation Launchpad X (0x0C, 8x8 CH 16 RGB Pressure Grid + Console + Faders) &
     Launchpad Mini MK3 (0x0D, 8 Vertical Filter Touch Faders + Console + Mix Faders — zero
     expressive macros on non-aftertouch binary switches)
  4. Novation Launchkey Mini MK3 (0x0B) — Custom Pot Mode (CH 1) & 16-Pad Custom Mode (CH 16)
  5. DJ TechTools Midi Fighter Twister (.mfs + .syx) — 4 Banks x 16 RGB Push-Encoders
  6. Korg nanoKONTROL2 (.nktrl2_data + .syx) — 8 Strips + Momentary CH 1 Console & Transport CCs

Also emits `platforms/sim/web/midi-templates.js` so `midi-test.html` can flash connected controllers
over WebMIDI SysEx or trigger direct 1-click preset file downloads in the local dev server.
"""

from __future__ import annotations

import argparse
import base64
import pathlib
import sys

from midi_desktop_templates import generate_desktop_templates

ROOT = pathlib.Path(__file__).resolve().parent.parent
OUT_DIR = ROOT / "docs" / "assets" / "midi"
WEB_JS_PATH = ROOT / "platforms" / "sim" / "web" / "midi-templates.js"

MSG_NOTE = 0x00
MSG_CC = 0x01
ACT_MOMENTARY = 0x00
ACT_TOGGLE = 0x01

# Official Novation Launch Control XL bi-color RG LED bytes (15=Red, 47=Amber, 62=Yellow, 60=Green)
LED_RED = 0x0F
LED_AMBER = 0x2F
LED_YELLOW = 0x3E
LED_GREEN = 0x3C


def assert_valid_sysex(data: bytes, label: str) -> None:
    """Verify every SysEx packet starts with F0, ends with F7, and uses 7-bit data bytes."""
    if not data or data[0] != 0xF0 or data[-1] != 0xF7:
        raise ValueError(f"{label}: missing F0..F7 framing")
    depth = 0
    for idx, b in enumerate(data):
        if b == 0xF0:
            if depth != 0:
                raise ValueError(f"{label}: nested F0 at byte {idx}")
            depth = 1
        elif b == 0xF7:
            if depth != 1:
                raise ValueError(f"{label}: unmatched F7 at byte {idx}")
            depth = 0
        else:
            if depth != 1 or b >= 0x80:
                raise ValueError(f"{label}: invalid data byte 0x{b:02X} at offset {idx}")
    if depth != 0:
        raise ValueError(f"{label}: unclosed SysEx packet")


def lc_pot(cc: int, ch_1based: int = 1, lo: int = 0, hi: int = 127) -> bytes:
    return bytes([cc & 0x7F, 0x00, lo & 0x7F, hi & 0x7F, (ch_1based - 1) & 0x0F, 0x00])


def lc_btn(
    msg_type: int,
    num: int,
    action: int = ACT_MOMENTARY,
    ch_1based: int = 1,
    lo: int = 0,
    hi: int = 127,
) -> bytes:
    return bytes(
        [
            msg_type & 0x01,
            num & 0x7F,
            lo & 0x7F,
            hi & 0x7F,
            action & 0x01,
            (ch_1based - 1) & 0x0F,
        ]
    )


def build_launch_control_mk1(
    slot_idx: int, pots16: list[bytes], pads8: list[bytes], arrows4: list[bytes]
) -> bytes:
    """Original Launch Control (Product ID 0x0A): exact 177-byte Store Template (0x77) packet."""
    if len(pots16) != 16 or len(pads8) != 8 or len(arrows4) != 4:
        raise ValueError("Launch Control MK1 requires 16 pots, 8 pads, and 4 arrows")
    out = bytearray([0xF0, 0x00, 0x20, 0x29, 0x02, 0x0A, 0x77, slot_idx & 0x07])
    for rec in (*pots16, *pads8, *arrows4):
        out.extend(rec)
    out.append(0xF7)
    res = bytes(out)
    if len(res) != 177:
        raise AssertionError(f"Expected 177 bytes for Launch Control MK1, got {len(res)}")
    assert_valid_sysex(res, "Launch Control MK1")
    return res


def build_launch_control_xl(
    slot_idx: int,
    knobs24: list[bytes],
    faders8: list[bytes],
    btns16: list[bytes],
    side_arrows8: list[bytes],
    knob_leds24: list[int],
    led_channel_1based: int = 1,
) -> bytes:
    """Launch Control XL MK1/MK2 (Product ID 0x11): exact 417-byte Store Template (0x77) packet."""
    if (
        len(knobs24) != 24
        or len(faders8) != 8
        or len(btns16) != 16
        or len(side_arrows8) != 8
        or len(knob_leds24) != 24
    ):
        raise ValueError("Launch Control XL requires 24 knobs, 8 faders, 16+8 buttons, 24 LEDs")
    out = bytearray([0xF0, 0x00, 0x20, 0x29, 0x02, 0x11, 0x77, slot_idx & 0x07])
    for rec in (*knobs24, *faders8, *btns16, *side_arrows8):
        out.extend(rec)
    led_ch = (led_channel_1based - 1) & 0x0F
    for led in knob_leds24:
        out.extend([0x00, led & 0x7F, led_ch])
    out.append(0xF7)
    res = bytes(out)
    if len(res) != 417:
        raise AssertionError(f"Expected 417 bytes for Launch Control XL, got {len(res)}")
    assert_valid_sysex(res, "Launch Control XL")
    return res


def ncc_note_pad_def(
    address: int,
    color: int,
    pitch: int,
    ch_1based: int | None,
    aftertouch: bool,
    toggle: bool = False,
    fixed_vel: int | None = None,
    null_channel: int = 0,
) -> bytes:
    """Exact Novation Components / ncc 10-byte Note pad definition."""
    b1 = null_channel if ch_1based is None else ((ch_1based - 1) & 0x0F)
    if toggle:
        b1 |= 0x20
    if aftertouch:
        b1 |= 0x10
    b2 = 0x40 if ch_1based is None else 0x00
    if fixed_vel is not None:
        b2 |= 0x04
    vel_byte = 0x00 if fixed_vel is None else (fixed_vel & 0x7F)
    return bytes(
        [0x48, address & 0x7F, 0x01, color & 0x7F, 0x00, b1, b2, 0x00, vel_byte, pitch & 0x7F]
    )


def ncc_pot_def(address: int, cc: int, ch_1based: int | None = None, null_channel: int = 1) -> bytes:
    """Exact Novation Components / ncc 11-byte Pot definition (0..127 full range, global pickup)."""
    b1 = null_channel if ch_1based is None else ((ch_1based - 1) & 0x0F)
    b2 = 0x40 if ch_1based is None else 0x00
    return bytes([0x49, address & 0x7F, 0x02, 0x00, 0x00, b1, b2, 0x00, cc & 0x7F, 0x7F, 0x00])


def ncc_fader_def(
    fader_idx: int,
    color: int,
    cc: int,
    ch_1based: int | None = 1,
    bipolar: bool = False,
    null_channel: int = 0,
) -> bytes:
    """Exact Novation Components / ncc 10-byte Launchpad RGB Touch Fader definition."""
    b1 = null_channel if ch_1based is None else ((ch_1based - 1) & 0x0F)
    b2 = (0x40 if ch_1based is None else 0x00) | (0x09 if bipolar else 0x08)
    return bytes([0x48, (64 + fader_idx) & 0x7F, 0x02, color & 0x7F, 0x00, b1, b2, 0x00, cc & 0x7F, 0x7F])


def build_launchpad_custom_mode(
    device_id: int,
    name: str,
    active_color: int,
    pads64: list[tuple[int, int] | None],
    faders8: list[tuple[int, int, bool] | None] | None = None,
    vertical_faders: bool = False,
) -> bytes:
    """Compile an 8x8 Launchpad X (0x0C) or Launchpad Mini MK3 (0x0D) Custom Mode.

    Supports pure 64-pad grids, pure 8-column/8-row RGB touch faders, or hybrid layouts combining
    pad rows/columns with non-overlapping horizontal/vertical RGB touch faders (validated against
    `taylordotfish/ncc` conflict rules).
    """
    name_bytes = name.encode("ascii")[:16]
    fader_slots = [None] * 8 if faders8 is None else list(faders8)
    if len(pads64) != 64 or len(fader_slots) != 8:
        raise ValueError("Launchpad grid requires 64 pad slots and 8 fader slots")

    occupied = [False] * 64
    has_fader = False
    for f_idx, f_spec in enumerate(fader_slots):
        if f_spec is None:
            continue
        has_fader = True
        cells = [r * 8 + f_idx for r in range(8)] if vertical_faders else [f_idx * 8 + c for c in range(8)]
        for cell in cells:
            if occupied[cell]:
                raise ValueError(f"Overlapping Launchpad fader at cell {cell}")
            occupied[cell] = True
    for idx, pad in enumerate(pads64):
        if pad is not None and occupied[idx]:
            raise ValueError(f"Launchpad pad {idx} conflicts with active touch fader")

    out = bytearray(b"\xF0\x00\x20\x29\x02")
    out.append(device_id & 0x7F)
    out.extend(b"\x20\x00\x45\x40\x7F\x20")
    out.append(len(name_bytes))
    out.extend(name_bytes)
    out.extend([0x21, 0x01, 0x00])
    for idx, pad in enumerate(pads64):
        if pad is None:
            out.extend([0x40, idx & 0x7F])
        else:
            pitch, color = pad
            out.extend(
                ncc_note_pad_def(
                    address=idx,
                    color=color,
                    pitch=pitch,
                    ch_1based=16,
                    aftertouch=True,  # Matches Novation Components / ncc launchpad COMPILE_CONFIG
                    toggle=False,
                    fixed_vel=None,
                    null_channel=0,
                )
            )
    for f_idx, f_spec in enumerate(fader_slots):
        if f_spec is None:
            out.extend([0x40, 64 + f_idx])
        else:
            cc, color, bipolar = f_spec
            out.extend(ncc_fader_def(f_idx, color=color, cc=cc, ch_1based=1, bipolar=bipolar))
    # Lock octave & semitone transposition OFF so CH 16 Notes stay aligned
    out.extend(
        [
            0x00,
            active_color & 0x7F,
            0x01,
            active_color & 0x7F,
            0x02,
            0x00,
            0x06,
            0x00,
            0x07,
            0x00,
            0x08,
            0x00,
            0x05,
            0x01 if (has_fader and vertical_faders) else 0x00,
            0x04,
            0x40,
            0xF7,
        ]
    )
    res = bytes(out)
    assert_valid_sysex(res, f"Launchpad 0x{device_id:02X}")
    return res


def build_launchkey_mini_pots(name: str, ccs8: list[int]) -> bytes:
    """Compile Launchkey Mini MK3 (0x0B) 8-Pot Custom Mode on Global Channel (CH 1)."""
    name_bytes = name.encode("ascii")[:16]
    out = bytearray(b"\xF0\x00\x20\x29\x02\x0B\x05\x00\x45")
    out.extend([0x00, 0x7F, 0x00, 0x1A, 0x04, 0x40, 0x07, 0x00, 0x20, len(name_bytes)])
    out.extend(name_bytes)
    for i, cc in enumerate(ccs8):
        out.extend(ncc_pot_def(0x38 + i, cc, ch_1based=None, null_channel=1))
    for i in range(8):
        out.extend([0x60, 0x38 + i])
    out.append(0xF7)
    res = bytes(out)
    assert_valid_sysex(res, "Launchkey Mini MK3 Pots")
    return res


def build_launchkey_mini_pads(
    name: str, active_color: int, pads16: list[tuple[int, int]]
) -> bytes:
    """Compile Launchkey Mini MK3 (0x0B) 16-Pad Custom Mode explicitly routed to CH 16."""
    name_bytes = name.encode("ascii")[:16]
    out = bytearray(b"\xF0\x00\x20\x29\x02\x0B\x05\x00\x45")
    out.extend(
        [0x01, 0x7F, 0x00, active_color & 0x7F, 0x04, 0x42, 0x07, 0x33, 0x20, len(name_bytes)]
    )
    out.extend(name_bytes)
    for i, (pitch, color) in enumerate(pads16):
        out.extend(
            ncc_note_pad_def(
                address=i,
                color=color,
                pitch=pitch,
                ch_1based=16,
                aftertouch=False,
                toggle=False,
                fixed_vel=None,
                null_channel=1,
            )
        )
    for i in range(16):
        out.extend([0x60, i])
    out.append(0xF7)
    res = bytes(out)
    assert_valid_sysex(res, "Launchkey Mini MK3 Pads")
    return res


def generate_all() -> dict[str, bytes]:
    # Shared 4-arrow directional navigation block on Main Channel (CH 1) collision-safe switch CCs:
    #   Up/Down (`Send Select ▲/▼`): Step FM-1 sound-design views (Scope <-> HOME <-> EDIT <-> FX <-> LFO)
    #   Left/Right (`Track Select ◄/►`): Step OSC 1..4 on FX/LFO (or SELECT on active page)
    arrows4 = [
        lc_btn(MSG_CC, 3, ACT_MOMENTARY, 1),    # Up: FM-1 View Up (CH 1 CC 3)
        lc_btn(MSG_CC, 9, ACT_MOMENTARY, 1),    # Down: FM-1 View Down (CH 1 CC 9)
        lc_btn(MSG_CC, 37, ACT_MOMENTARY, 1),   # Left: Track / Select Left (CH 1 CC 37)
        lc_btn(MSG_CC, 118, ACT_MOMENTARY, 1),  # Right: Track / Select Right (CH 1 CC 118)
    ]

    # 1. Original Launch Control MK1 — 4-Page Sound Design & Performance Suite (User Slots 1..4):
    #    - Slot 1: Filter, Mix & Morph Console (`CH 1`) + MUTE 1-4 / Immediate SCENE 1-4 (`CH 1` CCs)
    #    - Slot 2: Voice Tuning & LFO Modulation (`CH 1`) + MUTE 1-4 / Immediate SCENE 1-4 (`CH 1` CCs)
    #    - Slot 3: Circuit, Sync & Ensemble Lab (`CH 16`) + SOLO 1-4 / LATCH · TAP · CLEAR MACROS · PLAY (`CH 1` CCs)
    #    - Slot 4: Rhythm & Percussion Lab (`CH 16 CC 36..51`) + SOLO 1-4 / LATCH · TAP · CLEAR MACROS · PLAY (`CH 1` CCs)
    lc_s1_pots = [
        *[lc_pot(cc, 1) for cc in (47, 48, 49, 50, 51, 52, 53, 54)],  # Top: LPF 1-4, LP RES 1-4
        *[lc_pot(cc, 1) for cc in (12, 13, 14, 15, 70, 73, 74, 87)],  # Bot: LEVEL 1-4, COUPLING, HPF, LPF, MORPH
    ]
    lc_s2_pots = [
        *[lc_pot(cc, 1) for cc in (16, 17, 18, 19, 20, 21, 22, 23)],          # Top: PITCH 1-4, FINE 1-4
        *[lc_pot(cc, 1) for cc in (102, 103, 104, 105, 106, 107, 108, 109)],  # Bot: LFO A RATE 1-4, DEPTH 1-4
    ]
    lc_s3_pots = [
        *[lc_pot(cc, 16) for cc in (92, 93, 94, 95, 60, 61, 62, 63)],  # Top: FILTER 1-4, FOLD 1-4
        *[lc_pot(cc, 16) for cc in (72, 80, 98, 81, 91, 90, 82, 83)],  # Bot: DRIVE, RING, SCREAM, TURBO | SYNC, UNISON, DETUNE, SPREAD
    ]
    lc_s4_pots = [
        *[lc_pot(cc, 16) for cc in (44, 45, 46, 47, 48, 49, 50, 51)],  # Top: DIVIDE 1-4, EUCLID 1-4
        *[lc_pot(cc, 16) for cc in (36, 37, 38, 43, 39, 40, 41, 42)],  # Bot: PUMP, CHASE, SPEED, ROLL, PLUCK, SHORT, SHUF, PING
    ]
    lc_sd_pads = [
        *[lc_btn(MSG_CC, cc, ACT_MOMENTARY, 1) for cc in (75, 76, 77, 78)],  # Pads 1-4: MUTE 1-4
        *[lc_btn(MSG_CC, cc, ACT_MOMENTARY, 1) for cc in (83, 84, 85, 86)],  # Pads 5-8: SCENE 1-4 (Immediate)
    ]
    lc_fx_pads = [
        *[lc_btn(MSG_CC, cc, ACT_MOMENTARY, 1) for cc in (79, 80, 81, 82)],  # Pads 1-4: SOLO 1-4
        lc_btn(MSG_CC, 61, ACT_MOMENTARY, 1),                                # Pad 5: LATCH
        lc_btn(MSG_CC, 62, ACT_MOMENTARY, 1),                                # Pad 6: TAP TEMPO
        lc_btn(MSG_CC, 119, ACT_MOMENTARY, 1),                               # Pad 7: CLEAR MACROS
        lc_btn(MSG_CC, 63, ACT_MOMENTARY, 1),                                # Pad 8: PLAY / STOP
    ]

    lc_slot1 = build_launch_control_mk1(0, lc_s1_pots, lc_sd_pads, arrows4)
    lc_slot2 = build_launch_control_mk1(1, lc_s2_pots, lc_sd_pads, arrows4)
    lc_slot3 = build_launch_control_mk1(2, lc_s3_pots, lc_fx_pads, arrows4)
    lc_slot4 = build_launch_control_mk1(3, lc_s4_pots, lc_fx_pads, arrows4)

    # 2. Launch Control XL (MK1 / MK2) — 4-Page Faceplate-Aligned Console Suite (User Slots 1..4):
    #    - Invariant 8 Faders + 24 Main-Channel Switch CCs (`CH 1`) across all 4 pages:
    #      `Track Focus 1-4` = SOLO 1-4 (`CC 79-82`) | `Track Focus 5-8` = SCENE 1-4 (`CC 83-86`)
    #      `Track Control 1-4` = MUTE 1-4 (`CC 75-78`) | `Track Control 5-8` = LATCH, TAP, CLEAR MACROS, PLAY/STOP (`61, 62, 119, 63`)
    #      `Device` = SHIFT Hold (`CC 90`) | `Mute` = Clear Mutes (`CC 59`) | `Solo` = Clear Solos (`CC 60`) | `Record Arm` = REC LOOP (`CC 89`)
    #      `Send Select ▲/▼` = Step FM-1 Views (`CC 3, 9`) | `Track Select ◄/►` = Step OSC 1-4 / SELECT (`CC 37, 118`)
    lcxl_faders = [lc_pot(cc, 1) for cc in (12, 13, 14, 15, 70, 73, 74, 87)]
    lcxl_btns16 = [
        *[lc_btn(MSG_CC, cc, ACT_MOMENTARY, 1) for cc in (79, 80, 81, 82)],  # Track Focus 1-4: SOLO 1-4
        *[lc_btn(MSG_CC, cc, ACT_MOMENTARY, 1) for cc in (83, 84, 85, 86)],  # Track Focus 5-8: SCENE 1-4 (Immediate)
        *[lc_btn(MSG_CC, cc, ACT_MOMENTARY, 1) for cc in (75, 76, 77, 78)],  # Track Control 1-4: MUTE 1-4
        lc_btn(MSG_CC, 61, ACT_MOMENTARY, 1),                                # Track Control 5: LATCH
        lc_btn(MSG_CC, 62, ACT_MOMENTARY, 1),                                # Track Control 6: TAP TEMPO
        lc_btn(MSG_CC, 119, ACT_MOMENTARY, 1),                               # Track Control 7: CLEAR MACROS
        lc_btn(MSG_CC, 63, ACT_MOMENTARY, 1),                                # Track Control 8: PLAY / STOP
    ]
    lcxl_side_arrows8 = [
        lc_btn(MSG_CC, 90, ACT_MOMENTARY, 1),  # Device: SHIFT Hold Modifier
        lc_btn(MSG_CC, 59, ACT_MOMENTARY, 1),  # Mute: CLEAR / TOGGLE ALL MUTES
        lc_btn(MSG_CC, 60, ACT_MOMENTARY, 1),  # Solo: CLEAR / TOGGLE ALL SOLOS
        lc_btn(MSG_CC, 89, ACT_MOMENTARY, 1),  # Record Arm: REC KEY LOOP
        *arrows4,
    ]

    # Page 1 (User 1): Voice Tuning & Complete Dual MS-20 Filter (`CH 1` Stored Patch)
    lcxl_s1_knobs = [
        *[lc_pot(cc, 1) for cc in (16, 17, 18, 19, 20, 21, 22, 23)],  # Row 1: PITCH 1-4 | FINE 1-4
        *[lc_pot(cc, 1) for cc in (47, 48, 49, 50, 39, 40, 41, 42)],  # Row 2: LPF 1-4 | HPF 1-4
        *[lc_pot(cc, 1) for cc in (51, 52, 53, 54, 43, 44, 45, 46)],  # Row 3: LP RES 1-4 | HP RES 1-4
    ]
    lcxl_s1_leds = [
        *([LED_GREEN] * 4), *([LED_AMBER] * 4),   # Row 1: PITCH 1-4 (Green)   | FINE 1-4 (Amber)
        *([LED_GREEN] * 4), *([LED_AMBER] * 4),   # Row 2: LPF 1-4 (Green)     | HPF 1-4 (Amber)
        *([LED_YELLOW] * 4), *([LED_GREEN] * 4),  # Row 3: LP RES 1-4 (Yellow) | HP RES 1-4 (Green)
    ]

    # Page 2 (User 2): Complete LFO A Modulation, Stereo Pan & ±4 Octave Footage (`CH 1` Stored Patch)
    lcxl_s2_knobs = [
        *[lc_pot(cc, 1) for cc in (102, 103, 104, 105, 106, 107, 108, 109)],  # Row 1: LFO A RATE 1-4 | DEPTH 1-4
        *[lc_pot(cc, 1) for cc in (114, 115, 116, 117, 110, 111, 112, 113)],  # Row 2: LFO A TARGET 1-4 | SHAPE 1-4
        *[lc_pot(cc, 1) for cc in (28, 29, 30, 31, 55, 56, 57, 58)],          # Row 3: PAN 1-4 | OCTAVE 1-4 (-4..+4 Oct)
    ]
    lcxl_s2_leds = [
        *([LED_AMBER] * 4), *([LED_YELLOW] * 4),  # Row 1: LFO RATE 1-4 (Amber)   | LFO DEPTH 1-4 (Yellow)
        *([LED_GREEN] * 4), *([LED_YELLOW] * 4),  # Row 2: LFO TARGET 1-4 (Green) | LFO SHAPE 1-4 (Yellow)
        *([LED_AMBER] * 4), *([LED_GREEN] * 4),   # Row 3: PAN 1-4 (Amber)        | OCTAVE 1-4 (Green)
    ]

    # Page 3 (User 3): Circuit, Sync & Ensemble Lab (`CH 16` Non-Destructive Performance Macros)
    lcxl_s3_knobs = [
        *[lc_pot(cc, 16) for cc in (92, 93, 94, 95, 76, 77, 78, 79)],  # Row 1: FILTER 1-4 | CROSS-PIN 1-4
        *[lc_pot(cc, 16) for cc in (60, 61, 62, 63, 84, 85, 86, 87)],  # Row 2: FOLD 1-4 | RISE / SIREN 1-4
        *[lc_pot(cc, 16) for cc in (72, 80, 98, 81, 91, 90, 82, 83)],  # Row 3: DRIVE/RING/SCREAM/TURBO | SYNC/UNISON/DETUNE/SPREAD
    ]
    lcxl_s3_leds = [
        *([LED_GREEN] * 4), *([LED_AMBER] * 4),                         # Row 1: FILTER 1-4 (Green)    | CROSS-PIN 1-4 (Amber)
        *([LED_RED] * 4), *([LED_YELLOW] * 4),                          # Row 2: FOLD 1-4 (Red)        | RISE 1-4 (Yellow)
        *([LED_RED] * 4), LED_YELLOW, LED_YELLOW, LED_YELLOW, LED_GREEN,  # Row 3: Circuit/Scream (Red)  | Sync/Unison/Detune/Spread
    ]

    # Page 4 (User 4): Rhythm & Percussion Lab (`CH 16` Non-Destructive Performance Macros)
    lcxl_s4_knobs = [
        *[lc_pot(cc, 16) for cc in (44, 45, 46, 47, 48, 49, 50, 51)],  # Row 1: DIVIDE 1-4 | EUCLID 1-4
        *[lc_pot(cc, 16) for cc in (52, 53, 54, 55, 64, 65, 66, 67)],  # Row 2: STUTTER 1-4 | CRUSH 1-4
        *[lc_pot(cc, 16) for cc in (36, 37, 38, 43, 39, 40, 41, 42)],  # Row 3: PUMP/CHASE/SPEED/ROLL | PLUCK/SHORT/SHUF/PING
    ]
    lcxl_s4_leds = [
        *([LED_YELLOW] * 4), *([LED_AMBER] * 4),  # Row 1: DIVIDE 1-4 (Yellow)   | EUCLID 1-4 (Amber)
        *([LED_AMBER] * 4), *([LED_RED] * 4),     # Row 2: STUTTER 1-4 (Amber)   | CRUSH 1-4 (Red)
        *([LED_YELLOW] * 4), *([LED_GREEN] * 4),  # Row 3: Pulse/Speed (Yellow)  | Pluck/Groove (Green)
    ]

    lcxl_slot1 = build_launch_control_xl(
        0, lcxl_s1_knobs, lcxl_faders, lcxl_btns16, lcxl_side_arrows8, lcxl_s1_leds, 1
    )
    lcxl_slot2 = build_launch_control_xl(
        1, lcxl_s2_knobs, lcxl_faders, lcxl_btns16, lcxl_side_arrows8, lcxl_s2_leds, 1
    )
    lcxl_slot3 = build_launch_control_xl(
        2, lcxl_s3_knobs, lcxl_faders, lcxl_btns16, lcxl_side_arrows8, lcxl_s3_leds, 1
    )
    lcxl_slot4 = build_launch_control_xl(
        3, lcxl_s4_knobs, lcxl_faders, lcxl_btns16, lcxl_side_arrows8, lcxl_s4_leds, 1
    )

    # 3. Launchpad X (Poly-Aftertouch) & Launchpad Mini MK3 (Binary Switches -> Touch Faders Only):
    #    - Launchpad X Slot 1 (`Ruido Keybed`): 8x8 CH 16 Pressure Grid A (6-Color RGB Grammar)
    #    - Launchpad Mini MK3 Slot 1 (`Ruido Filter`): 8 Full-Height Vertical RGB Touch Faders
    #      (`LPF 1-4` CC 47-50 + `LP RES 1-4` CC 51-54 on CH 1 — zero expressive slams on 1-bit pads!)
    #    - Slot 2 (`Ruido Console`, both): 24 Discrete Console/Scene/SHIFT/Clear-Macros/Nav Switches
    #      (Rows 8-6, CH 16 Notes 12-35) + 5 Horizontal RGB Touch Faders (LEVEL 1-4 + 360° MORPH)
    #    - Slot 3 (`Ruido Faders`, both): 8 Full-Height Vertical RGB Touch Faders (LEVEL 1-4,
    #      COUPLING, GLO HPF, GLO LPF, 360° SCENE MORPH on CH 1, synced two-way via MIDI OUT CC echo)
    lp_rows: list[list[tuple[int, int] | None]] = [
        [*[(n, 27) for n in range(92, 96)], *[(n, 26) for n in range(96, 100)]],  # Row 8 (Green): FILTER 1-4 | LP/HP/SCREAM/FB
        [*[(n, 47) for n in range(84, 88)], *[(n, 46) for n in range(88, 92)]],   # Row 7 (Blue): OCTAVE 1-4 | SUB/RATIO/UNI/SYNC
        [*[(n, 51) for n in range(76, 80)], *[(n, 50) for n in range(80, 84)]],   # Row 6 (Purple): CROSS 1-4 | RING/TURBO/DET/SPRD
        [*[(n, 7) for n in range(68, 72)], *[(n, 6) for n in range(72, 76)]],     # Row 5 (Red): DUTY 1-4 | DRIVE/STARVE/XOR/SCAT
        [(n, 7) for n in range(60, 68)],                                          # Row 4 (Red): FOLD 1-4 | CRUSH 1-4
        [*[(n, 15) for n in range(52, 56)], *[(n, 1) for n in range(56, 60)]],    # Row 3 (Yellow|White): STUTTER 1-4 | SCENE 1-4
        [(n, 15) for n in range(44, 52)],                                         # Row 2 (Yellow): DIVIDE 1-4 | EUCLID 1-4
        [(n, 14) for n in range(36, 44)],                                         # Row 1 (Yellow): RHYTHM LAB Globals
    ]
    lp_pads64 = [pad for row in lp_rows for pad in row]
    lpx_grid = build_launchpad_custom_mode(0x0C, "Ruido Keybed", 3, lp_pads64)

    lpm_filter_faders8: list[tuple[int, int, bool] | None] = [
        (47, 25, False),  # Col 1: LPF 1 (CC 47, Full Green 25)
        (48, 25, False),  # Col 2: LPF 2 (CC 48, Full Green 25)
        (49, 25, False),  # Col 3: LPF 3 (CC 49, Full Green 25)
        (50, 25, False),  # Col 4: LPF 4 (CC 50, Full Green 25)
        (51, 26, False),  # Col 5: LP RES 1 (CC 51, Med-Bright Green 26)
        (52, 26, False),  # Col 6: LP RES 2 (CC 52, Med-Bright Green 26)
        (53, 26, False),  # Col 7: LP RES 3 (CC 53, Med-Bright Green 26)
        (54, 26, False),  # Col 8: LP RES 4 (CC 54, Med-Bright Green 26)
    ]
    lpm_filter = build_launchpad_custom_mode(
        0x0D, "Ruido Filter", 25, [None] * 64, lpm_filter_faders8, vertical_faders=True
    )

    lp_console_pads64: list[tuple[int, int] | None] = [
        # Top Row (Row 8, pads 0..7): SOLO 1-4 (Yellow 13) | Immediate SCENE 1-4 (Dim White 1)
        (28, 13), (29, 13), (30, 13), (31, 13), (12, 1), (13, 1), (14, 1), (15, 1),
        # 2nd Row (Row 7, pads 8..15): MUTE 1-4 (Green 21) | LATCH (32), TAP (33), RESET (35), PLAY/STOP (34)
        (24, 21), (25, 21), (26, 21), (27, 21), (32, 9), (33, 13), (35, 37), (34, 21),
        # 3rd Row (Row 6, pads 16..23): SHIFT (19), CLR MUTES (16), CLR SOLOS (17), REC LOOP (18) | ▲ ▼ ◄ ► (20..23)
        (19, 9), (16, 7), (17, 15), (18, 5), (20, 46), (21, 46), (22, 50), (23, 50),
        # Rows 5..1 (pads 24..63): reserved for 5 horizontal 8-pad RGB touch faders below
        *([None] * 40),
    ]
    lp_console_faders8: list[tuple[int, int, bool] | None] = [
        None,
        None,
        None,
        (12, 3, False),  # Row 5: LEVEL 1 (CC 12, White 3)
        (13, 3, False),  # Row 4: LEVEL 2 (CC 13, White 3)
        (14, 3, False),  # Row 3: LEVEL 3 (CC 14, White 3)
        (15, 3, False),  # Row 2: LEVEL 4 (CC 15, White 3)
        (87, 9, False),  # Row 1: 360° SCENE MORPH (CC 87, Amber-White 9)
    ]
    lpx_console = build_launchpad_custom_mode(
        0x0C, "Ruido Console", 3, lp_console_pads64, lp_console_faders8, vertical_faders=False
    )
    lpm_console = build_launchpad_custom_mode(
        0x0D, "Ruido Console", 3, lp_console_pads64, lp_console_faders8, vertical_faders=False
    )

    lp_vert_faders8: list[tuple[int, int, bool] | None] = [
        (12, 3, False),   # Col 1: LEVEL 1 (CC 12, White 3)
        (13, 3, False),   # Col 2: LEVEL 2 (CC 13, White 3)
        (14, 3, False),   # Col 3: LEVEL 3 (CC 14, White 3)
        (15, 3, False),   # Col 4: LEVEL 4 (CC 15, White 3)
        (70, 5, False),   # Col 5: RAIL COUPLING (CC 70, Red 5)
        (73, 25, False),  # Col 6: GLO HPF (CC 73, Green 25)
        (74, 25, False),  # Col 7: GLO LPF (CC 74, Green 25)
        (87, 3, False),   # Col 8: 360° SCENE MORPH (CC 87, White 3)
    ]
    lpx_faders = build_launchpad_custom_mode(
        0x0C, "Ruido Faders", 3, [None] * 64, lp_vert_faders8, vertical_faders=True
    )
    lpm_faders = build_launchpad_custom_mode(
        0x0D, "Ruido Faders", 3, [None] * 64, lp_vert_faders8, vertical_faders=True
    )

    # 4. Launchkey Mini MK3 — Custom Pots (LPF 1-4 + LP RES 1-4) & Faceplate-Aligned 16 Pads on CH 16
    #    (Zero non-aftertouch expressive slams; rescues DAW-port-locked Play/Record over USB & TRS!)
    lkm_pots = build_launchkey_mini_pots("Ruido Filter", [47, 48, 49, 50, 51, 52, 53, 54])
    lkm_pads16 = [
        # Top Row (Pads 1-8, beside `►` Scene Launch): Immediate SCENE 1-4 (12..15) + LATCH (32), TAP (33), REC LOOP (18), PLAY/STOP (34)
        (12, 1), (13, 1), (14, 1), (15, 1), (32, 9), (33, 13), (18, 5), (34, 21),
        # Bottom Row (Pads 9-16, beside `Stop Solo Mute`): MUTE 1-4 (Channel-ON Green 21) + SOLO 1-4 (Yellow 13)
        (24, 21), (25, 21), (26, 21), (27, 21), (28, 13), (29, 13), (30, 13), (31, 13),
    ]
    lkm_pads = build_launchkey_mini_pads("Ruido Console", 3, lkm_pads16)

    return {
        "ruido-launch-control-slot1-filter-mix.syx": lc_slot1,
        "ruido-launch-control-slot2-voice-lfo.syx": lc_slot2,
        "ruido-launch-control-slot3-circuit-lab.syx": lc_slot3,
        "ruido-launch-control-slot4-rhythm-lab.syx": lc_slot4,
        "ruido-launch-control-slots1-4.syx": lc_slot1 + lc_slot2 + lc_slot3 + lc_slot4,
        "ruido-launch-control-xl-slot1-voice-filter.syx": lcxl_slot1,
        "ruido-launch-control-xl-slot2-lfo-space.syx": lcxl_slot2,
        "ruido-launch-control-xl-slot3-circuit-lab.syx": lcxl_slot3,
        "ruido-launch-control-xl-slot4-rhythm-lab.syx": lcxl_slot4,
        "ruido-launch-control-xl-slots1-4.syx": lcxl_slot1 + lcxl_slot2 + lcxl_slot3 + lcxl_slot4,
        "ruido-launchpad-x-ch16-grid.syx": lpx_grid,
        "ruido-launchpad-x-slot2-console.syx": lpx_console,
        "ruido-launchpad-x-slot3-faders.syx": lpx_faders,
        "ruido-launchpad-mini-mk3-slot1-filter.syx": lpm_filter,
        "ruido-launchpad-mini-mk3-slot2-console.syx": lpm_console,
        "ruido-launchpad-mini-mk3-slot3-faders.syx": lpm_faders,
        "ruido-launchkey-mini-mk3-pots.syx": lkm_pots,
        "ruido-launchkey-mini-mk3-pads-ch16.syx": lkm_pads,
        **generate_desktop_templates(assert_valid_sysex),
    }


def build_web_js(files: dict[str, bytes]) -> str:
    lines = [
        "// Auto-generated by tools/generate_midi_templates.py — DO NOT EDIT MANUALLY.",
        "window.RUIDO_SYSEX_TEMPLATES = Object.freeze({",
    ]
    for fname, raw in files.items():
        b64 = base64.b64encode(raw).decode("ascii")
        lines.append(f'  "{fname}": "{b64}",')
    lines.append("});\n")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Verify templates on disk are up to date")
    args = parser.parse_args()

    files = generate_all()
    web_js = build_web_js(files)
    if args.check:
        missing_or_stale = []
        for fname, expected in files.items():
            path = OUT_DIR / fname
            if not path.exists() or path.read_bytes() != expected:
                missing_or_stale.append(fname)
        if not WEB_JS_PATH.exists() or WEB_JS_PATH.read_text(encoding="utf-8") != web_js:
            missing_or_stale.append(str(WEB_JS_PATH.relative_to(ROOT)))
        if OUT_DIR.exists():
            for existing in sorted(OUT_DIR.iterdir()):
                if existing.name != "README.md" and existing.name not in files:
                    missing_or_stale.append(f"orphan:{existing.name}")
        if missing_or_stale:
            print(
                f"[FAIL] Stale or missing MIDI templates: {', '.join(missing_or_stale)}",
                file=sys.stderr,
            )
            return 1
        print(f"[MIDI Templates OK] {len(files)} SysEx templates + web bundle verified.")
        return 0

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    for fname, content in files.items():
        path = OUT_DIR / fname
        path.write_bytes(content)
        print(f"  wrote {path.relative_to(ROOT)} ({len(content)} B)")
    WEB_JS_PATH.write_text(web_js, encoding="utf-8")
    print(f"  wrote {WEB_JS_PATH.relative_to(ROOT)} ({len(web_js)} B)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
