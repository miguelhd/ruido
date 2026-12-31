#!/usr/bin/env python3
"""Byte-verified native editor presets & SysEx files for non-Novation desktop MIDI controllers.

Targets:
  1. DJ TechTools Midi Fighter Twister (.mfs + .syx, 4 banks x 16 RGB push-encoders)
  2. Korg nanoKONTROL2 (.nktrl2_data + .syx, Korg Kontrol Editor Scene + 7-bit packed SysEx)
"""

from __future__ import annotations

import struct
from typing import Callable

# Midi Fighter Twister classic colorMap7 indices (verified against DJTT firmware colorMap.c {B,G,R})
MFT_GREEN = (45, 32)
MFT_BLUE = (1, 14)
MFT_PURPLE = (107, 115)
MFT_RED = (85, 78)
MFT_YELLOW = (64, 58)
MFT_WHITE = (127, 19)


def _mft_encoder_record(
    enc_ch_1based: int,
    enc_cc: int,
    sw_cc: int,
    colors: tuple[int, int],
    detent: bool = False,
) -> bytes:
    """Build exact 15-tag (30-byte) Midi Fighter Twister encoder TLV payload (tags 10..24)."""
    active_col, inactive_col = colors
    ind_type = 0 if detent else 1  # 0 = DOT (shows center detent), 1 = BAR
    pairs = (
        (10, 1 if detent else 0),   # HAS_DETENT
        (11, 0),                    # MOVEMENT = DIRECT (high-resolution)
        (12, 0),                    # SWITCH_ACTION = CC_HOLD (momentary 0/127 on Main CH 1)
        (13, 1),                    # SWITCH_CHANNEL = CH 1 (1-based)
        (14, sw_cc & 0x7F),         # SWITCH_NUMBER (CH 1 Switch CC)
        (15, 0),                    # SWITCH_VALUE
        (16, enc_ch_1based & 0x1F), # ENCODER_CHANNEL (1-based: 1 or 16)
        (17, enc_cc & 0x7F),        # ENCODER_NUMBER (CC)
        (18, 1),                    # ENCODER_MIDI_TYPE = SEND_CC (absolute + 0xB0 ring feedback)
        (19, active_col & 0x7F),    # ACTIVE_COLOR
        (20, inactive_col & 0x7F),  # INACTIVE_COLOR
        (21, 63),                   # DETENT_COLOR (warm amber/gold center marker)
        (22, ind_type),             # INDICATOR_DISPLAY_TYPE
        (23, 0),                    # IS_SUPER_KNOB = off
        (24, 4),                    # ENCODER_SHIFT_MIDI_CHANNEL = CH 4
    )
    out = bytearray()
    for tag, val in pairs:
        out.extend((tag & 0x7F, val & 0x7F))
    if len(out) != 30:
        raise AssertionError(f"MFT encoder record must be 30 bytes, got {len(out)}")
    return bytes(out)


def build_midi_fighter_twister(
    assert_sysex: Callable[[bytes, str], None],
) -> tuple[bytes, bytes]:
    """Build Midi Fighter Twister .mfs (2,296 B) and .syx (129 bulk + globals frames)."""
    # Invariant 16 push-switches across all 4 banks (CH 1 Momentary CC Hold):
    #   Row 1: SOLO 1-4 (79..82) | Row 2: MUTE 1-4 (75..78)
    #   Row 3: LATCH, TAP, CLEAR MACROS, PLAY/STOP (61, 62, 119, 63) | Row 4: SCENE 1-4 (83..86)
    sw_ccs16 = [79, 80, 81, 82, 75, 76, 77, 78, 61, 62, 119, 63, 83, 84, 85, 86]

    # 4 Banks x 16 Encoders = 64 Encoders: (ch_1based, cc, color_pair, has_detent)
    bank1 = [
        *[(1, cc, MFT_GREEN, False) for cc in (47, 48, 49, 50)],   # Row 1: LPF 1-4
        *[(1, cc, MFT_GREEN, False) for cc in (51, 52, 53, 54)],   # Row 2: LP RES 1-4
        *[(1, cc, MFT_GREEN, False) for cc in (39, 40, 41, 42)],   # Row 3: HPF 1-4
        *[(1, cc, MFT_WHITE, False) for cc in (12, 13, 14, 15)],   # Row 4: LEVEL 1-4
    ]
    bank2 = [
        *[(1, cc, MFT_BLUE, False) for cc in (16, 17, 18, 19)],    # Row 1: PITCH 1-4
        *[(1, cc, MFT_PURPLE, False) for cc in (102, 103, 104, 105)],  # Row 2: LFO A RATE 1-4
        *[(1, cc, MFT_PURPLE, False) for cc in (106, 107, 108, 109)],  # Row 3: LFO A DEPTH 1-4
        *[(1, cc, MFT_BLUE, True) for cc in (55, 56, 57, 58)],     # Row 4: OCTAVE 1-4 (±4 Oct, detent=64)
    ]
    bank3 = [
        *[(16, cc, MFT_GREEN, False) for cc in (92, 93, 94, 95)],  # Row 1: FILTER 1-4
        *[(16, cc, MFT_RED, False) for cc in (60, 61, 62, 63)],    # Row 2: FOLD 1-4
        *[(16, cc, MFT_BLUE, False) for cc in (84, 85, 86, 87)],   # Row 3: RISE / SIREN 1-4
        (16, 72, MFT_RED, False),                                  # Row 4.1: DRIVE
        (16, 98, MFT_GREEN, False),                                # Row 4.2: SCREAM
        (16, 91, MFT_BLUE, False),                                 # Row 4.3: HARD SYNC
        (16, 90, MFT_BLUE, False),                                 # Row 4.4: UNISON
    ]
    bank4 = [
        *[(16, cc, MFT_YELLOW, False) for cc in (44, 45, 46, 47)], # Row 1: DIVIDE 1-4
        *[(16, cc, MFT_YELLOW, False) for cc in (48, 49, 50, 51)], # Row 2: EUCLID 1-4
        *[(16, cc, MFT_RED, False) for cc in (64, 65, 66, 67)],    # Row 3: CRUSH 1-4
        *[(16, cc, MFT_YELLOW, False) for cc in (36, 37, 39, 43)], # Row 4: PUMP, CHASE, PLUCK, ROLL
    ]

    enc_records: list[bytes] = []
    for bank in (bank1, bank2, bank3, bank4):
        for idx, (ch, cc, col, det) in enumerate(bank):
            enc_records.append(_mft_encoder_record(ch, cc, sw_ccs16[idx], col, det))
    if len(enc_records) != 64:
        raise AssertionError(f"Expected 64 MFT encoder records, got {len(enc_records)}")

    # Global tags:
    #   0=16 (System MIDI Channel = CH 16 so bank-change CC 0..3 never touches OMNI CC 1!),
    #   1=0 (Bank Side Buttons enabled), 2..4=9 (Left side = BANK DOWN), 5..7=8 (Right side = BANK UP),
    #   8=63 (Super Knob Start), 9=127 (Super Knob End), 31=127 (RGB max), 32=127 (Indicator max).
    global_head = bytes([0, 16, 1, 0, 2, 9, 3, 9, 4, 9, 5, 8, 6, 8, 7, 8, 8, 63, 9, 127])
    global_tail = bytes([31, 127, 32, 127])
    root_payload = global_head + enc_records[0] + global_tail
    if len(root_payload) != 54:
        raise AssertionError(f"Expected 54-byte MFT root block, got {len(root_payload)}")

    mfs = bytearray()
    mfs.extend(struct.pack(">H", len(root_payload)))
    mfs.extend(root_payload)
    for enc_id, rec in enumerate(enc_records, start=1):
        mfs.extend(struct.pack(">HBH", enc_id, 1, len(rec)))
        mfs.extend(rec)
    mfs_bytes = bytes(mfs)
    if len(mfs_bytes) != 2296:
        raise AssertionError(f"Expected 2,296-byte MFT .mfs file, got {len(mfs_bytes)}")

    # SysEx bulk encoder push (2 frames per encoder tag 1..64) + final push-globals save frame
    syx = bytearray()
    djtt_hdr = b"\xF0\x00\x01\x79"
    for tag, rec in enumerate(enc_records, start=1):
        part1 = djtt_hdr + bytes([0x04, 0x00, tag, 0x01, 0x02, 24]) + rec[:24] + b"\xF7"
        part2 = djtt_hdr + bytes([0x04, 0x00, tag, 0x02, 0x02, 6]) + rec[24:] + b"\xF7"
        assert_sysex(part1, f"MFT enc {tag} part 1")
        assert_sysex(part2, f"MFT enc {tag} part 2")
        syx.extend(part1)
        syx.extend(part2)
    globals_frame = djtt_hdr + b"\x01" + global_head + global_tail + b"\xF7"
    assert_sysex(globals_frame, "MFT globals")
    syx.extend(globals_frame)
    syx_bytes = bytes(syx)
    assert_sysex(syx_bytes, "Midi Fighter Twister .syx")
    return mfs_bytes, syx_bytes


def _korg_pack_7bit(raw: bytes) -> bytes:
    """Pack 8-bit Korg parameter table bytes into 7-bit MIDI SysEx data groups (1 MSB + 7 low)."""
    out = bytearray()
    for i in range(0, len(raw), 7):
        chunk = raw[i : i + 7]
        msb = 0
        for j, b in enumerate(chunk):
            if b & 0x80:
                msb |= 1 << j
        out.append(msb)
        for b in chunk:
            out.append(b & 0x7F)
    return bytes(out)


def _korg_unpack_7bit(packed: bytes) -> bytes:
    """Inverse of _korg_pack_7bit (matches sc_midi.c process_korg_message for round-trip check)."""
    out = bytearray()
    for i in range(0, len(packed), 8):
        msb = packed[i]
        for j, b in enumerate(packed[i + 1 : i + 8]):
            out.append(b | (0x80 if (msb & (1 << j)) else 0x00))
    return bytes(out)


def build_korg_nanokontrol2(
    assert_sysex: Callable[[bytes, str], None],
) -> tuple[bytes, bytes]:
    """Build Korg nanoKONTROL2 .nktrl2_data (403 B) and .syx (Scene Dump + Scene Write 413 B)."""
    slider_ccs = [12, 13, 14, 15, 70, 73, 74, 87]
    knob_ccs = [47, 48, 49, 50, 51, 52, 53, 54]

    scene = bytearray()
    # [0..2]: Global CH = 0 (CH 1), Control Mode = 0 (CC), LED Mode = 0 (Internal button LEDs)
    scene.extend((0x00, 0x00, 0x00))

    # [3..250]: 8 Strip Groups x 31 bytes (Group Channel = 16 -> Global CH 1)
    for g in range(8):
        scene.append(16)  # Follow Global MIDI Channel (CH 1)
        scene.extend((1, 0, slider_ccs[g], 0, 127, 0))  # Slider: CC, 0..127
        scene.extend((1, 0, knob_ccs[g], 0, 127, 0))    # Knob: CC, 0..127
        # Solo button (S 1..4 = CC 79..82 SOLO 1..4, S 5 = CC 60 Clear All Solos, S 6..8 = Off)
        if g < 4:
            scene.extend((1, 0, 79 + g, 0, 127, 0))
        elif g == 4:
            scene.extend((1, 0, 60, 0, 127, 0))
        else:
            scene.extend((0, 0, 0, 0, 127, 0))
        # Mute button (M 1..4 = CC 75..78 MUTE 1..4, M 5 = CC 59 Clear All Mutes, M 6..8 = Off)
        if g < 4:
            scene.extend((1, 0, 75 + g, 0, 127, 0))
        elif g == 4:
            scene.extend((1, 0, 59, 0, 127, 0))
        else:
            scene.extend((0, 0, 0, 0, 127, 0))
        # Rec button (R 1..4 = Off, R 5..8 = CC 83..86 Immediate SCENE 1..4 + SAVE blink)
        if g >= 4:
            scene.extend((1, 0, 83 + (g - 4), 0, 127, 0))
        else:
            scene.extend((0, 0, 0, 0, 127, 0))

    # [251] (0xFB): Transport Button MIDI Channel = 16 (Follow Global MIDI Channel = CH 1)
    scene.append(16)
    # [252..317]: 11 Transport/Track/Marker/Cycle buttons as Main-Channel Momentary CCs (Assign=1=CC):
    #   PrevTrk=37 (TRACK <), NextTrk=118 (TRACK >), Cycle=61 (LATCH), MkrSet=119 (CLEAR MACROS),
    #   PrevMkr=3 (VIEW ^), NextMkr=9 (VIEW v), Rew=90 (SHIFT Hold), FF=62 (TAP TEMPO),
    #   Stop=63 (PLAY/STOP), Play=63 (PLAY/STOP), Rec=89 (REC KEY LOOP)
    for cc in (37, 118, 61, 119, 3, 9, 90, 62, 63, 63, 89):
        scene.extend((1, 0, cc, 0, 127, 0))

    # [318..338]: Custom DAW Assign parameters 1..5 (127) + 16 reserved zero bytes = 339 B total
    scene.extend((127, 127, 127, 127, 127))
    scene.extend(b"\x00" * 16)
    scene_bytes = bytes(scene)
    if len(scene_bytes) != 339:
        raise AssertionError(f"Expected 339-byte nanoKONTROL2 scene, got {len(scene_bytes)}")

    # Exact 64-byte Korg Kontrol Editor 0840ScnS + 0840ScnD chunk header (verified against real exports)
    kke_hdr = (
        b"0840ScnS \x00\x80\x01\x00\x00\x00\x00\x00\x00\xff\xff\x01\x00\x00\x00S\x01\x00\x00\xff\xff\xff\xff"
        b"0840ScnD \x00S\x01\x00\x00\x00\x00\x00\x00\xff\xff\x01\x00\x00\x00S\x01\x00\x00\xff\xff\xff\xff"
    )
    nktrl2_data = kke_hdr + scene_bytes
    if len(nktrl2_data) != 403:
        raise AssertionError(f"Expected 403-byte .nktrl2_data file, got {len(nktrl2_data)}")

    packed = _korg_pack_7bit(scene_bytes)
    if len(packed) != 388 or _korg_unpack_7bit(packed) != scene_bytes:
        raise AssertionError("Korg 7-bit SysEx packing round-trip mismatch")
    enc_len = len(packed) + 1  # 389 = (0x03 << 7) | 0x05
    dump_pkt = (
        bytes([0xF0, 0x42, 0x40, 0x00, 0x01, 0x13, 0x00, 0x7F, 0x7F, 0x02])
        + bytes([(enc_len >> 7) & 0x7F, enc_len & 0x7F, 0x40])
        + packed
        + b"\xF7"
    )
    write_pkt = bytes([0xF0, 0x42, 0x40, 0x00, 0x01, 0x13, 0x00, 0x1F, 0x11, 0x00, 0xF7])
    assert_sysex(dump_pkt, "Korg nanoKONTROL2 Scene Dump")
    assert_sysex(write_pkt, "Korg nanoKONTROL2 Scene Write")
    syx_bytes = dump_pkt + write_pkt
    if len(syx_bytes) != 413:
        raise AssertionError(f"Expected 413-byte nanoKONTROL2 .syx, got {len(syx_bytes)}")
    return nktrl2_data, syx_bytes


def generate_desktop_templates(
    assert_sysex: Callable[[bytes, str], None],
) -> dict[str, bytes]:
    mft_mfs, mft_syx = build_midi_fighter_twister(assert_sysex)
    nkl_data, nkl_syx = build_korg_nanokontrol2(assert_sysex)
    return {
        "ruido-midi-fighter-twister.mfs": mft_mfs,
        "ruido-midi-fighter-twister.syx": mft_syx,
        "ruido-korg-nanokontrol2.nktrl2_data": nkl_data,
        "ruido-korg-nanokontrol2.syx": nkl_syx,
    }
