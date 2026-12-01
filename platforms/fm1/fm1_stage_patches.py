"""Dinghy HAL, LCD, SPI flash, and USB staging patches for Ruido FM-1 firmware."""

from __future__ import annotations

import pathlib

from fm1_common import GEN_DIR, write_text_if_changed


def replace_once(src: str, old: str, new: str, label: str) -> str:
    cnt = src.count(old)
    if cnt != 1:
        raise SystemExit(f"[FM-1 FAIL] expected 1 occurrence of {label}, found {cnt}")
    return src.replace(old, new, 1)


def _stage_input_hal(fw: pathlib.Path) -> None:
    inp_src = (fw / "hal" / "fm1_input.h").read_text(encoding="utf-8")
    inp_src = replace_once(
        inp_src,
        "#define FM1_DEB_PRESS 2u          /* frames closed in a row: a press (a frame = 11 ticks, ~1.1 ms) */",
        "#define FM1_DEB_PRESS 3u          /* frames closed in a row: a press (a frame = 11 ticks, ~2.2 ms) */",
        "fm1_input.h FM1_DEB_PRESS debounce count",
    )
    inp_src = replace_once(
        inp_src,
        "    fm1__led_lines(0);\n"
        "    fm1_in.raw[p] = (uint8_t)fm1__rows();          /* column p has been latched one tick (the lines dark) */",
        "    fm1__led_lines(0);\n"
        "    if (lit)\n"
        "        fm1__wait(2u);\n"
        "    fm1_in.raw[p] = (uint8_t)fm1__rows();          /* column p has been latched one tick (the lines dark) */",
        "fm1_input.h fm1_input_tick LED turn-off settle",
    )
    inp_src = replace_once(
        inp_src,
        "static void fm1__frame(void)\n"
        "{\n"
        "    uint32_t e;                                    /* (the keys: fm1__keys, as each column is read) */\n"
        "    for (e = 0; e < FM1_NENC; e++) {               /* quadrature decoder + detents */\n"
        "        const uint8_t *m = FM1_ENC[e];\n"
        "        uint32_t cur = ((fm1_in.raw[m[0]] >> m[1]) & 1u) << 1 | ((fm1_in.raw[m[2]] >> m[3]) & 1u);\n"
        "        uint32_t idx;\n"
        "        volatile int8_t *sub = &fm1_in.enc_sub[e];\n"
        "        if (cur != fm1_in.enc_last[e]) {\n"
        "            fm1_in.enc_last[e] = (uint8_t)cur;\n"
        "            fm1_in.enc_still[e] = 0;\n"
        "            continue;\n"
        "        }\n"
        "        if (fm1_in.enc_prev[e] == 0xFF) {          /* first frame: the knob rests here */\n"
        "            fm1_in.enc_prev[e] = (uint8_t)cur;\n"
        "            fm1_in.enc_rest[e] = (uint8_t)cur;\n"
        "        }\n"
        "        if (fm1_in.enc_still[e] < 0xFFFFu && ++fm1_in.enc_still[e] == FM1_REST_FRAMES &&\n"
        "            cur != fm1_in.enc_rest[e]) {\n"
        "            fm1_in.enc_rest[e] = (uint8_t)cur;     /* parked ~1 s off the detent state (held at power-on): */\n"
        "            *sub = 0;                              /* that is the detent. Never a second state (see top) */\n"
        "        }\n"
        "        if (cur == fm1_in.enc_prev[e])\n"
        "            continue;\n"
        "        idx = (uint32_t)fm1_in.enc_prev[e] << 2 | cur;\n"
        "        if ((0x4182u >> idx) & 1u)\n"
        "            (*sub)++;\n"
        "        else if ((0x2814u >> idx) & 1u)\n"
        "            (*sub)--;\n"
        "        else if (*sub > 0)                         /* two states in one sample: a fast turn, */\n"
        "            *sub = (int8_t)(*sub + 2);             /* the way it was going */\n"
        "        else if (*sub < 0)\n"
        "            *sub = (int8_t)(*sub - 2);\n"
        "        fm1_in.enc_prev[e] = (uint8_t)cur;\n"
        "        if (*sub > 100 || *sub < -100)\n"
        "            *sub = 0;                              /* (never off the detent that long) */\n"
        "        if (cur == fm1_in.enc_rest[e]) {           /* back on the detent: whole cycles, a lost transition */\n"
        "            int32_t n = *sub < 0 ? -*sub : *sub;   /* or two forgiven (one click = 4 transitions) */\n"
        "            n = n >= 2 ? (n + 2) / 4 : 0;\n"
        "            fm1_in.enc_steps[e] = (int16_t)(fm1_in.enc_steps[e] + (*sub < 0 ? -n : n));\n"
        "            *sub = 0;\n"
        "        }\n"
        "    }\n"
        "    fm1_in.frames++;\n"
        "}",
        "static void fm1__frame(void)\n"
        "{\n"
        "    uint32_t e;\n"
        "    for (e = 0; e < FM1_NENC; e++) {\n"
        "        const uint8_t *m = FM1_ENC[e];\n"
        "        uint32_t cur = ((fm1_in.raw[m[0]] >> m[1]) & 1u) << 1 | ((fm1_in.raw[m[2]] >> m[3]) & 1u);\n"
        "        uint32_t idx, raw_prev;\n"
        "        int32_t s;\n"
        "        if (fm1_in.enc_prev[e] == 0xFF) {\n"
        "            fm1_in.enc_prev[e] = (uint8_t)cur;\n"
        "            fm1_in.enc_rest[e] = (uint8_t)cur;\n"
        "            fm1_in.enc_last[e] = (uint8_t)cur;\n"
        "            fm1_in.enc_still[e] = 0;\n"
        "            continue;\n"
        "        }\n"
        "        raw_prev = fm1_in.enc_last[e] & 3u;\n"
        "        if (cur != raw_prev) {\n"
        "            fm1_in.enc_last[e] = (uint8_t)cur;\n"
        "            fm1_in.enc_still[e] = 0;\n"
        "            continue;\n"
        "        }\n"
        "        if (cur == fm1_in.enc_prev[e]) {\n"
        "            if (fm1_in.enc_still[e] < 0xFFFFu)\n"
        "                fm1_in.enc_still[e]++;\n"
        "            if (fm1_in.enc_still[e] == FM1_REST_FRAMES && cur != fm1_in.enc_rest[e]) {\n"
        "                fm1_in.enc_rest[e] = (uint8_t)cur;\n"
        "                fm1_in.enc_sub[e] = 0;\n"
        "            }\n"
        "            continue;\n"
        "        }\n"
        "        fm1_in.enc_still[e] = 0;\n"
        "        idx = (uint32_t)fm1_in.enc_prev[e] << 2 | cur;\n"
        "        fm1_in.enc_prev[e] = (uint8_t)cur;\n"
        "        s = fm1_in.enc_sub[e];\n"
        "        if ((0x4182u >> idx) & 1u) {\n"
        "            s++;\n"
        "        } else if ((0x2814u >> idx) & 1u) {\n"
        "            s--;\n"
        "        } else if (s > 0) {\n"
        "            s += 2;\n"
        "        } else if (s < 0) {\n"
        "            s -= 2;\n"
        "        }\n"
        "        if (cur == fm1_in.enc_rest[e]) {\n"
        "            int32_t mag = s < 0 ? -s : s;\n"
        "            int32_t d = mag >= 3 ? (mag + 1) / 4 : 0;\n"
        "            if (d != 0)\n"
        "                fm1_in.enc_steps[e] = (int16_t)(fm1_in.enc_steps[e] + (s < 0 ? -d : d));\n"
        "            s = 0;\n"
        "        } else if (s >= 4) {\n"
        "            fm1_in.enc_steps[e] = (int16_t)(fm1_in.enc_steps[e] + (s / 4));\n"
        "            s %= 4;\n"
        "        } else if (s <= -4) {\n"
        "            fm1_in.enc_steps[e] = (int16_t)(fm1_in.enc_steps[e] - ((-s) / 4));\n"
        "            s = -((-s) % 4);\n"
        "        }\n"
        "        fm1_in.enc_sub[e] = (int8_t)s;\n"
        "    }\n"
        "    fm1_in.frames++;\n"
        "}",
        "fm1_input.h fm1__frame encoder decoder",
    )
    inp_src = replace_once(
        inp_src,
        "    const uint32_t sr = (1u << 1) | (1u << 3) | (1u << 4), row_b = 1u << 7;",
        "    /* Include PA2 (1<<2) alongside 595 lines: active-low 74HC595 /OE + backlight enable at boot. */\n"
        "    const uint32_t sr = (1u << 1) | (1u << 2) | (1u << 3) | (1u << 4), row_b = 1u << 7;",
        "fm1_input.h PA2 74HC595 /OE and backlight active-low",
    )
    inp_src = replace_once(
        inp_src,
        "    fm1__sr_word(0xFFFFu);\n"
        "    for (i = 0; i < FM1_NENC; i++)",
        "    fm1__sr_word(0xFFFFu);\n"
        "    fm1__wait(20u);\n"
        "    for (i = 0; i < FM1_NENC; i++)",
        "fm1_input.h post-init settle wait",
    )
    write_text_if_changed(GEN_DIR / "fm1_input_ruido.h", inp_src)


def _stage_lcd_and_flash(fw: pathlib.Path) -> None:
    lcd_src = (fw / "src" / "lcd.c").read_text(encoding="utf-8")
    lcd_src = replace_once(
        lcd_src,
        "static uint8_t lcd_small[64];",
        "static uint8_t lcd_small[64] __attribute__((aligned(32)));",
        "lcd.c lcd_small 32-byte cache-line alignment",
    )
    lcd_src = replace_once(
        lcd_src,
        "static void lcd_data(const void *p, uint32_t n)\n"
        "{\n"
        "    if (!n)\n"
        "        return;                    /* SPI_CNT = 0 never completes */\n"
        "    lcd_sync();\n"
        "    fm1_lcd_send_data(p, n);\n"
        "    lcd_busy = 1;                  /* completed by lcd_sync */\n"
        "}",
        "static void lcd_data(const void *p, uint32_t n)\n"
        "{\n"
        "    uintptr_t a, e;\n"
        "    if (!n)\n"
        "        return;                    /* SPI_CNT = 0 never completes */\n"
        "    lcd_sync();\n"
        "    /* Flush+invalidate Core 0 write-back D-Cache lines before SPI1 DMA reads RAM. */\n"
        "    a = (uintptr_t)p & ~(uintptr_t)31u;\n"
        "    e = (uintptr_t)p + n;\n"
        "    for (; a < e; a += 32u)\n"
        '        __asm__ volatile("flushinv [%0]" ::"r"(a) : "memory");\n'
        '    __asm__ volatile("ssync\\n\\tcsync" ::: "memory");\n'
        "    fm1_lcd_send_data(p, n);\n"
        "    lcd_busy = 1;                  /* completed by lcd_sync */\n"
        "}",
        "lcd.c lcd_data D-Cache flush before SPI1 DMA",
    )
    lcd_src = replace_once(
        lcd_src,
        "    lcd_small[4] = (uint8_t)(y0 >> 8);       /* own bytes: the x transfer may still read [0..3] */\n"
        "    lcd_small[5] = (uint8_t)y0;\n"
        "    lcd_small[6] = (uint8_t)(y1 >> 8);\n"
        "    lcd_small[7] = (uint8_t)y1;\n"
        "    lcd_cmd(0x2B);\n"
        "    lcd_data(lcd_small + 4, 4);",
        "    lcd_small[32] = (uint8_t)(y0 >> 8);      /* separate 32-byte cache line from x [0..3] */\n"
        "    lcd_small[33] = (uint8_t)y0;\n"
        "    lcd_small[34] = (uint8_t)(y1 >> 8);\n"
        "    lcd_small[35] = (uint8_t)y1;\n"
        "    lcd_cmd(0x2B);\n"
        "    lcd_data(lcd_small + 32, 4);",
        "lcd.c lcd_window separate cache lines for x/y",
    )
    lcd_src = replace_once(
        lcd_src,
        "#else\n"
        "/* ST7789V init: reset, then 16-bit colour, scan direction and IPS inversion;\n"
        " * voltage and gamma stay at the defaults. Format: cmd, n, n data bytes;\n"
        " * cmd 0x00 = wait (data byte: ~ms). */\n"
        "static const uint8_t LCD_SEQ[] = {\n"
        "    0x01, 0,                     /* SWRESET */\n"
        "    0x00, 1, 150,\n"
        "    0x11, 0,                     /* SLPOUT */\n"
        "    0x00, 1, 120,\n"
        "    0x3A, 1, 0x55,               /* COLMOD: RGB565 */\n"
        "    0x36, 1, 0x00,               /* MADCTL: top-left origin, RGB order */\n"
        "    0x21, 0,                     /* INVON: IPS panel */\n"
        "    0x13, 0,                     /* NORON */\n"
        "};\n"
        "#endif",
        "#else\n"
        "/* ST7789V init: exact M-VAVE FM-1 display_setup[] register + gamma initialization;\n"
        " * preserves the 270 ms wait budget (150 ms + 120 ms). lcd_init sends DISPON after clear. */\n"
        "static const uint8_t LCD_SEQ[] = {\n"
        "    0x01, 0,                     /* SWRESET */\n"
        "    0x00, 1, 150,\n"
        "    0x28, 0,                     /* DISPOFF */\n"
        "    0x11, 0,                     /* SLPOUT */\n"
        "    0x00, 1, 120,\n"
        "    0xB2, 5, 0x0C, 0x0C, 0x0C, 0x00, 0x33,\n"
        "    0xB7, 1, 0x56,\n"
        "    0xBB, 1, 0x18,\n"
        "    0xC0, 1, 0x2C,\n"
        "    0xC2, 1, 0x01,\n"
        "    0xC3, 1, 0x1F,\n"
        "    0xC4, 1, 0x20,\n"
        "    0xC6, 1, 0x0F,\n"
        "    0xD0, 2, 0xA6, 0xA1,\n"
        "    0xE0, 14, 0xD0, 0x0D, 0x14, 0x0B, 0x0B, 0x07, 0x3A, 0x44, 0x50, 0x08, 0x13, 0x13, 0x2D, 0x32,\n"
        "    0xE1, 14, 0xD0, 0x0D, 0x14, 0x0B, 0x0B, 0x07, 0x3A, 0x44, 0x50, 0x08, 0x13, 0x13, 0x2D, 0x32,\n"
        "    0x36, 1, 0x00,               /* MADCTL: top-left origin, RGB order */\n"
        "    0x3A, 1, 0x55,               /* COLMOD: RGB565 */\n"
        "    0xE7, 1, 0x00,               /* one data line */\n"
        "    0x51, 1, 0xFF,               /* brightness, full */\n"
        "    0x21, 0,                     /* INVON: IPS panel */\n"
        "    0x13, 0,                     /* NORON */\n"
        "};\n"
        "#endif",
        "lcd.c exact M-VAVE FM-1 ST7789V LCD_SEQ",
    )
    write_text_if_changed(GEN_DIR / "lcd_ruido.c", lcd_src)

    fl_src = (fw / "hal" / "fm1_flash.h").read_text(encoding="utf-8")
    fl_src = replace_once(
        fl_src,
        "RAMINL int fl_wait_ready(uint32_t max_us, uint32_t *took_us)\n"
        "{\n"
        "    uint32_t t0 = T4_CNT, dt;\n"
        "    for (;;) {\n"
        "        dt = (T4_CNT - t0) / 24u;\n"
        "        if (!(fl_rdsr(0x05) & 1u)) { *took_us = dt; return 0; }\n"
        "        if (dt > max_us) { *took_us = dt; return -4; }\n"
        "    }\n"
        "}",
        "RAMINL int fl_wait_ready(uint32_t max_us, uint32_t *took_us)\n"
        "{\n"
        "    uint32_t t0 = T4_CNT, dt;\n"
        "    for (;;) {\n"
        "        dt = (T4_CNT - t0) / 24u;\n"
        "        if (!(fl_rdsr(0x05) & 1u)) { *took_us = dt; return 0; }\n"
        "        if (dt > max_us) {\n"
        "            /* Timeout recovery inside .ram_text (0 calls): reset NOR chip via 0x66/0x99,\n"
        "             * allow tRST settle, restore SFC pin ownership, then core reset cleanly. */\n"
        "            fl_cs(0); fl_tx(0x66); fl_cs(1);\n"
        "            fl_cs(0); fl_tx(0x99); fl_cs(1);\n"
        "            fl_delay(100000u);\n"
        "            IOMAP_CON0 |= 0x20u;\n"
        "            fl_csync();\n"
        "            (*(volatile uint32_t *)0x10000u) |= 0x10u;\n"
        "            for (;;) {}\n"
        "        }\n"
        "    }\n"
        "}",
        "fm1_flash.h fl_wait_ready SPI reset on timeout",
    )
    fl_src = replace_once(
        fl_src,
        "rc = fl_wait_ready(500000u, took_us);     /* generic NOR max 400 ms */",
        "rc = fl_wait_ready(2000000u, took_us);    /* 2 s timeout ceiling before SPI reset */",
        "fm1_flash.h erase4k 2s timeout",
    )
    fl_src = replace_once(
        fl_src,
        "rc = fl_wait_ready(10000u, took_us);      /* generic NOR max 3 ms */",
        "rc = fl_wait_ready(50000u, took_us);      /* 50 ms timeout ceiling before SPI reset */",
        "fm1_flash.h prog 50ms timeout",
    )
    fl_src = replace_once(
        fl_src,
        "static RAMFN int fl_read_ram(uint32_t off, uint8_t *dst, uint32_t n)   /* 0x0B fast read */\n"
        "{\n"
        "    fl_saved_t s; uint32_t i;\n"
        "    if (fl_enter(&s)) return -2;\n"
        "    fl_cs(0); fl_tx(0x0B); fl_addr(off); fl_tx(0xFF);\n"
        "    for (i = 0; i < n; i++) dst[i] = fl_rx();\n"
        "    fl_cs(1);\n"
        "    fl_exit(&s);\n"
        "    return 0;\n"
        "}",
        "static RAMFN int fl_read_ram(uint32_t off, uint8_t *dst, uint32_t n)   /* 0x0B fast read */\n"
        "{\n"
        "    fl_saved_t s; uint32_t i;\n"
        "    if (fl_enter(&s)) return -2;\n"
        "    fl_cs(0); fl_tx(0x0B); fl_addr(off); fl_tx(0xFF);\n"
        "    for (i = 0; i < n; i++) dst[i] = fl_rx();\n"
        "    fl_cs(1);\n"
        "    fl_exit(&s);\n"
        "    return 0;\n"
        "}\n"
        "\n"
        "#ifndef FELUCCA_LOADER\n"
        "static RAMFN int fl_uid_ram(uint8_t *uid8)   /* 0x4B Read Unique ID + 4 dummy bytes */\n"
        "{\n"
        "    fl_saved_t s; uint32_t i;\n"
        "    if (fl_enter(&s)) return -2;\n"
        "    fl_cs(0); fl_tx(0x4B);\n"
        "    for (i = 0; i < 4u; i++) fl_tx(0xFF);\n"
        "    for (i = 0; i < 8u; i++) uid8[i] = fl_rx();\n"
        "    fl_cs(1);\n"
        "    fl_exit(&s);\n"
        "    return 0;\n"
        "}\n"
        "#endif",
        "fm1_flash.h fl_uid_ram SPI NOR 0x4B UID",
    )
    write_text_if_changed(GEN_DIR / "fm1_flash_ruido.h", fl_src)


def _stage_usb(fw: pathlib.Path) -> None:
    usb_src = (fw / "src" / "usb.c").read_text(encoding="utf-8")
    usb_src = replace_once(
        usb_src,
        "#define UA_N 512u                /* ring, frames (16-bit L | R << 16); a power of two */\n"
        "#define UA_PRIME 104u            /* silence ahead of the first rendered frame */\n"
        "#define UA_LO 80u                /* a render may start late: keep a packet and more in hand */\n"
        "#define UA_HI 128u\n"
        "#define UAC_RATE 44100u\n"
        "#if FELUCCA_UAC_48K\n"
        "/* 48 kHz: the same times in 48 kHz frames (x 160 / 147); a render of HALF_FRAMES gives 139..140 frames */\n"
        "#define UA_PRIME48 113u\n"
        "#define UA_LO48 87u\n"
        "#define UA_HI48 139u",
        "#define UA_N 1024u               /* ring, frames (16-bit L | R << 16); a power of two */\n"
        "#define UA_PRIME 256u            /* ~5.8 ms silence ahead of the first rendered frame */\n"
        "#define UA_LO 160u               /* ~3.6 ms floor */\n"
        "#define UA_HI 352u               /* ~8.0 ms ceiling */\n"
        "#define UAC_RATE 44100u\n"
        "#if FELUCCA_UAC_48K\n"
        "/* 48 kHz: the same times in 48 kHz frames (x 160 / 147) */\n"
        "#define UA_PRIME48 280u\n"
        "#define UA_LO48 176u\n"
        "#define UA_HI48 384u",
        "usb.c UAC 1024-frame ring and widened target band",
    )
    usb_src = replace_once(
        usb_src,
        "#define CDC_IF (2 + FELUCCA_UAC)\n"
        "#define UAC_AS_IF 2u\n"
        "#define CFG_LEN (101 + 74 * FELUCCA_CDC + 74 * FELUCCA_UAC + 3 * FELUCCA_UAC_48K)\n"
        "#define USB_NIF (2 + FELUCCA_UAC + 2 * FELUCCA_CDC)\n"
        "#if FELUCCA_CDC\n"
        "static const uint8_t DEV_DESC[18] = {18, 1, 0x00, 0x02, 0xEF, 0x02, 0x01, 64, 0x09, 0x12, 0x01, 0x00,\n"
        "                                     0x01 + 0x10 * (FELUCCA_UAC + FELUCCA_UAC_48K), 0x03, 1, 2, 0, 1};   /* misc/IAD */\n"
        "static const uint8_t CFG_DESC[] = {\n"
        "    9, 2, CFG_LEN & 0xFF, CFG_LEN >> 8, USB_NIF, 1, 0, 0x80, 50,\n"
        "    8, 0x0B, 0, 2 + FELUCCA_UAC, 1, 1, 0, 0,            /* IAD: audio + MIDI (IF 0-1, 0-2) */\n"
        "#else\n"
        "#ifndef FELUCCA_USB_PID\n"
        "#define FELUCCA_USB_PID 0x0001   /* the update loader is 0x0002 */\n"
        "#endif\n"
        "static const uint8_t DEV_DESC[18] = {18, 1, 0x10, 0x01, 0, 0, 0, 64, 0x09, 0x12, FELUCCA_USB_PID & 0xFF,\n"
        "                                     FELUCCA_USB_PID >> 8, 0x00 + 0x10 * (FELUCCA_UAC + FELUCCA_UAC_48K), 0x03,\n"
        "                                     1, 2, 0, 1};\n"
        "static const uint8_t CFG_DESC[] = {\n"
        "    9, 2, CFG_LEN & 0xFF, CFG_LEN >> 8, USB_NIF, 1, 0, 0x80, 50,\n"
        "#endif\n"
        "    9, 4, 0, 0, 0, 1, 1, 0, 0,\n"
        "#if FELUCCA_UAC\n"
        "    10, 0x24, 1, 0x00, 0x01, 31, 0, 2, 1, UAC_AS_IF,    /* AC header 1.00: MIDI + audio streaming */\n"
        "    12, 0x24, 2, 1, 0x03, 0x06, 0, 2, 0x03, 0x00, 0, 0, /* input terminal 1: line, 2 ch (L R) */\n"
        "    9, 0x24, 3, 2, 0x01, 0x01, 0, 1, 0,                 /* output terminal 2: USB streaming, from 1 */\n"
        "#else\n"
        "    9, 0x24, 1, 0x00, 0x01, 9, 0, 1, 1,\n"
        "#endif\n"
        "    9, 4, 1, 0, 2, 1, 3, 0, 0,\n"
        "    7, 0x24, 1, 0x00, 0x01, 0x41, 0x00,\n"
        "    6, 0x24, 2, 1, 1, 0,\n"
        "    6, 0x24, 2, 2, 2, 0,\n"
        "    9, 0x24, 3, 1, 3, 1, 2, 1, 0,\n"
        "    9, 0x24, 3, 2, 4, 1, 1, 1, 0,\n"
        "    9, 5, 0x01, 2, 64, 0, 0, 0, 0,\n"
        "    5, 0x25, 1, 1, 1,\n"
        "    9, 5, 0x81, 2, 64, 0, 0, 0, 0,\n"
        "    5, 0x25, 1, 1, 3,\n"
        "#if FELUCCA_UAC\n"
        "    9, 4, UAC_AS_IF, 0, 0, 1, 2, 0, 0,                  /* IF2 audio streaming, alt 0: no bandwidth */\n"
        "    9, 4, UAC_AS_IF, 1, 1, 1, 2, 0, 0,                  /* alt 1: the stream */\n"
        "    7, 0x24, 1, 2, 1, 0x01, 0x00,                       /* AS general: terminal 2, delay 1, PCM */\n"
        "#if FELUCCA_UAC_48K\n"
        "    14, 0x24, 2, 1, 2, 2, 16, 2, 0x44, 0xAC, 0x00, 0x80, 0xBB, 0x00,   /* type I: 2 ch, 16 bit, 44100 / 48000 */\n"
        "#else\n"
        "    11, 0x24, 2, 1, 2, 2, 16, 1, UAC_RATE & 0xFF, (UAC_RATE >> 8) & 0xFF, UAC_RATE >> 16,\n"
        "                                                        /* type I: 2 ch, 16 bit, one rate */\n"
        "#endif\n"
        "    9, 5, 0x84, 0x05, UAC_MAXP & 0xFF, UAC_MAXP >> 8, 1, 0, 0,   /* EP4 IN isochronous async, 1 ms */\n"
        "    7, 0x25, 1, 0x01, 0, 0, 0,                          /* CS endpoint: sampling frequency control */\n"
        "#endif",
        "#define CDC_IF (2 + FELUCCA_UAC)\n"
        "#define UAC_AS_IF 1u\n"
        "#define MIDI_MS_IF (1u + FELUCCA_UAC)\n"
        "#define CFG_LEN (101 + 74 * FELUCCA_CDC + 74 * FELUCCA_UAC + 3 * FELUCCA_UAC_48K)\n"
        "#define USB_NIF (2 + FELUCCA_UAC + 2 * FELUCCA_CDC)\n"
        "#ifdef FELUCCA_LOADER\n"
        "#define RUIDO_USB_ISERIAL 0\n"
        "#else\n"
        "#define RUIDO_USB_ISERIAL 3\n"
        "#endif\n"
        "#if FELUCCA_CDC\n"
        "static const uint8_t DEV_DESC[18] = {18, 1, 0x00, 0x02, 0xEF, 0x02, 0x01, 64, 0x09, 0x12, 0x01, 0x00,\n"
        "                                     0x03 + 0x10 * (FELUCCA_UAC + FELUCCA_UAC_48K), 0x03, 1, 2, RUIDO_USB_ISERIAL, 1};   /* misc/IAD */\n"
        "static const uint8_t CFG_DESC[] = {\n"
        "    9, 2, CFG_LEN & 0xFF, CFG_LEN >> 8, USB_NIF, 1, 0, 0x80, 50,\n"
        "    8, 0x0B, 0, 2 + FELUCCA_UAC, 1, 1, 0, 0,            /* IAD: audio + MIDI (IF 0-1, 0-2) */\n"
        "#else\n"
        "#ifndef FELUCCA_USB_PID\n"
        "#define FELUCCA_USB_PID 0x0001   /* the update loader is 0x0002 */\n"
        "#endif\n"
        "static const uint8_t DEV_DESC[18] = {18, 1, 0x10, 0x01, 0, 0, 0, 64, 0x09, 0x12, FELUCCA_USB_PID & 0xFF,\n"
        "                                     FELUCCA_USB_PID >> 8, 0x02 + 0x10 * (FELUCCA_UAC + FELUCCA_UAC_48K), 0x03,\n"
        "                                     1, 2, RUIDO_USB_ISERIAL, 1};\n"
        "static const uint8_t CFG_DESC[] = {\n"
        "    9, 2, CFG_LEN & 0xFF, CFG_LEN >> 8, USB_NIF, 1, 0, 0x80, 50,\n"
        "#endif\n"
        "    9, 4, 0, 0, 0, 1, 1, 0, 0,\n"
        "#if FELUCCA_UAC\n"
        "    10, 0x24, 1, 0x00, 0x01, 31, 0, 2, UAC_AS_IF, MIDI_MS_IF, /* AC header 1.00: audio streaming (IF1) + MIDI (IF2) */\n"
        "    12, 0x24, 2, 1, 0x03, 0x06, 0, 2, 0x03, 0x00, 0, 0, /* input terminal 1: line, 2 ch (L R) */\n"
        "    9, 0x24, 3, 2, 0x01, 0x01, 0, 1, 0,                 /* output terminal 2: USB streaming, from 1 */\n"
        "#else\n"
        "    9, 0x24, 1, 0x00, 0x01, 9, 0, 1, MIDI_MS_IF,\n"
        "#endif\n"
        "#if FELUCCA_UAC\n"
        "    9, 4, UAC_AS_IF, 0, 0, 1, 2, 0, 0,                  /* IF1 audio streaming, alt 0: no bandwidth */\n"
        "    9, 4, UAC_AS_IF, 1, 1, 1, 2, 0, 0,                  /* alt 1: the stream */\n"
        "    7, 0x24, 1, 2, 1, 0x01, 0x00,                       /* AS general: terminal 2, delay 1, PCM */\n"
        "#if FELUCCA_UAC_48K\n"
        "    14, 0x24, 2, 1, 2, 2, 16, 2, 0x44, 0xAC, 0x00, 0x80, 0xBB, 0x00,   /* type I: 2 ch, 16 bit, 44100 / 48000 */\n"
        "#else\n"
        "    11, 0x24, 2, 1, 2, 2, 16, 1, UAC_RATE & 0xFF, (UAC_RATE >> 8) & 0xFF, UAC_RATE >> 16,\n"
        "                                                        /* type I: 2 ch, 16 bit, one rate */\n"
        "#endif\n"
        "    9, 5, 0x84, 0x05, UAC_MAXP & 0xFF, UAC_MAXP >> 8, 1, 0, 0,   /* EP4 IN isochronous async, 1 ms */\n"
        "    7, 0x25, 1, 0x01, 0, 0, 0,                          /* CS endpoint: sampling frequency control */\n"
        "#endif\n"
        "    9, 4, MIDI_MS_IF, 0, 2, 1, 3, 0, 0,\n"
        "    7, 0x24, 1, 0x00, 0x01, 0x41, 0x00,\n"
        "    6, 0x24, 2, 1, 1, 0,\n"
        "    6, 0x24, 2, 2, 2, 0,\n"
        "    9, 0x24, 3, 1, 3, 1, 2, 1, 0,\n"
        "    9, 0x24, 3, 2, 4, 1, 1, 1, 0,\n"
        "    9, 5, 0x01, 2, 64, 0, 0, 0, 0,\n"
        "    5, 0x25, 1, 1, 1,\n"
        "    9, 5, 0x81, 2, 64, 0, 0, 0, 0,\n"
        "    5, 0x25, 1, 1, 3,",
        "usb.c UAC-first descriptors + iSerialNumber + bcdDevice bump",
    )
    usb_src = replace_once(
        usb_src,
        "static const uint8_t DEV_DESC_PLAIN[18] = {18, 1, 0x10, 0x01, 0, 0, 0, 64, 0x09, 0x12, 0x01, 0x00,\n"
        "                                           0x00 + 0x10 * (FELUCCA_UAC + FELUCCA_UAC_48K), 0x03, 1, 2, 0, 1};",
        "static const uint8_t DEV_DESC_PLAIN[18] = {18, 1, 0x10, 0x01, 0, 0, 0, 64, 0x09, 0x12, 0x01, 0x00,\n"
        "                                           0x02 + 0x10 * (FELUCCA_UAC + FELUCCA_UAC_48K), 0x03, 1, 2, RUIDO_USB_ISERIAL, 1};",
        "usb.c DEV_DESC_PLAIN sync",
    )
    usb_src = replace_once(
        usb_src,
        "static const uint8_t STR2[] = {16, 3, 'F', 0, 'e', 0, 'l', 0, 'u', 0, 'c', 0, 'c', 0, 'a', 0};",
        "static const uint8_t STR2[] = {22, 3, 'R', 0, 'u', 0, 'i', 0, 'd', 0, 'o', 0, ' ', 0, 'F', 0, 'M', 0, '-', 0, '1', 0};\n"
        "#ifndef FELUCCA_LOADER\n"
        "static uint8_t STR3[34] = {\n"
        "    34, 3,\n"
        "    'R', 0, 'U', 0, 'I', 0, 'D', 0, 'O', 0, 'F', 0, 'M', 0, '1', 0,\n"
        "    '0', 0, '0', 0, '0', 0, '0', 0, '0', 0, '3', 0, '1', 0, '2', 0,\n"
        "};\n"
        "static void usb_set_serial_uid(const uint8_t uid[8])\n"
        "{\n"
        '    static const char HEX[] = "0123456789ABCDEF";\n'
        "    uint32_t i;\n"
        "    for (i = 0; i < 8u; i++) {\n"
        "        STR3[2u + i * 4u] = (uint8_t)HEX[uid[i] >> 4];\n"
        "        STR3[4u + i * 4u] = (uint8_t)HEX[uid[i] & 0xFu];\n"
        "    }\n"
        "}\n"
        "#endif",
        "usb.c STR2 + STR3 USB serial descriptor",
    )
    usb_src = replace_once(
        usb_src,
        "        case 2:\n"
        "            *d = STR2;\n"
        "            *l = sizeof STR2;\n"
        "            return 1;\n"
        "        default:",
        "        case 2:\n"
        "            *d = STR2;\n"
        "            *l = sizeof STR2;\n"
        "            return 1;\n"
        "#ifndef FELUCCA_LOADER\n"
        "        case 3:\n"
        "            *d = STR3;\n"
        "            *l = sizeof STR3;\n"
        "            return 1;\n"
        "#endif\n"
        "        default:",
        "usb.c get_desc STR3 case",
    )
    usb_src = replace_once(
        usb_src,
        "static void sie_wr(uint32_t r, uint32_t v)",
        "static __attribute__((noinline)) void sie_wr(uint32_t r, uint32_t v)",
        "usb.c sie_wr noinline",
    )
    usb_src = replace_once(
        usb_src,
        "static uint32_t sie_rd(uint32_t r)",
        "static __attribute__((noinline)) uint32_t sie_rd(uint32_t r)",
        "usb.c sie_rd noinline",
    )
    usb_src = replace_once(
        usb_src,
        "    if (csr & 0x04u) {                                  /* SentStall */\n"
        "        sie_wr(S_CSR0, 0);\n"
        "        usb.e0_tx = 0;\n"
        "#if FELUCCA_CDC\n"
        "        cdc.e0_rx = 0;\n"
        "#endif\n"
        "#if FELUCCA_UAC\n"
        "        uac.e0_rx = 0;\n"
        "#endif\n"
        "        return;\n"
        "    }",
        "    if (csr & 0x04u) {                                  /* SentStall */\n"
        "        sie_wr(S_CSR0, 0);\n"
        "        usb.e0_tx = 0;\n"
        "#if FELUCCA_CDC\n"
        "        cdc.e0_rx = 0;\n"
        "#endif\n"
        "#if FELUCCA_UAC\n"
        "        uac.e0_rx = 0;\n"
        "#endif\n"
        "        csr = sie_rd(S_CSR0);                           /* re-read CSR0 for concurrent SETUP */\n"
        "    }",
        "usb.c ep0_service SentStall re-read",
    )
    usb_src = replace_once(
        usb_src,
        "    if (uac.fill_min > hi) {\n"
        "        n++;\n"
        "        uac.adj_up++;\n"
        "    } else if (uac.fill_min < lo) {\n"
        "        n--;\n"
        "        uac.adj_down++;\n"
        "    }",
        "#ifndef RUIDO_CUSTOM_UAC_SERVO\n"
        "    if (uac.fill_min > hi) {\n"
        "        n++;\n"
        "        uac.adj_up++;\n"
        "    } else if (uac.fill_min < lo) {\n"
        "        n--;\n"
        "        uac.adj_down++;\n"
        "    }\n"
        "#else\n"
        "    (void)lo;\n"
        "    (void)hi;\n"
        "#endif",
        "usb.c uac_packet RUIDO_CUSTOM_UAC_SERVO guard",
    )
    write_text_if_changed(GEN_DIR / "usb_ruido.c", usb_src)


def stage_hal_and_usb(fw: pathlib.Path) -> None:
    """Stage Patched HAL, LCD, Flash, and USB sources into `GEN_DIR`."""
    _stage_input_hal(fw)
    _stage_lcd_and_flash(fw)
    _stage_usb(fw)
