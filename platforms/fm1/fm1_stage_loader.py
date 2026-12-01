"""Stage Dinghy platform sources and incrementally build standalone RAM `loader.bin` (`ota.bin`)."""

from __future__ import annotations

import hashlib
import pathlib
import struct
import subprocess

from fm1_common import (
    FM1_DIR,
    GEN_DIR,
    LDR_DIR,
    LOADER_LOAD,
    LOADER_NAME,
    OTA_MAX_BYTES,
    REQUIRED_JEDEC_IDS,
    CompileSpec,
    compile_cached_jobs,
    crc16_ccitt,
    ldr_head,
    run_cmd,
    write_text_if_changed,
)
from fm1_stage_patches import replace_once, stage_hal_and_usb


def stage_platform_sources(fw: pathlib.Path) -> None:
    """Stage HAL/USB patches plus `recovery_ruido.c` and `platform_ruido.c`."""
    stage_hal_and_usb(fw)

    rec_src = (fw / "src" / "recovery.c").read_text(encoding="utf-8")
    rec_src = replace_once(
        rec_src,
        "    lcd_init();\n"
        "    lcd_fill(0, 0, 240, 240, C_BLACK);\n"
        '    draw_text_box(0, 64, 240, &FONT_S, APP_NAME " USB RESCUE", C_WHITE, 1);\n'
        '    draw_text_box(0, 96, 240, &FONT_S, "CONNECT USB", C_WHITE, 1);\n'
        "    draw_text_box(0, 124, 240, &FONT_S,\n"
        '                  flash_ok ? "OPEN THE INSTALLER" : "UNKNOWN FLASH", C_WHITE, 1);\n'
        '    draw_text_box(0, 164, 240, &FONT_S, "AUDIO OFF", C_WHITE, 1);\n'
        "    lcd_sync();",
        "    lcd_init();\n    ruido_fm1_plat_rescue_show(flash_ok);",
        "recovery_main screen block",
    )
    if "draw_text_box" in rec_src:
        raise SystemExit("[FM-1 FAIL] recovery_ruido.c still references draw_text_box")
    write_text_if_changed(GEN_DIR / "recovery_ruido.c", rec_src)

    plat_src = (fw / "src" / "platform.c").read_text(encoding="utf-8")
    plat_src = replace_once(
        plat_src,
        "static void ota_show(uint32_t step, int32_t code)\n"
        "{\n"
        "#if BOARD_SMK37   /* step 5 stays on screen while the loader writes the flash: say so */\n"
        '    static const char *const STEP[] = {"", "PACKAGE", "CHECK HEAD", "LOADER", "CONFIRM", "UPDATING..."};\n'
        "#else\n"
        '    static const char *const STEP[] = {"", "PACKAGE", "CHECK HEAD", "LOADER", "CONFIRM", "RESTART"};\n'
        "#endif\n"
        "    if (recovery_active) return;\n"
        "    lcd_fill(0, 0, 240, 240, C_BLACK);\n"
        '    draw_text_box(0, 92, 240, &FONT_S, "UPDATE", C_WHITE, 1);\n'
        "    if (step < 9u)\n"
        "        draw_text_box(0, 124, 240, &FONT_S, STEP[step < 6u ? step : 0], C_WHITE, 1);\n"
        "    else\n"
        '        draw_text_box(0, 124, 240, &FONT_S, code == 1 ? "DRY RUN OK" : "FAILED", C_WHITE, 1);\n'
        "}",
        "static void ota_show(uint32_t step, int32_t code)\n"
        "{\n"
        "    ruido_fm1_plat_ota_show(step, code);\n"
        "}",
        "ota_show screen block",
    )
    plat_src = replace_once(
        plat_src,
        "static void ota_commit(const uint8_t *parm)\n"
        "{\n"
        "    bootguard_clear(&bootguard);\n"
        "    usb_detach();\n"
        "    fm1_delay_ms(30);\n"
        "    fm1_enter_update(parm);\n"
        "}",
        "static void ota_commit(const uint8_t *parm)\n"
        "{\n"
        "    bootguard_clear(&bootguard);\n"
        "    fm1_crash.magic = 0u;\n"
        "    fm1_crash.early = 0u;\n"
        "    ruido_fm1_plat_fault_quiesce();\n"
        "    usb_detach();\n"
        "    fm1_delay_ms(30);\n"
        "    fm1_enter_update(parm);\n"
        "}",
        "ota_commit quiesce block",
    )
    plat_src = replace_once(
        plat_src,
        '#include "fm1_input.h"',
        '#include "fm1_input_ruido.h"',
        "fm1_input.h include",
    )
    plat_src = replace_once(
        plat_src,
        '#include "lcd.c"',
        '#include "lcd_ruido.c"',
        "lcd.c include",
    )
    plat_src = replace_once(
        plat_src,
        '#include "fm1_flash.h"',
        '#include "fm1_flash_ruido.h"',
        "fm1_flash.h include",
    )
    plat_src = replace_once(
        plat_src,
        '#include "usb.c"',
        '#include "usb_ruido.c"',
        "usb.c include",
    )
    plat_src = replace_once(
        plat_src,
        '#include "recovery.c"',
        '#include "recovery_ruido.c"',
        "recovery.c include",
    )
    plat_src = replace_once(
        plat_src,
        "        lcd_fill(0, 0, 240, 240, C_BLACK);\n"
        '        draw_text_box(0, 110, 240, &FONT_S, "UBOOT (USB)", C_WHITE, 1);',
        "        ruido_fm1_plat_uboot_show();",
        "uboot_req screen block",
    )
    plat_src = replace_once(
        plat_src,
        "static void fm1_fault(const fm1_crash_t *c)\n"
        "{\n"
        "    char b[12];\n"
        "    uint32_t i, t0, v[3] = {c->vec, c->pc, c->rets};\n"
        "    fm1_audio_stop();\n"
        "    lcd_fill(0, 0, 240, 240, RGB(160, 0, 0));\n"
        '    draw_text_box(0, 20, 240, &FONT_S, APP_NAME " CRASH", C_WHITE, 1);\n'
        "    for (i = 0; i < 3u; i++) {\n"
        "        uint32_t k;\n"
        '        for (k = 0; k < 8u; k++) b[k] = "0123456789ABCDEF"[(v[i] >> (28u - 4u * k)) & 15u];\n'
        "        b[8] = 0;\n"
        "        draw_text_box(10, 60 + i * 20, 220, &FONT_S, b, C_WHITE, 0);\n"
        "    }\n"
        "    t0 = fm1_ticks();\n"
        "    while ((uint32_t)(fm1_ticks() - t0) < 8000u * 1000u * FM1_TICKS_PER_US)\n"
        "        fm1_wdt_feed();\n"
        "    fm1_reboot();\n"
        "}",
        "static void fm1_fault(const fm1_crash_t *c)\n"
        "{\n"
        "    uint32_t t0;\n"
        "    ruido_fm1_plat_fault_quiesce();\n"
        "    fm1_audio_stop();\n"
        "    ruido_fm1_plat_fault_show(c->vec, c->pc, c->rets);\n"
        "    fm1_input_init();\n"
        "    t0 = fm1_ticks();\n"
        "    while ((uint32_t)(fm1_ticks() - t0) < 8000u * 1000u * FM1_TICKS_PER_US) {\n"
        "        fm1_wdt_feed();\n"
        "        fm1_input_scan();\n"
        "        if ((uint32_t)(fm1_ticks() - t0) >= 400u * 1000u * FM1_TICKS_PER_US &&\n"
        "            bootguard_manual(fm1_in.buttons)) {\n"
        "            bootguard.magic = BOOTGUARD_MAGIC;\n"
        "            bootguard.failed = 2u;\n"
        "            bootguard.pending = 1u;\n"
        "            break;\n"
        "        }\n"
        "    }\n"
        "    fm1_reboot();\n"
        "}",
        "fm1_fault screen block",
    )
    plat_src = replace_once(
        plat_src,
        "    if (in_audio) {\n"
        "        if (usb_due)\n"
        "            UAC_ONLY(uac_service());\n"
        "        return;\n"
        "    }",
        "    if (in_audio) {\n"
        "        if (usb_due) {\n"
        "            UAC_ONLY(uac_service());\n"
        "            usb_poll();\n"
        "        }\n"
        "        return;\n"
        "    }",
        "fm1_timer5_irq in_audio usb_poll",
    )
    plat_src = replace_once(
        plat_src,
        "static int32_t abuf[2u * HALF_WORDS] __attribute__((aligned(4)));\n"
        "static volatile int32_t master_q12 = 2048;",
        "static int32_t abuf[2u * HALF_WORDS] __attribute__((aligned(32)));\n"
        "static volatile int32_t master_q12 = 4096;\n"
        "static volatile int32_t ruido_raw_master_q12 = 2048;",
        "abuf 32-byte alignment and master_q12 unity isolation",
    )
    plat_src = replace_once(
        plat_src,
        "        for (i = 0; i < HALF_WORDS; i++)\n"
        "            o[i] <<= 7;\n"
        "        fm1_audio_ack_half();",
        "        for (i = 0; i < HALF_WORDS; i++)\n"
        "            o[i] = (int32_t)((uint32_t)o[i] << 8u);\n"
        "        for (i = 0; i < HALF_WORDS * sizeof(int32_t); i += 32u) {\n"
        "            const char *dl = (const char *)o + i;\n"
        '            __asm__ volatile("flushinv [%0]" ::"r"(dl) : "memory");\n'
        "        }\n"
        '        __asm__ volatile("ssync\\n\\tcsync" ::: "memory");\n'
        "        fm1_audio_ack_half();",
        "fm1_alnk0_irq abuf <<8 scaling and D-Cache flush before DMA handoff",
    )
    plat_src = replace_once(
        plat_src,
        "        master_q12 = (int32_t)((k10 * k10) >> 8);",
        "        ruido_raw_master_q12 = (int32_t)((k10 * k10) >> 8);",
        "platform_poll master_q12 decoupled pot target",
    )
    plat_src = replace_once(
        plat_src,
        "    if (boot_mode == BOOT_ROM)\n"
        "        fm1_enter_uboot();",
        "    if (boot_mode == BOOT_ROM)\n"
        "        boot_mode = BOOT_RECOVERY;",
        "fm1_cstart boot_mode BOOT_ROM fallback",
    )
    plat_src = replace_once(
        plat_src,
        "    flash_ok = FL_JEDEC_OK(FL_FAR(fl_jedec_ram)());\n"
        "#endif\n"
        "    ota_boot_cleanup();",
        "    flash_ok = FL_JEDEC_OK(FL_FAR(fl_jedec_ram)());\n"
        "    if (flash_ok) {\n"
        "        /* Read 64-bit SPI NOR UID while IRQs stay disabled in fm1_cstart (no premature sti). */\n"
        "        uint8_t uid[8] = {0};\n"
        "        uint32_t ui;\n"
        "        int any_nonzero = 0, any_nonff = 0;\n"
        "        (void)FL_FAR(fl_uid_ram)(uid);\n"
        "        for (ui = 0; ui < 8u; ui++) {\n"
        "            if (uid[ui] != 0x00u)\n"
        "                any_nonzero = 1;\n"
        "            if (uid[ui] != 0xFFu)\n"
        "                any_nonff = 1;\n"
        "        }\n"
        "        if (any_nonzero && any_nonff)\n"
        "            usb_set_serial_uid(uid);\n"
        "    }\n"
        "#endif\n"
        "    ota_boot_cleanup();",
        "platform usb_set_serial_uid from SPI NOR 0x4B UID",
    )
    if "draw_text_box(" in plat_src:
        raise SystemExit("[FM-1 FAIL] platform_ruido.c still calls draw_text_box")
    write_text_if_changed(GEN_DIR / "platform_ruido.c", plat_src)


def detect_ldr_size_opt(clang_bin: str, cxx_std: str) -> str:
    res = subprocess.run(
        [clang_bin, "-target", "pi32v2", "-x", "c++", cxx_std, "-Oz", "-fsyntax-only", "-"],
        input="int kOptTest = 0;\n",
        capture_output=True,
        text=True,
        check=False,
    )
    return "-Oz" if res.returncode == 0 else "-Os"


def build_loader(
    tc: pathlib.Path,
    dinghy_dir: pathlib.Path,
    lz4blk_mod,
    cxx_std: str,
    file_sha_cache: dict[pathlib.Path, str],
    rebuild: bool = False,
) -> tuple[bytes, int, int]:
    LDR_DIR.mkdir(parents=True, exist_ok=True)
    clang = str(tc / "pi32v2" / "bin" / "clang")
    ld = str(tc / "pi32v2" / "bin" / "ld")
    objcopy = str(tc / "common" / "bin" / "objcopy")
    objdump = str(tc / "common" / "bin" / "objdump")
    fw = dinghy_dir / "firmware"
    ldr_src = fw / "loader"

    ldr_core_text = (ldr_src / "ldr_core.c").read_text(encoding="utf-8")
    ldr_core_text = replace_once(
        ldr_core_text,
        "static int ldr_pass(void)\n"
        "{\n"
        "    static uint8_t hdr[0x400], sec[0x1000], cur[0x1000];\n"
        "    uint32_t i, k, fl_off, fl_size, ota_off, ota_len, key, s, n, want, crc = 0, done = 0;",
        "static int ldr_write_sec(uint32_t s, const uint8_t *sec, uint8_t *cur, uint32_t pre_erased)\n"
        "{\n"
        "    uint32_t tries, k;\n"
        "    for (tries = 0; tries < 2u; tries++) {\n"
        "        if ((tries > 0u || !pre_erased) && ldr_erase(s))\n"
        "            return -9;\n"
        "        for (k = 0; k < 0x1000u; k += 256u)\n"
        "            if (ldr_prog(s + k, sec + k, 256))\n"
        "                return -10;\n"
        "        if (ldr_fread(s, cur, 0x1000u))\n"
        "            return -8;\n"
        "        if (ota_memeq(sec, cur, 0x1000u))\n"
        "            return 0;\n"
        "    }\n"
        "    return -11;                                  /* verify failed twice */\n"
        "}\n"
        "\n"
        "static int ldr_pass(void)\n"
        "{\n"
        "    static uint8_t hdr[0x400], sec[0x1000], cur[0x1000];\n"
        "    uint32_t i, k, fl_off, fl_size, ota_off, ota_len, key, s, n, want, crc = 0, done = 0;\n"
        "    uint32_t write_sec0 = 0, sec0_erased = 0;\n"
        "    uint16_t sec0_crc = 0;",
        "ldr_core.c ldr_write_sec + sec0 state tracking",
    )
    ldr_core_text = replace_once(
        ldr_core_text,
        "        if (!ota_memeq(sec, cur, 0x1000u)) {\n"
        "            uint32_t tries;\n"
        "            for (tries = 0; tries < 2u; tries++) {\n"
        "                if (ldr_erase(s))\n"
        "                    return -9;\n"
        "                for (k = 0; k < 0x1000u; k += 256u)\n"
        "                    if (ldr_prog(s + k, sec + k, 256))\n"
        "                        return -10;\n"
        "                if (ldr_fread(s, cur, 0x1000u))\n"
        "                    return -8;\n"
        "                if (ota_memeq(sec, cur, 0x1000u))\n"
        "                    break;\n"
        "            }\n"
        "            if (tries == 2u)\n"
        "                return -11;                              /* verify failed twice */\n"
        "        }\n"
        "        done += 0x1000u;\n"
        "        ldr_progress(done, LDR_APP_HI - LDR_APP_LO);",
        "        if (!ota_memeq(sec, cur, 0x1000u)) {\n"
        "            if (s == LDR_APP_LO) {\n"
        "                /* Erase first app sector (0x4000) before touching 0x5000+ so an interrupted\n"
        "                 * update never leaves stale entry code paired with half-written bodies. */\n"
        "                uint32_t all_ff = 1u;\n"
        "                sec0_crc = ota_crc16(sec, 0x1000u, 0);\n"
        "                for (k = 0; k < 0x1000u; k++) {\n"
        "                    if (cur[k] != 0xFFu) {\n"
        "                        all_ff = 0u;\n"
        "                        break;\n"
        "                    }\n"
        "                }\n"
        "                if (!all_ff && ldr_erase(LDR_APP_LO))\n"
        "                    return -9;\n"
        "                sec0_erased = 1u;\n"
        "                write_sec0 = 1u;\n"
        "            } else if ((rc = ldr_write_sec(s, sec, cur, 0u)) != 0) {\n"
        "                return rc;\n"
        "            }\n"
        "        }\n"
        "        if (s != LDR_APP_LO || !write_sec0) {\n"
        "            done += 0x1000u;\n"
        "            ldr_progress(done, LDR_APP_HI - LDR_APP_LO);\n"
        "        }",
        "ldr_core.c erase 0x4000 first defer program",
    )
    ldr_core_text = replace_once(
        ldr_core_text,
        "    if (crc != want)\n"
        "        return LDR_EBADPKG;\n"
        "    for (i = 0; i < 4u; i++)",
        "    if (crc != want)\n"
        "        return LDR_EBADPKG;\n"
        "    if (write_sec0) {\n"
        "        /* Re-read and verify 0x4000 CRC against pass 1 before final flash commit. */\n"
        "        for (k = 0; k < 0x1000u; k += 512u)\n"
        "            if (ota_read(fl_off + LDR_APP_LO + k, sec + k, 512))\n"
        "                return -7;\n"
        "        if (ota_crc16(sec, 0x1000u, 0) != sec0_crc)\n"
        "            return LDR_EBADPKG;\n"
        "        if ((rc = ldr_write_sec(LDR_APP_LO, sec, cur, sec0_erased)) != 0)\n"
        "            return rc;\n"
        "        done += 0x1000u;\n"
        "        ldr_progress(done, LDR_APP_HI - LDR_APP_LO);\n"
        "    }\n"
        "    for (i = 0; i < 4u; i++)",
        "ldr_core.c program 0x4000 last after CRC",
    )
    write_text_if_changed(LDR_DIR / "ldr_core_ruido.c", ldr_core_text)

    ldr_c_text = (ldr_src / "loader.c").read_text(encoding="utf-8")
    if ldr_c_text.count('#include "../src/') < 3:
        raise SystemExit("[FM-1 FAIL] unexpected ../src/ includes in loader.c")
    ldr_c_text = ldr_c_text.replace('#include "../src/', '#include "')
    ldr_c_text = replace_once(
        ldr_c_text,
        '#include "fm1_flash.h"',
        '#include "fm1_flash_ruido.h"',
        "loader.c fm1_flash.h include",
    )
    ldr_c_text = replace_once(
        ldr_c_text,
        '#include "usb.c"',
        '#include "usb_ruido.c"',
        "loader.c usb.c include",
    )
    ldr_c_text = replace_once(
        ldr_c_text,
        '#include "lcd.c"',
        '#include "lcd_ruido.c"',
        "loader.c lcd.c include",
    )
    ldr_c_text = replace_once(
        ldr_c_text,
        '#include "ldr_screen.c"',
        '#include "fm1_ldr_screen.h"',
        "loader.c ldr_screen.c include",
    )
    ldr_c_text = replace_once(
        ldr_c_text,
        '#include "ldr_core.c"',
        '#include "ldr_core_ruido.c"',
        "loader.c ldr_core.c include",
    )
    staged_ldr_c = LDR_DIR / "loader_ruido.c"
    write_text_if_changed(staged_ldr_c, ldr_c_text)

    cflags = [
        "-target",
        "pi32v2",
        "-Os",
        "-ffunction-sections",
        "-fdata-sections",
        "-fno-builtin",
        "-Wall",
        "-Wno-unused-function",
        f"-I{FM1_DIR}",
        f"-I{GEN_DIR}",
        f"-I{LDR_DIR}",
        f"-I{ldr_src}",
        f"-I{fw / 'hal'}",
        f"-I{fw / 'src'}",
    ]
    ldr_opt_flag = detect_ldr_size_opt(clang, cxx_std)
    ldr_cxxflags = [
        "-target",
        "pi32v2",
        cxx_std,
        ldr_opt_flag,
        "-DRUIDO_LDR_SUBSET=1",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-Wno-missing-braces",
        "-Wglobal-constructors",
        "-Wexit-time-destructors",
        "-fno-exceptions",
        "-fno-rtti",
        "-ffunction-sections",
        "-fdata-sections",
        "-fno-threadsafe-statics",
        "-fno-builtin",
        "-nostdinc",
        "-nostdinc++",
        "-isystem",
        "platforms/fm1/libc",
        "-Isrc",
        f"-I{FM1_DIR}",
    ]

    crt0_o = LDR_DIR / "crt0_ldr.o"
    ldr_o = LDR_DIR / "loader.o"
    ops_o = LDR_DIR / "fm1_ops_screen.o"
    ldr_specs = [
        CompileSpec(
            ldr_src / "crt0_ldr.S",
            crt0_o,
            [clang, "-target", "pi32v2", "-c", str(ldr_src / "crt0_ldr.S"), "-o", str(crt0_o)],
            use_depfile=False,
        ),
        CompileSpec(
            staged_ldr_c,
            ldr_o,
            [clang, *cflags, "-c", str(staged_ldr_c), "-o", str(ldr_o)],
        ),
        CompileSpec(
            FM1_DIR / "fm1_ops_screen.cpp",
            ops_o,
            [clang, *ldr_cxxflags, "-c", str(FM1_DIR / "fm1_ops_screen.cpp"), "-o", str(ops_o)],
        ),
    ]
    hits, built = compile_cached_jobs(ldr_specs, file_sha_cache, rebuild=rebuild)

    ldr_ld = ldr_src / "loader.ld"
    ldr_bin = LDR_DIR / "loader.bin"
    ota_path = LDR_DIR / "ota.bin"
    link_stamp = LDR_DIR / "ota.sha256"
    link_h = hashlib.sha256()
    for p in (crt0_o, ldr_o, ops_o, ldr_ld):
        link_h.update(hashlib.sha256(p.read_bytes()).digest())
    link_digest = link_h.hexdigest()

    if not rebuild and ldr_bin.is_file() and ota_path.is_file() and link_stamp.is_file():
        if link_stamp.read_text(encoding="ascii").strip() == link_digest:
            return ota_path.read_bytes(), hits, built

    elf = LDR_DIR / "loader.elf"
    run_cmd([
        ld,
        "--gc-sections",
        "-e",
        "_start",
        "-T",
        str(ldr_ld),
        str(crt0_o),
        str(ldr_o),
        str(ops_o),
        "-o",
        str(elf),
    ])
    hdr = run_cmd([objdump, "-h", str(elf)])
    for ln in hdr.splitlines():
        parts = ln.split()
        if len(parts) > 4 and parts[1].startswith(".") and int(parts[3], 16) >= 0x02000000 and int(parts[2], 16):
            raise SystemExit(f"[FM-1 FAIL] loader section {parts[1]} placed in XIP ({parts[3]})")
        if len(parts) > 3 and parts[0].isdigit() and int(parts[2], 16) > 0:
            if any(parts[1].startswith(bad) for bad in (".init_array", ".ctors", ".dtors", ".fini_array")):
                raise SystemExit(f"[FM-1 FAIL] loader contains global constructor section {parts[1]}")
    run_cmd([objcopy, "-O", "binary", "-j", ".text", str(elf), str(ldr_bin)])
    image = ldr_bin.read_bytes()
    if not image or len(image) > 0x14000:
        raise SystemExit(f"[FM-1 FAIL] loader size invalid ({len(image)} B)")
    if b"FELUCCA-LOADER-1" not in image[:64]:
        raise SystemExit("[FM-1 FAIL] loader.bin missing FELUCCA-LOADER-1 entry signature at 0x01C0A800")
    if (b"firmware" + b"hub") in image.lower():
        raise SystemExit("[FM-1 FAIL] loader.bin contains forbidden third-party URL string")
    for chip_name, jedec_id, le_bytes in REQUIRED_JEDEC_IDS:
        if le_bytes not in image:
            raise SystemExit(
                f"[FM-1 FAIL] update loader (`loader.bin`) missing {chip_name} JEDEC ID {jedec_id:#08x}"
            )

    blocks = bytearray()
    for i in range(0, len(image), 4096):
        raw = image[i : i + 4096]
        comp = lz4blk_mod.compress(raw)
        if len(comp) > 4096 or lz4blk_mod.decompress(comp) != raw:
            raise SystemExit(f"[FM-1 FAIL] loader LZ4 block {i // 4096} failed round-trip")
        blocks += struct.pack("<II", len(comp), len(raw)) + comp
    inner = ldr_head(crc16_ccitt(image), len(image), LOADER_LOAD, 0, LOADER_NAME)
    body = inner + bytes(blocks)
    ota = ldr_head(crc16_ccitt(body), 0x20, len(body), 0x41, LOADER_NAME) + body
    if len(ota) > OTA_MAX_BYTES:
        raise SystemExit(f"[FM-1 FAIL] ota.bin ({len(ota)} B) exceeds OTA staging limit ({OTA_MAX_BYTES} B)")
    ota_path.write_bytes(ota)
    link_stamp.write_text(link_digest + "\n", encoding="ascii")
    return ota, hits, built
