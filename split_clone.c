// Copyright 2026 wh1teend
// SPDX-License-Identifier: GPL-2.0-or-later

// QMK community module side of split clone (see split_clone.h) for plain RP2040 UF2 builds.

#include <string.h>
#include QMK_KEYBOARD_H
#include "community_modules.h"
#include "sync_timer.h"
#include "transactions.h"
#include "hardware/flash.h"
#include "hardware/regs/addressmap.h"
#include "hardware/sync.h"
#include "split_clone.h"

ASSERT_COMMUNITY_MODULES_MIN_API_VERSION(1, 0, 0);

// config.h pins the RPC at SPLIT_CLONE_RPC_SLOT. The gap entry takes the number
// after everything listed before it, so reaching the slot means an earlier entry
// shares it. A userspace with its own frozen transaction table instead #undefs
// SPLIT_TRANSACTION_IDS_MODULE_SPLIT_CLONE and pins RPC_ID_SPLIT_CLONE itself.
#ifdef SPLIT_TRANSACTION_IDS_MODULE_SPLIT_CLONE
_Static_assert(SPLIT_CLONE_RPC_GAP <= RPC_ID_SPLIT_CLONE, "split_clone: earlier split transactions reach its pinned slot; raise SPLIT_CLONE_RPC_SLOT");
#endif

// The staging area must lie inside the flash chip...
#ifndef PICO_FLASH_SIZE_BYTES
#    error "split_clone: PICO_FLASH_SIZE_BYTES is unknown, so the staging area cannot be checked against the flash size"
#endif
_Static_assert(SPLIT_CLONE_STAGING_OFFSET + SPLIT_CLONE_STAGING_BYTES <= PICO_FLASH_SIZE_BYTES, "split_clone: staging area runs past the end of flash");

// ...and must not overlap the EEPROM emulation.
#if defined(WEAR_LEVELING_ENABLE) && __has_include("wear_leveling_rp2040_flash_config.h")
#    include "wear_leveling_rp2040_flash_config.h"
_Static_assert(WEAR_LEVELING_RP2040_FLASH_BASE >= SPLIT_CLONE_STAGING_OFFSET + SPLIT_CLONE_STAGING_BYTES || WEAR_LEVELING_RP2040_FLASH_BASE + WEAR_LEVELING_BACKING_SIZE <= SPLIT_CLONE_STAGING_OFFSET, "split_clone: staging area overlaps the wear-leveling store");
#endif

#define PAGE SPLIT_CLONE_PAGE_BYTES
#define SECTOR SPLIT_CLONE_SECTOR_BYTES
#define STAGING SPLIT_CLONE_STAGING_OFFSET

_Static_assert(RPC_M2S_BUFFER_SIZE >= sizeof(split_clone_req_t), "a DATA request fits the RPC buffer");
_Static_assert(RPC_S2M_BUFFER_SIZE >= sizeof(split_clone_reply_t), "a reply fits the RPC buffer");

static uint32_t irq_state;

const uint8_t *clone_flash(void) {
    return (const uint8_t *)XIP_BASE;
}

void clone_lock(void) {
    irq_state = save_and_disable_interrupts();
}

void clone_unlock(void) {
    restore_interrupts(irq_state);
}

static bool in_staging(uint32_t offset, uint32_t len) {
    return offset >= STAGING && offset + len <= STAGING + SPLIT_CLONE_STAGING_BYTES;
}

// Called with clone_lock() held: interrupts stay off while XIP is unavailable.
void clone_flash_erase(uint32_t offset) {
    if (in_staging(offset, SECTOR)) flash_range_erase(offset, SECTOR);
}

void clone_flash_program(uint32_t offset, const uint8_t page[256]) {
    if (in_staging(offset, PAGE)) flash_range_program(offset, page, PAGE);
}

uint32_t clone_now_ms(void) {
    return timer_read32();
}

bool clone_rpc(const split_clone_req_t *req, uint8_t req_len, split_clone_reply_t *reply) {
    return transaction_rpc_exec(RPC_ID_SPLIT_CLONE, req_len, req, sizeof *reply, reply);
}

// The running build's image, as the linker laid it out (RP2040_FLASH_TIMECRIT.ld).
// Flash beyond it may still hold an older, longer firmware: the boot ROM only
// rewrites the sectors a UF2 covers, so that tail is never measured or sent.
extern const uint8_t __flash_binary_start[], __flash_binary_end[];

uint32_t clone_image_size(void) {
    return (uint32_t)(__flash_binary_end - __flash_binary_start);
}

// The image only changes when clone_install() resets, so one pass per boot is enough.
uint32_t clone_image_id(void) {
    static uint32_t id;
    static bool     known;
    if (!known) {
        id    = split_clone_crc32(clone_flash(), clone_image_size());
        known = true;
    }
    return id;
}

uint32_t clone_board_id(void) {
    uint32_t hash = 2166136261u; // FNV-1a of the QMK keyboard name
    for (const char *c = QMK_KEYBOARD; *c; ++c)
        hash = (hash ^ (uint8_t)*c) * 16777619u;
    return hash;
}

static uint32_t get_u32(const uint8_t *p) {
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

// The boot ROM only runs stage 2 whose last word matches this CRC (MSB-first CRC-32, no final XOR).
static uint32_t boot2_crc(const uint8_t *data) {
    uint32_t crc = UINT32_MAX;
    for (unsigned i = 0; i < 252; ++i) {
        crc ^= (uint32_t)data[i] << 24;
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = crc & 0x80000000u ? crc << 1 ^ 0x04c11db7u : crc << 1;
    }
    return crc;
}

// What the boot ROM and stage 2 need to start the image: a valid stage 2, then a
// vector table at 0x100 whose stack is in RAM and whose reset handler is in the image.
bool clone_image_valid(const uint8_t *image, uint32_t size) {
    if (size < 512 || boot2_crc(image) != get_u32(image + 252)) return false;
    const uint32_t sp = get_u32(image + 256), reset = get_u32(image + 260);
    return sp > SRAM_BASE && sp <= SRAM_END && (reset & 1u) && reset - 1u >= XIP_BASE + 264u && reset - 1u < XIP_BASE + size;
}

static uint8_t install_buf[SECTOR];

// Runs from RAM with interrupts off: from the first erase on, nothing in flash may
// execute. Loop idioms stay loops (no memcpy/memset calls into flash), and the
// pico-sdk flash calls are themselves RAM functions that restore XIP afterwards.
static void __attribute__((noreturn, optimize("no-tree-loop-distribute-patterns"))) __no_inline_not_in_flash_func(install_image)(uint32_t size, uint32_t end) {
    const volatile uint8_t *flash = (const volatile uint8_t *)XIP_BASE;
    for (uint32_t off = 0; off < end; off += SECTOR) {
        bool same = true;
        for (uint32_t i = 0; i < SECTOR; ++i) {
            const uint8_t byte = off + i < size ? flash[STAGING + off + i] : 0xff;
            install_buf[i]     = byte;
            same               = same && flash[off + i] == byte;
        }
        if (same) continue; // fewer erases, and a shorter window without valid firmware
        flash_range_erase(off, SECTOR);
        flash_range_program(off, install_buf, SECTOR);
    }
    *(volatile uint32_t *)(PPB_BASE + 0xed0cu) = 0x05fa0004u; // AIRCR: VECTKEY | SYSRESETREQ
    for (;;) {
    }
}

void clone_install(uint32_t size) {
    // Erase what the old image used beyond the new one, so the new image's size and ID come back.
    uint32_t end = size > clone_image_size() ? size : clone_image_size();
    end          = (end + SECTOR - 1) / SECTOR * SECTOR;
    save_and_disable_interrupts();
    install_image(size, end);
}

static void rpc_handler(uint8_t in_len, const void *in_data, uint8_t out_len, void *out_data) {
    // The shared RPC buffers are byte arrays: copy through aligned locals.
    split_clone_req_t   req = {0};
    split_clone_reply_t reply;
    if (out_len < sizeof reply) return;
    memcpy(&req, in_data, in_len < sizeof req ? in_len : sizeof req);
    split_clone_rx_handle(&req, in_len, &reply);
    memcpy(out_data, &reply, sizeof reply);
}

// keyboard_pre_init runs before the split link starts (split_post_init).
void keyboard_pre_init_split_clone(void) {
    split_rpc_guard_install();
}

void keyboard_post_init_split_clone(void) {
    clone_image_id(); // measure and hash once here, not inside the first RPC
    transaction_register_rpc(RPC_ID_SPLIT_CLONE, rpc_handler);
}

#ifdef CONSOLE_ENABLE
#    include "print.h"

static uint32_t le32(const uint8_t *p) {
    return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

// The sender's state (split_clone_tx_report page 0) on the QMK console whenever
// its phase, result or attempt count changes, and once more 30 s after boot for
// a console that attached late. Only the USB half can print.
static void log_sender(void) {
    static const char *const phases[]   = {"start", "probe", "begin", "erase", "send", "commit", "verify", "end"};
    static const char *const results[]  = {"running", "not needed", "done", "failed"};
    static uint8_t           shown[3]   = {0xff, 0xff, 0xff};
    static bool              summarized = false;
    uint8_t                  r[SPLIT_CLONE_REPORT_BYTES];
    split_clone_tx_report(0, r);
    const bool summary = !summarized && timer_read32() >= 30000;
    if (!summary && !memcmp(shown, r, sizeof shown)) return;
    summarized |= summary;
    memcpy(shown, r, sizeof shown);
    uprintf("split_clone: %lu ms: %s, %s, attempts %u; last op %u status %u (1 ok 2 busy 3 error 255 no reply); image %08lX, other half %08lX; %lu/%lu bytes; replies %u, failed calls %u\n", (unsigned long)timer_read32(), r[0] < 8 ? phases[r[0]] : "?", r[1] < 4 ? results[r[1]] : "?", r[2], r[4], r[5], (unsigned long)le32(r + 6), (unsigned long)le32(r + 10), (unsigned long)le32(r + 14), (unsigned long)le32(r + 18), r[22] | r[23] << 8, r[24] | r[25] << 8);
}
#endif

void housekeeping_task_split_clone(void) {
    if (is_keyboard_master()) {
        split_clone_tx_task();
#ifdef CONSOLE_ENABLE
        log_sender();
#endif
    } else {
        split_clone_rx_task();
    }
}

#ifdef RGB_MATRIX_ENABLE
// Both halves pulse blue while a clone runs, green when it is done and red once it failed (split_clone_light).
bool rgb_matrix_indicators_advanced_split_clone(uint8_t led_min, uint8_t led_max) {
    const enum split_clone_light light = split_clone_light(is_keyboard_master());
    if (light == CLONE_LIGHT_OFF) return true;
    // The split-synced clock, so both halves pulse in step.
    const uint8_t wave = (uint8_t)(sync_timer_read() >> 2); // one rise and fall per ~1 s
    const hsv_t   hsv  = {.h = light == CLONE_LIGHT_FAILED ? 0 : light == CLONE_LIGHT_DONE ? 85 : 170, .s = 255, .v = (uint8_t)((wave < 128 ? wave * 2 : (255 - wave) * 2) * RGB_MATRIX_MAXIMUM_BRIGHTNESS / 255)};
    const rgb_t   rgb  = hsv_to_rgb(hsv);
    for (uint8_t i = led_min; i < led_max; ++i) {
        rgb_matrix_set_color(i, rgb.r, rgb.g, rgb.b);
    }
    return false;
}
#endif
