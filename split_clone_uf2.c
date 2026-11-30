// Copyright 2026 wh1teend
// SPDX-License-Identifier: GPL-2.0-or-later

// The default image adapter (split_clone.h): plain RP2040 UF2 firmware. The image
// is the running build from flash offset 0; the other half takes any image that
// differs from its own and copies it over its firmware from RAM.
// A userspace with its own adapter (a bootloader, signed packages) defines
// SPLIT_CLONE_ADAPTER_EXTERNAL and implements these functions itself.

#ifndef SPLIT_CLONE_ADAPTER_EXTERNAL

#    include <string.h>
#    include QMK_KEYBOARD_H
#    include "hardware/flash.h"
#    include "hardware/regs/addressmap.h"
#    include "hardware/sync.h"
#    include "split_clone.h"

#    define SECTOR SPLIT_CLONE_SECTOR_BYTES
#    define STAGING SPLIT_CLONE_STAGING_OFFSET

// The running build's image, as the linker laid it out (RP2040_FLASH_TIMECRIT.ld).
// Flash beyond it may still hold an older, longer firmware: the boot ROM only
// rewrites the sectors a UF2 covers, so that tail is never measured or sent.
extern const uint8_t __flash_binary_start[], __flash_binary_end[];

uint32_t clone_image_size(void) {
    return (uint32_t)(__flash_binary_end - __flash_binary_start);
}

void clone_image_read(uint8_t *dst, uint32_t offset, uint32_t len) {
    memcpy(dst, clone_flash() + offset, len);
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

// Any difference is cloned, older or newer.
bool clone_image_wanted(uint32_t own_id, uint32_t other_id) {
    return own_id != other_id;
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

#endif
