// Copyright 2026 wh1teend
// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

// Split clone: the half with USB streams its firmware image to the other half
// over the split link whenever the image adapter says the other half wants it.
// That half stages the image in flash, checks its CRC-32, the build target and
// the adapter's own checks, then has the adapter install it and resets.
//
// The default adapter (split_clone_uf2.c) sends the plain UF2 firmware from
// flash offset 0, clones whenever the two images differ, and copies the staged
// image over the firmware from RAM. There is no bootloader in between: losing
// power during that copy leaves the half without firmware until it is flashed
// through its BOOT button.
//
// The core below is platform-free; split_clone.c supplies the QMK module glue
// (split RPC, staging flash, hooks, lights, console log).

#include <stdbool.h>
#include <stdint.h>

// RP2040 flash layout. The other half stages the incoming image here, so this
// range must be free flash (split_clone.c checks it against the wear-leveling
// store) and at least as large as the firmware. Override in config.h if needed.
#ifndef SPLIT_CLONE_STAGING_OFFSET
#    define SPLIT_CLONE_STAGING_OFFSET 0x100000u
#endif
#ifndef SPLIT_CLONE_STAGING_BYTES
#    define SPLIT_CLONE_STAGING_BYTES 0x31000u
#endif
#define SPLIT_CLONE_PAGE_BYTES 256u
#define SPLIT_CLONE_SECTOR_BYTES 4096u

#define SPLIT_CLONE_DATA_BYTES 128
#define SPLIT_CLONE_MAGIC 0x4C434B42u // "BKCL"
// Replies carry it; a sender only streams to a receiver speaking the same version.
#define SPLIT_CLONE_PROTOCOL 3

// CLONE_REPORT returns one receiver field per call, selected by `offset`:
// 0 failure reason, 1 bytes received, 2 bytes programmed, 3 CRC-32 of what was
// programmed, 4 offset of a failed read-back, 5 receiver state.
enum split_clone_op { CLONE_PROBE = 1, CLONE_BEGIN, CLONE_STATUS, CLONE_DATA, CLONE_COMMIT, CLONE_REPORT, CLONE_FINISHED };
enum split_clone_fail { CLONE_FAIL_NONE, CLONE_FAIL_STATE, CLONE_FAIL_SHORT, CLONE_FAIL_UNPROGRAMMED, CLONE_FAIL_CRC, CLONE_FAIL_READBACK, CLONE_FAIL_IMAGE, CLONE_FAIL_SILENCE };

// 0 never comes from the handler: a zeroed or stale buffer is not a reply.
// BUSY also answers a request that arrived damaged: the sender repeats it.
enum split_clone_status { CLONE_OK = 1, CLONE_BUSY, CLONE_ERROR };

// QMK's split serial has no payload checksum, and a receiver that pauses
// interrupts for flash work can be left with a request buffer mixing two
// transfers. Each message therefore carries a CRC-32 over its other bytes
// (request: head without `check`, then `len` data bytes). The tag, echoed in
// the reply, keeps a reply left in the shared buffer from passing for a new one.
typedef struct {
    uint8_t  op, tag, len, reserved;
    uint32_t offset; // PROBE: board ID; BEGIN: image size; DATA: image offset; COMMIT: CRC-32
    uint32_t check;
    uint8_t  data[SPLIT_CLONE_DATA_BYTES];
} split_clone_req_t;

typedef struct {
    uint32_t magic;
    uint8_t  op, tag, status, protocol;
    uint32_t value; // PROBE: image ID; STATUS and DATA: bytes received
    uint32_t check;
} split_clone_reply_t;

// Request bytes for a given op: only DATA carries a payload, so probing a half
// with older firmware (smaller RPC buffer) never overflows it.
#define SPLIT_CLONE_REQ_HEAD 12u

// Platform, implemented by split_clone.c (and by the host test).
const uint8_t *clone_flash(void); // whole flash, XIP-mapped
void           clone_flash_erase(uint32_t offset);
void           clone_flash_program(uint32_t offset, const uint8_t page[256]);
uint32_t       clone_now_ms(void);
bool           clone_rpc(const split_clone_req_t *req, uint8_t req_len, split_clone_reply_t *reply);
uint32_t       clone_board_id(void); // halves built for different keyboards never clone

// Image adapter: split_clone_uf2.c, unless the userspace defines
// SPLIT_CLONE_ADAPTER_EXTERNAL and implements these itself.
uint32_t clone_image_size(void);                                       // bytes to send
void     clone_image_read(uint8_t *dst, uint32_t offset, uint32_t len); // bytes of the image to send
uint32_t clone_image_id(void);                                         // identifies the installed image (a CRC, a version)
bool     clone_image_wanted(uint32_t own_id, uint32_t other_id);       // send this half's image to a half reporting other_id?
bool     clone_image_valid(const uint8_t *image, uint32_t size);       // may the staged bytes be installed?
void     clone_install(uint32_t size);                                 // install the staged image and reset; does not return
void           clone_lock(void);
void           clone_unlock(void);

// Other half (receiver): RPC handler and main-loop step.
void split_clone_rx_handle(const split_clone_req_t *req, uint8_t req_len, split_clone_reply_t *reply);
void split_clone_rx_task(void);

// USB half (sender): call once per main-loop pass.
enum split_clone_result { CLONE_RUNNING, CLONE_NOT_NEEDED, CLONE_DONE, CLONE_FAILED };
enum split_clone_result split_clone_tx_task(void);
// CRC-32 (IEEE) of a buffer, as COMMIT checks it.
uint32_t                split_clone_crc32(const uint8_t *data, uint32_t len);

// Sender state for a host tool (the userspace decides the transport, e.g. a VIA
// custom value), little-endian; `page` selects which.
// Page 0: 0 phase, 1 result, 2 attempts, 3 phase of the last retry, 4 last op,
// 5 last reply status (0xff: no valid reply), 6 own image ID, 10 other half's
// image ID, 14 bytes acknowledged, 18 image size, 22 valid replies (u16),
// 24 failed calls (u16).
// Page 1, the receiver at the last retry (0xffffffff: unread): 0 failure reason
// (split_clone_fail), 1 bytes received, 5 bytes programmed, 9 CRC-32 of the
// programmed bytes, 13 CRC-32 the sender expected, 17 failed read-back offset,
// 21 receiver state.
#define SPLIT_CLONE_REPORT_BYTES 26
void split_clone_tx_report(uint8_t page, uint8_t out[SPLIT_CLONE_REPORT_BYTES]);
// Run the sender again from the version probe.
void split_clone_tx_restart(void);

// What this half's LEDs show: WORKING from BEGIN until the sender is done (or,
// on the receiver, until it resets into the new image), FAILED once the sender
// gave up or the receiver refused the image. The sender's FAILED stays until a
// restart (VIA or replug); a receiver retried by the sender lights WORKING again.
// DONE for SPLIT_CLONE_DONE_LIGHT_MS after a verified clone, on the sender and
// on the other half once the sender tells it (CLONE_FINISHED, best effort).
#ifndef SPLIT_CLONE_DONE_LIGHT_MS
#    define SPLIT_CLONE_DONE_LIGHT_MS 3000
#endif
enum split_clone_light { CLONE_LIGHT_OFF, CLONE_LIGHT_WORKING, CLONE_LIGHT_FAILED, CLONE_LIGHT_DONE };
enum split_clone_light split_clone_light(bool sender);

// split_rpc_guard.c: validate split RPCs from the link; call before the split link starts.
void split_rpc_guard_install(void);
