// SPDX-License-Identifier: GPL-2.0-or-later
// Both halves in one process: side 0 is the USB half, side 1 the other half.
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../split_clone_core.c"

#define FLASH_BYTES (STAGING + SPLIT_CLONE_STAGING_BYTES)

static uint8_t             flashes[2][FLASH_BYTES];
static uint32_t            sizes[2], boards[2];
static int                 side;
static uint32_t            now_ms, down_until;
static bool                link_up, no_handler, image_ok;
static unsigned            rpc_count, installs, drop_every, stale_every, corrupt_every;
static uint32_t            stuck_page;
static split_clone_reply_t shared_reply; // the other half's RPC reply buffer

const uint8_t *clone_flash(void) {
    return flashes[side];
}

uint32_t clone_image_size(void) {
    return sizes[side];
}

// A version-style adapter can be simulated: forced IDs, and only a higher one is sent.
static bool     newer_only;
static uint32_t forced_id[2];

uint32_t clone_image_id(void) {
    return forced_id[side] ? forced_id[side] : split_clone_crc32(flashes[side], sizes[side]);
}

void clone_image_read(uint8_t *dst, uint32_t off, uint32_t len) {
    assert(side == 0 && off + len <= sizes[0]);
    memcpy(dst, flashes[0] + off, len);
}

bool clone_image_wanted(uint32_t own_id, uint32_t other_id) {
    return newer_only ? own_id > other_id : own_id != other_id;
}

uint32_t clone_board_id(void) {
    return boards[side];
}

bool clone_image_valid(const uint8_t *image, uint32_t size) {
    assert(side == 1 && image == flashes[1] + STAGING);
    return image_ok && size == sizes[0];
}

static bool staging_range(uint32_t off, uint32_t len) {
    return side == 1 && off >= STAGING && off + len <= STAGING + SPLIT_CLONE_STAGING_BYTES;
}

void clone_flash_erase(uint32_t off) {
    assert(staging_range(off, SECTOR) && off % SECTOR == 0);
    memset(flashes[1] + off, 0xff, SECTOR);
}

void clone_flash_program(uint32_t off, const uint8_t page[256]) {
    assert(staging_range(off, PAGE) && off % PAGE == 0);
    for (unsigned i = 0; i < PAGE; ++i) {
        assert((flashes[1][off + i] & page[i]) == page[i]); // NOR only clears bits
        flashes[1][off + i] &= page[i];
    }
    if (off == stuck_page) {
        flashes[1][off] = 0xff; // this page fails its read-back once
        stuck_page      = 0;
    }
}

uint32_t clone_now_ms(void) {
    return now_ms;
}

void clone_lock(void) {}
void clone_unlock(void) {}

// Stands in for the RAM copy and reset: the staged image replaces the firmware.
void clone_install(uint32_t size) {
    assert(side == 1);
    ++installs;
    const uint32_t old = sizes[1];
    memcpy(flashes[1], flashes[1] + STAGING, size);
    if (old > size) memset(flashes[1] + size, 0xff, old - size);
    sizes[1] = size;
    memset(&rx, 0, sizeof rx); // RAM does not survive the reset
    forced_id[1] = forced_id[0];  // a forced ID travels with its image
    down_until = now_ms + 3000;
}

bool clone_rpc(const split_clone_req_t *req, uint8_t len, split_clone_reply_t *reply) {
    assert(side == 0 && len >= SPLIT_CLONE_REQ_HEAD && len <= sizeof *req);
    // A half with older firmware has a 32-byte RPC buffer: only DATA may exceed it.
    assert(req->op == CLONE_DATA || len <= 32);
    ++rpc_count;
    if (!link_up || now_ms < down_until) return false;
    if (drop_every && rpc_count % drop_every == 0) return false;
    if (!no_handler && !(stale_every && rpc_count % stale_every == 0)) {
        split_clone_req_t copy = *req;
        // The wire damages a request (payload or offset) on its way in.
        if (corrupt_every && rpc_count % corrupt_every == 0) {
            if (req->op == CLONE_DATA)
                copy.data[rpc_count % req->len] ^= 0x10;
            else
                copy.offset ^= 1;
        }
        side = 1;
        split_clone_rx_handle(&copy, len, &shared_reply);
        side = 0;
    }
    *reply = shared_reply;
    // ...or the reply on its way back.
    if (corrupt_every && rpc_count % corrupt_every == 1) reply->value ^= 0x40;
    return true;
}
static void flash_image(int half, uint32_t size, uint8_t seed) {
    sizes[half] = size;
    for (uint32_t i = 0; i < size; ++i)
        flashes[half][i] = (uint8_t)(i * 31 + i / 251 + seed);
}

static void reset(uint32_t usb_size, uint8_t usb_seed, uint32_t other_size, uint8_t other_seed) {
    memset(&tx, 0, sizeof tx);
    memset(&rx, 0, sizeof rx);
    memset(&shared_reply, 0, sizeof shared_reply);
    memset(flashes, 0, sizeof flashes); // staging starts dirty: the receiver must erase it
    memset(sizes, 0, sizeof sizes);
    if (usb_size) flash_image(0, usb_size, usb_seed);
    if (other_size) flash_image(1, other_size, other_seed);
    boards[0] = boards[1] = 0x1234;
    side                  = 0;
    now_ms                = 1000;
    down_until = rpc_count = installs = drop_every = stale_every = corrupt_every = stuck_page = 0;
    link_up = image_ok = true;
    no_handler         = false;
    newer_only         = false;
    forced_id[0] = forced_id[1] = 0;
}

static enum split_clone_result run(unsigned rx_every) {
    for (unsigned i = 0; i < 2000000; ++i) {
        ++now_ms;
        const enum split_clone_result result = split_clone_tx_task();
        if (result != CLONE_RUNNING) return result;
        if (i % rx_every == 0 && now_ms >= down_until) {
            side = 1;
            split_clone_rx_task();
            side = 0;
        }
    }
    assert(!"split clone never settled");
    return CLONE_RUNNING;
}

static bool other_matches(void) {
    return sizes[1] == sizes[0] && !memcmp(flashes[1], flashes[0], sizes[0]);
}

int main(void) {
    // Identical images: one probe, nothing erased.
    reset(90112, 5, 90112, 5);
    assert(run(1) == CLONE_NOT_NEEDED && rpc_count == 1 && flashes[1][STAGING] == 0);
    assert(split_clone_light(true) == CLONE_LIGHT_OFF && split_clone_light(false) == CLONE_LIGHT_OFF);
    // A shorter UF2 over a longer one leaves the old tail in flash: it is not part of the image.
    reset(81920, 5, 81920, 5);
    memset(flashes[0] + 81920, 0xa5, 8192);
    assert(run(1) == CLONE_NOT_NEEDED && rpc_count == 1);
    // Nothing measurable on this half: never touch the link.
    reset(0, 0, 90112, 5);
    assert(run(1) == CLONE_NOT_NEEDED && rpc_count == 0);
    // Another keyboard on the other side of the cable: refused, nothing erased.
    reset(90112, 5, 90112, 4);
    boards[1] = 0x9999;
    assert(run(1) == CLONE_FAILED && rpc_count == 1 && installs == 0 && flashes[1][STAGING] == 0);
    assert(split_clone_light(true) == CLONE_LIGHT_FAILED && split_clone_light(false) == CLONE_LIGHT_OFF);

    // A lone half, or a half whose firmware has no split clone, gives up quietly.
    reset(90112, 5, 90112, 4);
    link_up = false;
    assert(run(1) == CLONE_NOT_NEEDED && now_ms > PROBE_WINDOW_MS);
    reset(90112, 5, 90112, 4);
    no_handler = true;
    assert(run(1) == CLONE_NOT_NEEDED && installs == 0);

    // Any difference is cloned, older or newer: staged, installed once, verified by ID.
    reset(90112, 5, 90112, 4);
    assert(run(1) == CLONE_DONE && installs == 1 && other_matches());
    // Both halves light up while the image travels; the USB half goes dark once it is done.
    reset(90112, 5, 90112, 4);
    while (tx.phase != TX_SEND) {
        ++now_ms;
        split_clone_tx_task();
        side = 1;
        split_clone_rx_task();
        side = 0;
    }
    assert(split_clone_light(true) == CLONE_LIGHT_WORKING && split_clone_light(false) == CLONE_LIGHT_WORKING);
    assert(run(1) == CLONE_DONE && tx.peer_id == tx.id);
    // Both halves then show green for a while, the other half once the sender says so.
    assert(split_clone_light(true) == CLONE_LIGHT_DONE && split_clone_light(false) == CLONE_LIGHT_DONE);
    now_ms += SPLIT_CLONE_DONE_LIGHT_MS;
    assert(split_clone_light(true) == CLONE_LIGHT_OFF && split_clone_light(false) == CLONE_LIGHT_OFF);
    // The sender vanishes mid-transfer: the other half stops pulsing and shows the failure.
    reset(90112, 5, 90112, 4);
    while (tx.phase != TX_SEND || tx.next == 0) {
        ++now_ms;
        split_clone_tx_task();
        side = 1;
        split_clone_rx_task();
        side = 0;
    }
    const uint32_t heard = now_ms;
    side                 = 1;
    for (now_ms += RX_SILENCE_MS - 1; split_clone_light(false) == CLONE_LIGHT_WORKING && now_ms - heard < 2 * RX_SILENCE_MS; ++now_ms)
        split_clone_rx_task();
    side = 0;
    assert(now_ms - heard > RX_SILENCE_MS && rx.fail_reason == CLONE_FAIL_SILENCE && split_clone_light(false) == CLONE_LIGHT_FAILED && installs == 0);
    // A COMMIT already accepted is not cut short by the same silence.
    reset(90112, 5, 90112, 4);
    while (rx.state != RX_COMMIT) {
        ++now_ms;
        split_clone_tx_task();
        side = 1;
        split_clone_rx_task();
        side = 0;
    }
    now_ms += RX_SILENCE_MS;
    side = 1;
    split_clone_rx_task();
    side = 0;
    assert(installs == 1 && other_matches());
    // Only the image travels, never an old tail behind it.
    reset(81920, 5, 81920, 4);
    memset(flashes[0] + 81920, 0xa5, 8192);
    assert(run(1) == CLONE_DONE && installs == 1 && other_matches() && flashes[1][81920] != 0xa5 && flashes[1][STAGING + 81920] != 0xa5);
    // A smaller image clears what the old one used beyond it, so the IDs match afterwards.
    reset(81920, 5, 98304, 4);
    assert(run(1) == CLONE_DONE && installs == 1 && other_matches() && flashes[1][90000] == 0xff);

    // A version-style adapter never sends an older image, and sends a newer one;
    // verify accepts the other half once it reports the sender's version.
    reset(90112, 5, 90112, 4);
    newer_only   = true;
    forced_id[0] = 7, forced_id[1] = 9;
    assert(run(1) == CLONE_NOT_NEEDED && installs == 0);
    reset(90112, 5, 90112, 4);
    newer_only   = true;
    forced_id[0] = 9, forced_id[1] = 7;
    assert(run(1) == CLONE_DONE && installs == 1 && other_matches());

    // Lost transactions, stale replies and a slow receiver still converge.
    reset(90112, 5, 90112, 4);
    drop_every  = 7;
    stale_every = 11;
    assert(run(3) == CLONE_DONE && installs == 1 && other_matches());

    // Damaged requests and replies in both directions are caught by their CRC and repeated.
    reset(90112, 5, 90112, 4);
    corrupt_every = 5;
    assert(run(1) == CLONE_DONE && tx.attempts == 0 && installs == 1 && other_matches());

    // A page that does not read back as written fails the transfer; the retry succeeds.
    reset(90112, 5, 90112, 4);
    stuck_page = STAGING + 4096;
    assert(run(1) == CLONE_DONE && tx.attempts == 1 && installs == 1 && other_matches());
    // The host can tell why the first attempt failed and where.
    uint8_t report[SPLIT_CLONE_REPORT_BYTES];
    split_clone_tx_report(1, report);
    assert(report[0] == CLONE_FAIL_READBACK && report[17] == 0 && report[18] == 0x10 && report[21] == RX_FAILED);

    // An image the boot ROM could not start is never installed; the other half keeps its own.
    reset(90112, 5, 90112, 4);
    image_ok = false;
    assert(run(1) == CLONE_FAILED && installs == 0 && !other_matches());
    split_clone_tx_report(1, report);
    assert(report[0] == CLONE_FAIL_IMAGE);
    assert(split_clone_light(true) == CLONE_LIGHT_FAILED && split_clone_light(false) == CLONE_LIGHT_FAILED);

    puts("split clone tests passed");
    return 0;
}
