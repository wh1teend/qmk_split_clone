// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

// Split transactions are numbered by position, so the clone RPC pins its own
// slot: halves built with different keymaps or features still reach each other.
// The gap entry takes the next number after everything listed before; split_clone.c
// asserts it stays at or below the slot, so nothing earlier shares it.
#ifndef SPLIT_CLONE_RPC_SLOT
#    define SPLIT_CLONE_RPC_SLOT 30
#endif
#define SPLIT_TRANSACTION_IDS_MODULE_SPLIT_CLONE SPLIT_CLONE_RPC_GAP, RPC_ID_SPLIT_CLONE = SPLIT_CLONE_RPC_SLOT

// One DATA request (12-byte head + 128 bytes). Probes stay small, so a half
// with the default 32-byte buffer is never overrun.
#ifndef RPC_M2S_BUFFER_SIZE
#    define RPC_M2S_BUFFER_SIZE 140
#endif
