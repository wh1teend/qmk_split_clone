// Copyright 2026 wh1teend
// SPDX-License-Identifier: GPL-2.0-or-later

// QMK's RPC target (quantum/split_common/transactions.c) trusts what arrives
// over the split link: slave_rpc_info_callback copies the request and reply
// lengths into the transaction table unchecked, so the next PUT_RPC_REQ_DATA
// can overrun rpc_m2s_buffer, and slave_rpc_exec_callback indexes the table
// with a signed id it only bounds from above. Anything on the TRRS cable could
// use that to run code on this half before any handler sees it, and split clone
// writes what it receives over that link into flash. These replacements validate
// both steps; split_clone.c installs them from keyboard_pre_init, before split_post_init.

#include <string.h>
#include "transactions.h"
#include "crc.h"

static rpc_sync_info_t accepted;
static bool            accepted_valid = false;

static void guarded_rpc_info(uint8_t in_len, const void *in_data, uint8_t out_len, void *out_data) {
    rpc_sync_info_t info;
    accepted_valid                                                          = false;
    split_transaction_table[PUT_RPC_REQ_DATA].initiator2target_buffer_size  = 0;
    split_transaction_table[GET_RPC_RESP_DATA].target2initiator_buffer_size = 0;
    if (in_len != sizeof info) return;
    memcpy(&info, in_data, sizeof info);
    if (crc8(&info.payload, sizeof info.payload) != info.checksum) return;
    if (info.payload.transaction_id <= GET_RPC_RESP_DATA || info.payload.transaction_id >= NUM_TOTAL_TRANSACTIONS) return;
    if (info.payload.m2s_length > RPC_M2S_BUFFER_SIZE || info.payload.s2m_length > RPC_S2M_BUFFER_SIZE) return;
    accepted                                                                = info;
    accepted_valid                                                          = true;
    split_transaction_table[PUT_RPC_REQ_DATA].initiator2target_buffer_size  = info.payload.m2s_length;
    split_transaction_table[GET_RPC_RESP_DATA].target2initiator_buffer_size = info.payload.s2m_length;
}

static void guarded_rpc_exec(uint8_t in_len, const void *in_data, uint8_t out_len, void *out_data) {
    // EXECUTE_RPC rewrites the id byte of the shared info, so dispatch only the
    // id validated above, and at most once per info.
    const bool valid = accepted_valid;
    accepted_valid   = false;
    if (!valid || in_len != 1 || *(const int8_t *)in_data != accepted.payload.transaction_id) return;
    const split_transaction_desc_t *trans = &split_transaction_table[accepted.payload.transaction_id];
    if (trans->slave_callback) {
        trans->slave_callback(accepted.payload.m2s_length, split_shmem->rpc_m2s_buffer, accepted.payload.s2m_length, split_shmem->rpc_s2m_buffer);
    }
}

void split_rpc_guard_install(void) {
    split_transaction_table[PUT_RPC_INFO].slave_callback = guarded_rpc_info;
    split_transaction_table[EXECUTE_RPC].slave_callback  = guarded_rpc_exec;
}
