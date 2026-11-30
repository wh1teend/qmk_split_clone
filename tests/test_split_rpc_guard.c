// SPDX-License-Identifier: GPL-2.0-or-later
// Drives the guarded RPC target the way QMK's serial target does: each
// transaction lands in shared memory using the table's current sizes, then the
// entry's callback runs.
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../split_rpc_guard.c"

split_transaction_desc_t     split_transaction_table[NUM_TOTAL_TRANSACTIONS];
static split_shared_memory_t shared;
split_shared_memory_t *const split_shmem = &shared;

uint8_t crc8(const void *data, size_t len) {
    uint8_t crc = 0xff;
    for (const uint8_t *p = data; len--; ++p) {
        crc ^= *p;
        for (unsigned i = 0; i < 8; ++i)
            crc = crc & 0x80 ? (uint8_t)(crc << 1 ^ 0x31) : (uint8_t)(crc << 1);
    }
    return crc;
}

static unsigned calls;
static uint8_t  seen_m2s, seen_s2m;

static void user_rpc(uint8_t m2s, const void *in, uint8_t s2m, void *out) {
    assert(in == shared.rpc_m2s_buffer && out == shared.rpc_s2m_buffer);
    ++calls;
    seen_m2s = m2s;
    seen_s2m = s2m;
}

static void put_info(int8_t id, uint8_t m2s, uint8_t s2m, bool good_crc) {
    shared.rpc_info.payload.transaction_id = id;
    shared.rpc_info.payload.m2s_length     = m2s;
    shared.rpc_info.payload.s2m_length     = s2m;
    shared.rpc_info.checksum               = crc8(&shared.rpc_info.payload, sizeof shared.rpc_info.payload) ^ !good_crc;
    split_transaction_table[PUT_RPC_INFO].slave_callback(sizeof shared.rpc_info, &shared.rpc_info, sizeof shared.rpc_info, &shared.rpc_info);
}

static void put_data(void) {
    // The serial target receives exactly this many bytes into the buffer.
    assert(split_transaction_table[PUT_RPC_REQ_DATA].initiator2target_buffer_size <= sizeof shared.rpc_m2s_buffer);
    assert(split_transaction_table[GET_RPC_RESP_DATA].target2initiator_buffer_size <= sizeof shared.rpc_s2m_buffer);
}

static void execute(int8_t id) {
    shared.rpc_info.payload.transaction_id = id;
    split_transaction_table[EXECUTE_RPC].slave_callback(1, &shared.rpc_info.payload.transaction_id, 1, &shared.rpc_info.payload.transaction_id);
}

static void rejected(int8_t id, uint8_t m2s, uint8_t s2m, bool good_crc) {
    const unsigned before = calls;
    put_info(id, m2s, s2m, good_crc);
    assert(split_transaction_table[PUT_RPC_REQ_DATA].initiator2target_buffer_size == 0);
    assert(split_transaction_table[GET_RPC_RESP_DATA].target2initiator_buffer_size == 0);
    put_data();
    execute(id);
    assert(calls == before);
}

int main(void) {
    split_rpc_guard_install();
    split_transaction_table[RPC_ID_USER_TEST].slave_callback = user_rpc;

    put_info(RPC_ID_USER_TEST, RPC_M2S_BUFFER_SIZE, 12, true);
    put_data();
    execute(RPC_ID_USER_TEST);
    assert(calls == 1 && seen_m2s == RPC_M2S_BUFFER_SIZE && seen_s2m == 12);
    // One dispatch per info: a replayed EXECUTE does nothing.
    execute(RPC_ID_USER_TEST);
    assert(calls == 1);

    rejected(RPC_ID_USER_TEST, RPC_M2S_BUFFER_SIZE + 1, 4, true); // request would overrun the buffer
    rejected(RPC_ID_USER_TEST, 255, 4, true);
    rejected(RPC_ID_USER_TEST, 4, RPC_S2M_BUFFER_SIZE + 1, true); // reply would read past the buffer
    rejected(-1, 4, 4, true);                                     // negative index into the table
    rejected(-128, 4, 4, true);
    rejected(GET_RPC_RESP_DATA, 4, 4, true); // core RPC plumbing, not a handler
    rejected(PUT_RPC_INFO, 4, 4, true);
    rejected(NUM_TOTAL_TRANSACTIONS, 4, 4, true);
    rejected(RPC_ID_USER_TEST, 4, 4, false); // checksum mismatch

    // A valid info followed by an invalid one leaves nothing to execute.
    put_info(RPC_ID_USER_TEST, 4, 4, true);
    rejected(RPC_ID_USER_TEST, 200, 4, true);
    // EXECUTE must name the validated transaction.
    put_info(RPC_ID_USER_TEST, 4, 4, true);
    execute(PUT_RPC_INFO);
    execute(RPC_ID_USER_TEST);
    assert(calls == 1);

    puts("split RPC guard tests passed");
    return 0;
}
