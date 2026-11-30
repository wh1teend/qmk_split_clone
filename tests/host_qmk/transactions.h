// SPDX-License-Identifier: GPL-2.0-or-later
// Host stand-in for the parts of quantum/split_common/transactions.h and transport.h the RPC guard uses.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define RPC_M2S_BUFFER_SIZE 136
#define RPC_S2M_BUFFER_SIZE 32

enum { PUT_RPC_INFO = 20, PUT_RPC_REQ_DATA, EXECUTE_RPC, GET_RPC_RESP_DATA, RPC_ID_USER_TEST, NUM_TOTAL_TRANSACTIONS };

typedef void (*slave_callback_t)(uint8_t initiator2target_buffer_size, const void *initiator2target_buffer, uint8_t target2initiator_buffer_size, void *target2initiator_buffer);

typedef struct {
    uint8_t          initiator2target_buffer_size;
    uint16_t         initiator2target_offset;
    uint8_t          target2initiator_buffer_size;
    uint16_t         target2initiator_offset;
    slave_callback_t slave_callback;
} split_transaction_desc_t;

typedef struct {
    uint8_t checksum;
    struct {
        int8_t  transaction_id;
        uint8_t m2s_length;
        uint8_t s2m_length;
    } payload;
} rpc_sync_info_t;

typedef struct {
    rpc_sync_info_t rpc_info;
    uint8_t         rpc_m2s_buffer[RPC_M2S_BUFFER_SIZE];
    uint8_t         rpc_s2m_buffer[RPC_S2M_BUFFER_SIZE];
} split_shared_memory_t;

extern split_transaction_desc_t     split_transaction_table[NUM_TOTAL_TRANSACTIONS];
extern split_shared_memory_t *const split_shmem;
