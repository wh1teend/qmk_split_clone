# SPDX-License-Identifier: GPL-2.0-or-later
# Host tests: a C compiler is enough, no QMK checkout or ARM toolchain.
CFLAGS ?= -std=c11 -Wall -Wextra -Werror -UNDEBUG
BUILD ?= build

test: $(BUILD)/test_split_clone $(BUILD)/test_split_rpc_guard
	$(BUILD)/test_split_clone
	$(BUILD)/test_split_rpc_guard

$(BUILD)/test_split_clone: tests/test_split_clone.c split_clone_core.c split_clone.h
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS) -o $@ tests/test_split_clone.c

$(BUILD)/test_split_rpc_guard: tests/test_split_rpc_guard.c split_rpc_guard.c tests/host_qmk/*.h
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS) -Wno-unused-parameter -Itests/host_qmk -o $@ tests/test_split_rpc_guard.c

clean:
	rm -rf $(BUILD)

.PHONY: test clean
