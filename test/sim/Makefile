# SPDX-License-Identifier: GPL-2.0-or-later
# mlcguard userspace power-cut harness. See README.md.
#
#   make null    build harness + null_guard (no protection) and run the
#                self-test: 0 failures without cuts, failures detected with cuts
#   make real    build harness + ../../mlcguard/mlcguard_core.c, short cut run
#   make test    directed tests + a 2000-cut run against the real core
#   make soak    50000 cuts against the real core (non-sanitizer build)
#   make test-faults   extra real-core runs: torn-mixed, fail injection, tiny
#                      pool, small geometry, async scrub, lazy recovery,
#                      page-by-page lower reads;
#                      passthrough / extra-damage (expected to fail)
#   make test-gaps     damaged pool records (no wrong data allowed, -EBADMSG
#                      losses tolerated), mg_sync under cuts, clean reboots
#                      without scrubbing (no patch may accumulate)
#   make asan    sanitizer builds only      make fast   non-sanitizer builds only
#
# Variables: SEED=1 CUTS=2000 SOAK_CUTS=50000 CORE_DIR=../../mlcguard

CC        ?= gcc
CORE_DIR  ?= ../../mlcguard
SEED      ?= 1
CUTS      ?= 2000
SOAK_CUTS ?= 50000

WARN   := -Wall -Wextra
BASE   := -O2 -g $(WARN) -std=gnu11 -DMG_USERSPACE -include simlog.h
SAN    := -fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=undefined

HARNESS_SRC := simnand.c workload.c
HARNESS_HDR := simnand.h workload.h prng.h simlog.h

NULL_INC  := -Icontract
NULL_SRC  := null_guard.c
NULL_DEPS := $(NULL_SRC) contract/mlcguard_core.h contract/mlcguard_compat.h

REAL_INC  := -I$(CORE_DIR)
REAL_SRC  := $(CORE_DIR)/mlcguard_core.c $(wildcard $(CORE_DIR)/mlcguard_compat*.c)
REAL_DEPS := $(REAL_SRC) $(wildcard $(CORE_DIR)/*.h)

export ASAN_OPTIONS  ?= abort_on_error=1:detect_leaks=1
export UBSAN_OPTIONS ?= print_stacktrace=1:halt_on_error=1

NULL_BINS := cutloop-null cutloop-null-fast tests-null
REAL_BINS := cutloop-real cutloop-real-fast tests-real

.PHONY: all null real test soak test-faults test-gaps asan fast clean check-core

all: cutloop-null tests-null

# ---------- builds ----------
cutloop-null: cutloop.c $(HARNESS_SRC) $(HARNESS_HDR) $(NULL_DEPS)
	$(CC) $(BASE) $(SAN) $(NULL_INC) -DGUARD_NAME='"null"' -o $@ cutloop.c $(HARNESS_SRC) $(NULL_SRC)
cutloop-null-fast: cutloop.c $(HARNESS_SRC) $(HARNESS_HDR) $(NULL_DEPS)
	$(CC) $(BASE) $(NULL_INC) -DGUARD_NAME='"null"' -o $@ cutloop.c $(HARNESS_SRC) $(NULL_SRC)
tests-null: tests.c $(HARNESS_SRC) $(HARNESS_HDR) $(NULL_DEPS)
	$(CC) $(BASE) $(SAN) $(NULL_INC) -DGUARD_NAME='"null"' -o $@ tests.c $(HARNESS_SRC) $(NULL_SRC)

check-core:
	@test -f $(CORE_DIR)/mlcguard_core.c || { echo "core not found: $(CORE_DIR)/mlcguard_core.c"; exit 2; }

cutloop-real: cutloop.c $(HARNESS_SRC) $(HARNESS_HDR) $(REAL_DEPS) | check-core
	$(CC) $(BASE) $(SAN) $(REAL_INC) -DGUARD_NAME='"mlcguard"' -o $@ cutloop.c $(HARNESS_SRC) $(REAL_SRC)
cutloop-real-fast: cutloop.c $(HARNESS_SRC) $(HARNESS_HDR) $(REAL_DEPS) | check-core
	$(CC) $(BASE) $(REAL_INC) -DGUARD_NAME='"mlcguard"' -o $@ cutloop.c $(HARNESS_SRC) $(REAL_SRC)
tests-real: tests.c $(HARNESS_SRC) $(HARNESS_HDR) $(REAL_DEPS) | check-core
	$(CC) $(BASE) $(SAN) $(REAL_INC) -DGUARD_NAME='"mlcguard"' -o $@ tests.c $(HARNESS_SRC) $(REAL_SRC)

asan: cutloop-null tests-null $(if $(wildcard $(CORE_DIR)/mlcguard_core.c),cutloop-real tests-real)
fast: cutloop-null-fast $(if $(wildcard $(CORE_DIR)/mlcguard_core.c),cutloop-real-fast)

# ---------- runs ----------
# Harness self-test against the unprotected null guard.
null: cutloop-null
	@echo "== null guard, clean reboots (no cuts): must report 0 failures =="
	./cutloop-null --clean --cuts $(CUTS) --seed $(SEED)
	@echo "== null guard, power cuts: harness must DETECT lost acknowledged pages =="
	./cutloop-null --cuts $(CUTS) --seed $(SEED) --expect-fail --max-fail-print 5

real: cutloop-real
	./cutloop-real --cuts 300 --seed $(SEED)

test: tests-real cutloop-real
	./tests-real
	./cutloop-real --cuts $(CUTS) --seed $(SEED)

test-faults: cutloop-real
	./cutloop-real --cuts 1000 --seed $(SEED) --torn-mixed
	./cutloop-real --cuts 1000 --seed $(SEED) --prog-fail 0.00002 --erase-fail 0.0005 --bad-blocks 4 --pool-blocks 12 --allow-readonly
	./cutloop-real --cuts 1000 --seed $(SEED) --pool-blocks 3 --max-patches 8
	./cutloop-real --cuts 2000 --seed $(SEED) --pool-blocks 4
	./cutloop-real --cuts 1000 --seed $(SEED) --nblocks 64 --ppb 64 --page-size 512 --pool-blocks 4 --torn-mixed
	./cutloop-real --cuts 1000 --seed $(SEED) --async-scrub
	./cutloop-real --cuts 1000 --seed $(SEED) --lazy-recovery --heads 8 --cache-pages 0
	./cutloop-real --cuts 1000 --seed $(SEED) --page-reads
	./cutloop-real --cuts 300 --seed $(SEED) --passthrough --expect-fail --max-fail-print 3
	./cutloop-real --cuts 300 --seed $(SEED) --extra-damage-exposed --expect-fail --max-fail-print 3
	./cutloop-real --cuts 300 --seed $(SEED) --extra-damage --expect-fail --max-fail-print 3

test-gaps: tests-real cutloop-real
	./tests-real pool-damage clean-reboot patch-limit
	./cutloop-real --cuts 1000 --seed $(SEED) --extra-damage --allow-loss --max-fail-print 3
	./cutloop-real --cuts 1000 --seed $(SEED) --extra-damage --torn-mixed --allow-loss --sync-prob 0.01 --max-fail-print 3
	./cutloop-real --cuts 1000 --seed $(SEED) --sync-prob 0.01
	./cutloop-real --cuts 500 --seed $(SEED) --clean --no-scrub --max-live-patches 0

soak: cutloop-real-fast
	./cutloop-real-fast --cuts $(SOAK_CUTS) --seed $(SEED)

clean:
	rm -f $(NULL_BINS) $(REAL_BINS)
