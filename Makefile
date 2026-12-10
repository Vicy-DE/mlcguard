# SPDX-License-Identifier: GPL-2.0-or-later
#
# mlcguard: out-of-tree kernel module plus userspace self tests.
#
#   make KDIR=<kernel build dir>   build mlcguard.ko (default: cross, ARCH=arm)
#   make check                     build and run the userspace self tests
#   make check-san                 the same under ASan and UBSan
#   make clean
#
# Kbuild reads the Kbuild file in this directory, not this Makefile. DKMS
# calls Kbuild directly (see dkms.conf), natively on the target.

KDIR		?= /lib/modules/$(shell uname -r)/build
ARCH		?= arm
CROSS_COMPILE	?= arm-linux-gnueabihf-
HOSTCC		?= gcc
USER_CFLAGS	?= -std=gnu11 -O2 -Wall -Wextra -Werror -DMG_USERSPACE
SAN_CFLAGS	?= -g -fsanitize=address,undefined -fno-sanitize-recover=undefined
USER_DIR	:= build-user

CORE_DEPS := mlcguard_core.c mlcguard_core.h mlcguard_compat.h
KMAKE = $(MAKE) -C $(KDIR) M=$(CURDIR) ARCH=$(ARCH) CROSS_COMPILE=$(CROSS_COMPILE)

.PHONY: all modules clean check check-san

all: modules

modules:
	$(KMAKE) modules

$(USER_DIR):
	mkdir -p $@

# The core alone must compile cleanly in userspace.
$(USER_DIR)/mlcguard_core.o: $(CORE_DEPS) | $(USER_DIR)
	$(HOSTCC) $(USER_CFLAGS) -c $< -o $@

$(USER_DIR)/selftest_pairing: selftest_pairing.c $(CORE_DEPS) | $(USER_DIR)
	$(HOSTCC) $(USER_CFLAGS) selftest_pairing.c mlcguard_core.c -o $@

# selftest_core.c includes mlcguard_core.c to redirect its log output.
$(USER_DIR)/selftest_core: selftest_core.c $(CORE_DEPS) | $(USER_DIR)
	$(HOSTCC) $(USER_CFLAGS) selftest_core.c -o $@

$(USER_DIR)/selftest_pairing-san: selftest_pairing.c $(CORE_DEPS) | $(USER_DIR)
	$(HOSTCC) $(USER_CFLAGS) $(SAN_CFLAGS) selftest_pairing.c mlcguard_core.c -o $@

$(USER_DIR)/selftest_core-san: selftest_core.c $(CORE_DEPS) | $(USER_DIR)
	$(HOSTCC) $(USER_CFLAGS) $(SAN_CFLAGS) selftest_core.c -o $@

check: $(USER_DIR)/mlcguard_core.o $(USER_DIR)/selftest_pairing $(USER_DIR)/selftest_core
	./$(USER_DIR)/selftest_pairing
	./$(USER_DIR)/selftest_core

check-san: $(USER_DIR)/selftest_pairing-san $(USER_DIR)/selftest_core-san
	./$(USER_DIR)/selftest_pairing-san
	./$(USER_DIR)/selftest_core-san

clean:
	rm -rf $(USER_DIR)
	if [ -d "$(KDIR)" ]; then $(KMAKE) clean; fi
