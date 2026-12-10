/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Userspace stand-in for ctnand/mlcguard/mlcguard_compat.h.
 *
 * Used ONLY by the null_guard build ("make null"), which must build even when
 * the real core does not exist yet. "make real" uses the real header from
 * ../../mlcguard instead; nothing in the harness depends on this file's
 * details beyond the types u8/u16/u32/u64 and the errno values.
 */
#ifndef MLCGUARD_COMPAT_H
#define MLCGUARD_COMPAT_H

#include <stdint.h>
#include <stddef.h>
#include <errno.h>

typedef uint8_t  u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;

#ifndef EUCLEAN
#define EUCLEAN 117
#endif
#ifndef EBADMSG
#define EBADMSG 74
#endif

#endif /* MLCGUARD_COMPAT_H */
