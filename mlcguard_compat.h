/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * mlcguard_compat.h - the one place that knows whether the mlcguard core is
 * built into the kernel module or into a userspace test program.
 *
 * mlcguard_core.c uses nothing but what this header provides, so the code
 * that runs in the kernel is the code that the power-cut simulator tests.
 *
 *   __KERNEL__     <linux/...> headers, kmalloc(), crc32_le(), pr_*()
 *   MG_USERSPACE   libc, and a bit-exact copy of crc32_le()
 *
 * Both sides provide:
 *
 *   u8 u16 u32 u64                   fixed-width integer types
 *   mg_alloc(sz) mg_zalloc(sz)       allocation; only called from mg_attach()
 *   mg_free(p)                       (the I/O path does not allocate)
 *   mg_crc32_le(crc, p, len)         the kernel's crc32_le(): no inversion on
 *                                    entry or exit; callers seed with ~0
 *   mg_div_u64_rem(n, d, &rem)       64-by-32 division (32-bit ARM has no
 *                                    libgcc division in the kernel)
 *   mg_pr_err/warn/notice/info/debug logging with a "mlcguard: " prefix
 *   mg_pr_err_rl/warn_rl             the same, rate-limited in the kernel: for
 *                                    messages that an I/O request can trigger
 *
 * Userspace hooks (define them before the first include of this header):
 *
 *   MG_HAVE_KTYPES          the program already has u8/u16/u32/u64 typedefs
 *   MG_LOG(lvl, fmt, ...)   replaces the default fprintf(stderr, ...) logger;
 *                           lvl is "err", "warn", "notice", "info" or "debug"
 *   MG_MALLOC(sz) MG_FREE(p)  replace malloc()/free(), e.g. to count
 *                           allocations or to inject failures
 *   MG_DEBUG                compile the debug messages in
 */
#ifndef MLCGUARD_COMPAT_H
#define MLCGUARD_COMPAT_H

#if defined(__KERNEL__)

/*
 * For mlcguard_core.c, which includes this header before any other. A file
 * that includes <linux/...> headers first must define pr_fmt itself.
 */
#ifndef pr_fmt
#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt
#endif

#include <linux/types.h>
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/slab.h>
#include <linux/crc32.h>
#include <linux/printk.h>
#include <linux/math64.h>

#define mg_alloc(sz)		kmalloc((sz), GFP_KERNEL)
#define mg_zalloc(sz)		kzalloc((sz), GFP_KERNEL)
#define mg_free(p)		kfree(p)

#define mg_crc32_le(crc, p, len)	crc32_le((crc), (p), (len))
#define mg_div_u64_rem(n, d, rem)	div_u64_rem((n), (d), (rem))

#define mg_pr_err(fmt, ...)	pr_err(fmt, ##__VA_ARGS__)
#define mg_pr_warn(fmt, ...)	pr_warn(fmt, ##__VA_ARGS__)
#define mg_pr_notice(fmt, ...)	pr_notice(fmt, ##__VA_ARGS__)
#define mg_pr_info(fmt, ...)	pr_info(fmt, ##__VA_ARGS__)
#define mg_pr_debug(fmt, ...)	pr_debug(fmt, ##__VA_ARGS__)
#define mg_pr_err_rl(fmt, ...)	pr_err_ratelimited(fmt, ##__VA_ARGS__)
#define mg_pr_warn_rl(fmt, ...)	pr_warn_ratelimited(fmt, ##__VA_ARGS__)

#elif defined(MG_USERSPACE)

#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <errno.h>

#ifndef MG_HAVE_KTYPES
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
#endif

#ifndef MG_MALLOC
#define MG_MALLOC(sz)		malloc(sz)
#define MG_FREE(p)		free(p)
#endif

static inline void *mg_zalloc(size_t sz)
{
	void *p = MG_MALLOC(sz);

	if (p)
		memset(p, 0, sz);
	return p;
}

#define mg_alloc(sz)		MG_MALLOC(sz)
#define mg_free(p)		MG_FREE(p)

/*
 * Reflected CRC-32, polynomial 0xEDB88320, no inversion on entry or exit:
 * bit for bit the kernel's crc32_le(). mg_crc32_le(~0u, "123456789", 9)
 * returns 0x340BC6D9 (the complement of the textbook check value
 * 0xCBF43926). Slicing-by-8, because the simulator spends its time here.
 */
static inline u32 mg_crc32_le(u32 crc, const void *p, size_t len)
{
	static u32 tbl[8][256];
	static int tbl_ready;
	const u8 *b = p;
	u32 i, k, c;

	if (!tbl_ready) {
		for (i = 0; i < 256; i++) {
			c = i;
			for (k = 0; k < 8; k++)
				c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1)));
			tbl[0][i] = c;
		}
		for (k = 1; k < 8; k++)
			for (i = 0; i < 256; i++)
				tbl[k][i] = (tbl[k - 1][i] >> 8) ^
					    tbl[0][tbl[k - 1][i] & 0xFF];
		tbl_ready = 1;
	}
	for (; len >= 8; len -= 8, b += 8) {
		crc ^= (u32)b[0] | ((u32)b[1] << 8) | ((u32)b[2] << 16) |
		       ((u32)b[3] << 24);
		crc = tbl[7][crc & 0xFF] ^ tbl[6][(crc >> 8) & 0xFF] ^
		      tbl[5][(crc >> 16) & 0xFF] ^ tbl[4][crc >> 24] ^
		      tbl[3][b[4]] ^ tbl[2][b[5]] ^ tbl[1][b[6]] ^ tbl[0][b[7]];
	}
	while (len--)
		crc = (crc >> 8) ^ tbl[0][(crc ^ *b++) & 0xFF];
	return crc;
}

static inline u64 mg_div_u64_rem(u64 n, u32 d, u32 *rem)
{
	*rem = (u32)(n % d);
	return n / d;
}

#ifndef MG_LOG
#define MG_LOG(lvl, fmt, ...) \
	fprintf(stderr, "mlcguard[" lvl "]: " fmt, ##__VA_ARGS__)
#endif

#define mg_pr_err(fmt, ...)	MG_LOG("err", fmt, ##__VA_ARGS__)
#define mg_pr_warn(fmt, ...)	MG_LOG("warn", fmt, ##__VA_ARGS__)
#define mg_pr_notice(fmt, ...)	MG_LOG("notice", fmt, ##__VA_ARGS__)
#define mg_pr_info(fmt, ...)	MG_LOG("info", fmt, ##__VA_ARGS__)
#ifdef MG_DEBUG
#define mg_pr_debug(fmt, ...)	MG_LOG("debug", fmt, ##__VA_ARGS__)
#else
#define mg_pr_debug(fmt, ...) \
	do { if (0) MG_LOG("debug", fmt, ##__VA_ARGS__); } while (0)
#endif
#define mg_pr_err_rl(fmt, ...)	mg_pr_err(fmt, ##__VA_ARGS__)
#define mg_pr_warn_rl(fmt, ...)	mg_pr_warn(fmt, ##__VA_ARGS__)

#else
#error "mlcguard_compat.h: build with Kbuild (__KERNEL__) or define MG_USERSPACE"
#endif

#endif /* MLCGUARD_COMPAT_H */
