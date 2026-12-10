/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Transcription of the mlcguard core API contract, used ONLY by the null_guard
 * build ("make null"). "make real" compiles the harness against the real
 * ../../mlcguard/mlcguard_core.h instead, so any drift between this file and
 * the real header shows up as a compile error there, not as a silent mismatch.
 */
#ifndef MLCGUARD_CORE_H
#define MLCGUARD_CORE_H

#include "mlcguard_compat.h"

struct mg_dev;

struct mg_geometry {
	u32 nblocks;
	u32 pages_per_block;
	u32 page_size;
	u32 oob_avail;
};

struct mg_params {
	u32 pool_blocks;
	u32 max_patches;
	u32 cache_pages;
	int passthrough;
};

struct mg_lower_ops {
	/* 0 | -EUCLEAN | -EBADMSG | -errno; data/oob may be NULL;
	 * unprogrammed = 0xFF, returns 0 */
	int (*read_page)(void *ctx, u32 blk, u32 page, u8 *data, u8 *oob, u32 ooblen);
	int (*write_page)(void *ctx, u32 blk, u32 page, const u8 *data, const u8 *oob, u32 ooblen);
	int (*erase_block)(void *ctx, u32 blk);
	int (*block_isbad)(void *ctx, u32 blk);   /* 1 bad, 0 good */
	int (*block_markbad)(void *ctx, u32 blk);
	/* optional (may be NULL): data of npages consecutive pages of one block */
	int (*read_pages)(void *ctx, u32 blk, u32 page, u32 npages, u8 *data);
};

struct mg_stats {
	u64 seq, backups, patches_created, patch_reads, erase_records, pool_erases;
	u32 patches_live, pool_head, pool_bad, readonly;
	u64 backup_reads;
};

int  mg_attach(struct mg_dev **out, const struct mg_geometry *geo,
	       const struct mg_params *par, const struct mg_lower_ops *ops, void *ctx);
void mg_detach(struct mg_dev *d);                 /* no flash I/O */
u32  mg_exposed_blocks(const struct mg_dev *d);   /* exposed b == lower pool_blocks + b */
int  mg_read(struct mg_dev *d, u64 off, u32 len, u8 *buf);
int  mg_write(struct mg_dev *d, u64 off, u32 len, const u8 *buf);
int  mg_erase(struct mg_dev *d, u32 block);
int  mg_isbad(struct mg_dev *d, u32 block);
int  mg_markbad(struct mg_dev *d, u32 block);
void mg_get_stats(const struct mg_dev *d, struct mg_stats *s);
int  mg_page_is_lower(u32 page, u32 ppb);
int  mg_partner_lower(u32 upper_page, u32 ppb);   /* -1 if lower */

/* Additions used by the harness (see ../../mlcguard/mlcguard_core.h) */
#define MG_RO_HARD		1
#define MG_RO_PATCH_LIMIT	2
int  mg_sync(struct mg_dev *d);   /* close the newest BACKUP with a CLEAN record */

#endif /* MLCGUARD_CORE_H */
