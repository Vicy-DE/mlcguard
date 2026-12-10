/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * mlcguard_core.h - portable core of mlcguard: paired-page protection for
 * MLC NAND below UBI. Builds in the kernel and in userspace, see
 * mlcguard_compat.h.
 *
 * The core is NOT thread-safe: the caller serializes every call.
 *
 * Errors are negative errno values: -EUCLEAN, -EBADMSG, -EROFS, -EINVAL,
 * -EIO, -ENOMEM, or whatever the lower operations return.
 *
 * Block numbers: the core addresses the lower device (the whole raw
 * partition) in "lower" block numbers. Lower blocks 0 .. pool_blocks - 1 are
 * the backup pool, and exposed block b is lower block pool_blocks + b. The
 * offsets of mg_read()/mg_write() and the block numbers of mg_erase(),
 * mg_isbad() and mg_markbad() are exposed ones.
 *
 * The on-flash protocol is described in README.md.
 */
#ifndef MLCGUARD_CORE_H
#define MLCGUARD_CORE_H

#include "mlcguard_compat.h"

struct mg_dev;

struct mg_geometry {
	u32 nblocks;		/* lower blocks, pool included */
	u32 pages_per_block;	/* even, 8 .. MG_MAX_PPB */
	u32 page_size;
	u32 oob_avail;		/* free OOB bytes per page, >= MG_REC_HDR_SIZE */
};

struct mg_params {
	u32 pool_blocks;	/* format-time constant, >= 2 */
	u32 max_patches;	/* clamped to mg_pool_slots() - 2 */
	u32 cache_pages;	/* 0 disables the lower-page cache */
	int passthrough;	/* 1: write no BACKUP/ERASE records */
};

/*
 * The lower device. All calls come from inside a core call, so they are
 * serialized as well.
 *
 * Return values of the read operations: 0, -EUCLEAN (data correct, but many
 * bitflips), -EBADMSG (uncorrectable; the buffers hold whatever was read) or
 * another negative errno. An unprogrammed page reads as 0xFF and returns 0.
 */
struct mg_lower_ops {
	/*
	 * @data and @oob may each be NULL. @oob receives the first @ooblen
	 * free OOB bytes (the kernel's MTD_OPS_AUTO_OOB layout).
	 */
	int (*read_page)(void *ctx, u32 blk, u32 page, u8 *data, u8 *oob,
			 u32 ooblen);
	/* @oob may be NULL. */
	int (*write_page)(void *ctx, u32 blk, u32 page, const u8 *data,
			  const u8 *oob, u32 ooblen);
	int (*erase_block)(void *ctx, u32 blk);
	int (*block_isbad)(void *ctx, u32 blk);	/* 1 bad, 0 good, <0 error */
	int (*block_markbad)(void *ctx, u32 blk);
	/*
	 * Optional, may be NULL: read the data of @npages consecutive pages
	 * of one block in one request. The result describes the range as a
	 * whole: -EBADMSG if any page is uncorrectable (the buffer is filled
	 * all the same), else -EUCLEAN if any page has many bitflips, else 0.
	 * Without it the core reads page by page.
	 */
	int (*read_pages)(void *ctx, u32 blk, u32 page, u32 npages, u8 *data);
};

/* Counters count since attach; the u32 fields are the current state. */
struct mg_stats {
	u64 seq;		/* newest record sequence number */
	u64 backups;		/* BACKUP records written */
	u64 patches_created;
	u64 patch_reads;	/* pages served from a patch */
	u64 erase_records;	/* ERASE records written */
	u64 pool_erases;
	u32 patches_live;
	u32 pool_head;		/* MG_NO_BLOCK while there is none */
	u32 pool_bad;		/* bad or retired pool blocks */
	u32 readonly;		/* 0, MG_RO_HARD or MG_RO_PATCH_LIMIT */
	u64 backup_reads;	/* backups whose source was read from flash */
};

#define MG_MAX_PPB		65536u		/* tpage is 16 bits */
#define MG_NO_BLOCK		0xFFFFFFFFu	/* "no pool head" in mg_stats */

/*
 * mg_stats.readonly; any non-zero value makes mg_write() fail with -EROFS.
 *
 * MG_RO_HARD: the pool is unusable. Write, erase and markbad fail.
 * MG_RO_PATCH_LIMIT: more than max_patches live patches. Write fails; erase
 * and markbad work and drain the patches. Cleared at <= max_patches.
 */
#define MG_RO_HARD		1
#define MG_RO_PATCH_LIMIT	2

/*
 * Scan the pool, recover and start a new pool head. An empty pool is
 * formatted. max_patches above mg_pool_slots() - 2 is clamped (a pool block
 * must hold START, every live patch and one more record).
 */
int mg_attach(struct mg_dev **out, const struct mg_geometry *g,
	      const struct mg_params *p, const struct mg_lower_ops *ops,
	      void *ctx);

/* Free the memory. No flash I/O; call mg_sync() first for a clean shutdown. */
void mg_detach(struct mg_dev *d);

u32 mg_exposed_blocks(const struct mg_dev *d);

/*
 * Any offset and length. Returns 0, -EUCLEAN (data correct; a page was served
 * from a patch or the lower device reported many bitflips), -EBADMSG (the
 * buffer is filled all the same) or another negative errno.
 */
int mg_read(struct mg_dev *d, u64 off, u32 len, u8 *buf);

/* Page-aligned offset and length, else -EINVAL. */
int mg_write(struct mg_dev *d, u64 off, u32 len, const u8 *buf);

/*
 * mg_write() that also reports how many bytes (whole pages, from the start)
 * reached flash before an error. @written may be NULL.
 */
int mg_write_ex(struct mg_dev *d, u64 off, u32 len, const u8 *buf,
		u32 *written);

int mg_erase(struct mg_dev *d, u32 block);
int mg_isbad(struct mg_dev *d, u32 block);
int mg_markbad(struct mg_dev *d, u32 block);

/*
 * Mark the backup log clean: if the newest record is a BACKUP whose upper
 * page program returned success, append a CLEAN record, so that the next
 * attach does not promote that BACKUP to a patch. No flash I/O otherwise,
 * so calling it often costs nothing. Call it when no write is in flight
 * (the caller's lock guarantees that): on sync, on orderly reboot or
 * power-off, and before mg_detach() on unbind. Returns 0, -EROFS when
 * read-only (MG_RO_HARD), or a pool write error.
 */
int mg_sync(struct mg_dev *d);

void mg_get_stats(const struct mg_dev *d, struct mg_stats *s);

/*
 * Page pairing. Both return -EINVAL if @ppb is not even and in
 * [8, MG_MAX_PPB] or the page is not below @ppb.
 */
int mg_page_is_lower(u32 page, u32 ppb);	/* 1 lower, 0 upper */
int mg_partner_lower(u32 upper_page, u32 ppb);	/* -1 if the page is lower */

/* ---- On-flash format (for tools and simulators) ---- */

/* Record header: 24 bytes at the start of the free (AUTO layout) OOB bytes. */
#define MG_REC_MAGIC		0x474D		/* le16: bytes 'M', 'G' */
#define MG_REC_VERSION		1
#define MG_REC_HDR_SIZE		24

/*
 * Record types
 *
 * START:  slot 0 of every pool block.
 * BACKUP: copy of lower page tblock/tpage, made before its upper partner is
 *         programmed.
 * PATCH:  live replacement for the damaged lower page tblock/tpage.
 * ERASE:  data block tblock is about to be erased.
 * CLEAN:  the upper page program after the newest BACKUP (tblock/tpage)
 *         completed: attach does not promote that BACKUP.
 */
#define MG_REC_START		1
#define MG_REC_BACKUP		2
#define MG_REC_PATCH		3
#define MG_REC_ERASE		4
#define MG_REC_CLEAN		5

/*
 * Descriptor at the start of the data page of START, ERASE and CLEAN records
 * (the rest of the page is zero). Informational, except that attach refuses a
 * pool whose START descriptor names a different pool_blocks, pages_per_block
 * or page_size: a changed pool_blocks parameter would shift every exposed
 * block and erase live data.
 *   0  "MLCGUARD"   8 bytes
 *   8  le32 descriptor version (1)
 *  12  le32 pool_blocks
 *  16  le32 pages_per_block
 *  20  le32 page_size
 *  24  le32 nblocks (informational)
 *  28  le32 record type
 */
#define MG_DESC_MAGIC		"MLCGUARD"
#define MG_DESC_VERSION		1
#define MG_DESC_SIZE		32

/* Decoded record header (host byte order). */
struct mg_rec_hdr {
	u16 magic;
	u8  version;
	u8  type;
	u32 seq;	/* strictly increasing over all records; 0 is invalid */
	u32 tblock;	/* lower block number */
	u16 tpage;
	u16 count;	/* START: number of PATCH records that follow */
	u32 dcrc;	/* mg_crc32_le(~0, page data, page_size) */
	u32 hcrc;	/* mg_crc32_le(~0, header bytes 0..19, 20) */
};

/*
 * Encode @h into 24 bytes at @oob. h->hcrc is ignored and computed; h->magic
 * and h->version are written as given (use MG_REC_MAGIC / MG_REC_VERSION).
 */
void mg_rec_encode(u8 *oob, const struct mg_rec_hdr *h);

/*
 * Decode and check a record. Returns 0 if magic, version, type and hcrc are
 * valid and, when @data is not NULL, dcrc matches the page data; otherwise a
 * negative value (-ENOENT: not a record header, -EBADMSG: damaged record).
 */
int mg_rec_decode(const u8 *oob, const u8 *data, u32 page_size,
		  struct mg_rec_hdr *h);

/* Number of record slots (= lower pages) in a pool block: ppb / 2. */
u32 mg_pool_slots(u32 ppb);

/* Page that holds pool slot @slot: 0, 1, 3, 5, ... (all lower pages). */
u32 mg_slot_page(u32 slot);

#endif /* MLCGUARD_CORE_H */
