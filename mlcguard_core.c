// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * mlcguard_core.c - lower-page backup log for MLC NAND.
 *
 * Programming an upper page re-programs the cells of its paired lower page.
 * If power fails during that program, the lower page - written earlier and
 * already acknowledged - can become unreadable. Before every upper-page
 * program this core copies the paired lower page into a log (the "pool") at
 * the start of the device. After a power cut the newest copy is promoted to
 * a "patch" that replaces the damaged page until the block is erased.
 *
 * Portable: kernel module and userspace (see mlcguard_compat.h).
 * Not thread-safe: the caller serializes every entry point.
 * Protocol: README.md. Every invariant the protocol relies on is stated next
 * to the code that keeps it.
 *
 * Copyright (C) 2026 Vicy-DE <maier_victor@web.de>
 */
#include "mlcguard_core.h"

#define MG_U32_MAX	0xFFFFFFFFu

struct mg_patch {
	u32 blk;		/* lower block */
	u32 page;
	u8 *data;		/* page_size bytes */
};

struct mg_cache_ent {
	u32 blk;		/* lower block */
	u32 page;
	u64 stamp;		/* LRU clock; 0 = unused */
	u8 *data;		/* page_size bytes */
};

struct mg_dev {
	struct mg_geometry g;
	struct mg_params p;
	const struct mg_lower_ops *ops;
	void *ctx;

	u32 slots;		/* record slots (lower pages) per pool block */
	u32 exposed;		/* exposed blocks */
	u64 exposed_bytes;
	u32 max_patches;	/* p.max_patches, clamped */

	/* Pool */
	u8 *pool_bad;		/* per pool block: factory bad or retired */
	u32 nbad;
	u32 head;		/* block records are appended to, or MG_NO_BLOCK */
	u32 next_slot;		/* next unused slot in head */
	u32 seq;		/* last sequence number used or seen */

	/* Newest valid record on flash (type 0: none) */
	u8 last_type;
	u32 last_tblock;
	u32 last_tpage;
	/*
	 * last_type is a BACKUP whose upper page program returned success:
	 * mg_sync() may close it with a CLEAN record.
	 */
	u8 backup_done;

	/* Live patches */
	struct mg_patch *patches;
	u32 npatches;
	u32 patch_cap;
	u8 **spare;		/* page buffers for new patches, see patch_set() */
	u32 nspare;

	/* Recently written lower pages whose upper partner is still pending */
	struct mg_cache_ent *cache;
	u32 ncache;
	u64 cache_clock;

	u8 *bounce;		/* page buffer: unaligned reads, partner reads, scans */
	u8 *meta;		/* data page of START, ERASE and CLEAN records */
	u8 hdr[MG_REC_HDR_SIZE];

	int readonly;

	u64 st_backups;
	u64 st_patches_created;
	u64 st_patch_reads;
	u64 st_erase_records;
	u64 st_pool_erases;
	u64 st_backup_reads;
};

/* ------------------------------------------------------------------------ */
/* Byte order                                                                */

static void put_le16(u8 *p, u16 v)
{
	p[0] = (u8)v;
	p[1] = (u8)(v >> 8);
}

static void put_le32(u8 *p, u32 v)
{
	p[0] = (u8)v;
	p[1] = (u8)(v >> 8);
	p[2] = (u8)(v >> 16);
	p[3] = (u8)(v >> 24);
}

static u16 get_le16(const u8 *p)
{
	return (u16)(p[0] | (p[1] << 8));
}

static u32 get_le32(const u8 *p)
{
	return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) |
	       ((u32)p[3] << 24);
}

/* ------------------------------------------------------------------------ */
/* Page pairing                                                              */

/*
 * Distance-3 pairing, the intended physical scheme for this chip family:
 *
 *   lower pages: 0, and every odd page except the last (ppb - 1)
 *   upper pages: every even page >= 2, and the last page ppb - 1
 *   partner(2) = 0, partner(ppb - 1) = ppb - 3, partner(n) = n - 3 (even n >= 4)
 *
 * For ppb = 256: lower = 0,1,3,...,253 and upper = 2,4,...,254,255, 128 each,
 * a bijection.
 *
 * Linux's nand_base.c nand_pairing_dist3_get_info() tests "page is odd"
 * before it special-cases the last page, so it reports page ppb - 1 as a
 * lower page (group 0, pair ppb/2), while its own
 * nand_pairing_dist3_get_wunit() maps (pair ppb/2 - 1, group 1) to page
 * ppb - 1. The rule above follows get_wunit(): the last page is the upper
 * partner of page ppb - 3. Do not "fix" this to match get_info().
 */
static int ppb_valid(u32 ppb)
{
	return ppb >= 8 && !(ppb & 1) && ppb <= MG_MAX_PPB;
}

int mg_page_is_lower(u32 page, u32 ppb)
{
	if (!ppb_valid(ppb) || page >= ppb)
		return -EINVAL;
	if (page == 0)
		return 1;
	if (page == ppb - 1)
		return 0;
	return (int)(page & 1);
}

int mg_partner_lower(u32 upper_page, u32 ppb)
{
	int lower = mg_page_is_lower(upper_page, ppb);

	if (lower < 0)
		return lower;
	if (lower)
		return -1;
	if (upper_page == 2)
		return 0;
	if (upper_page == ppb - 1)
		return (int)(ppb - 3);
	return (int)(upper_page - 3);
}

/* Upper partner of lower page @q (valid ppb and lower page): the inverse. */
static u32 upper_partner(u32 q, u32 ppb)
{
	if (q == 0)
		return 2;
	if (q == ppb - 3)
		return ppb - 1;
	return q + 3;
}

u32 mg_pool_slots(u32 ppb)
{
	return ppb / 2;
}

u32 mg_slot_page(u32 slot)
{
	return slot ? 2 * slot - 1 : 0;
}

/* ------------------------------------------------------------------------ */
/* Record header                                                             */

void mg_rec_encode(u8 *oob, const struct mg_rec_hdr *h)
{
	put_le16(oob + 0, h->magic);
	oob[2] = h->version;
	oob[3] = h->type;
	put_le32(oob + 4, h->seq);
	put_le32(oob + 8, h->tblock);
	put_le16(oob + 12, h->tpage);
	put_le16(oob + 14, h->count);
	put_le32(oob + 16, h->dcrc);
	put_le32(oob + 20, mg_crc32_le(~0u, oob, 20));
}

int mg_rec_decode(const u8 *oob, const u8 *data, u32 page_size,
		  struct mg_rec_hdr *h)
{
	struct mg_rec_hdr t;

	if (!oob)
		return -EINVAL;
	t.magic = get_le16(oob + 0);
	t.version = oob[2];
	t.type = oob[3];
	t.seq = get_le32(oob + 4);
	t.tblock = get_le32(oob + 8);
	t.tpage = get_le16(oob + 12);
	t.count = get_le16(oob + 14);
	t.dcrc = get_le32(oob + 16);
	t.hcrc = get_le32(oob + 20);
	if (h)
		*h = t;

	if (t.magic != MG_REC_MAGIC)
		return -ENOENT;
	if (t.hcrc != mg_crc32_le(~0u, oob, 20))
		return -EBADMSG;
	if (t.version != MG_REC_VERSION || t.type < MG_REC_START ||
	    t.type > MG_REC_CLEAN || t.seq == 0)
		return -EBADMSG;
	if (data && t.dcrc != mg_crc32_le(~0u, data, page_size))
		return -EBADMSG;
	return 0;
}

/* Field checks that need the geometry. */
static int rec_sane(const struct mg_dev *d, const struct mg_rec_hdr *h)
{
	switch (h->type) {
	case MG_REC_START:
		return h->count <= d->slots - 1;
	case MG_REC_BACKUP:
	case MG_REC_PATCH:
	case MG_REC_CLEAN:
		return h->tblock >= d->p.pool_blocks &&
		       h->tblock < d->g.nblocks &&
		       mg_page_is_lower(h->tpage, d->g.pages_per_block) == 1;
	case MG_REC_ERASE:
		return h->tblock >= d->p.pool_blocks &&
		       h->tblock < d->g.nblocks;
	default:
		return 0;
	}
}

/* ------------------------------------------------------------------------ */
/* Small helpers                                                             */

static void set_readonly(struct mg_dev *d, const char *why)
{
	if (d->readonly)
		return;
	d->readonly = 1;
	mg_pr_err("device is now READ-ONLY: %s\n", why);
}

static void note_last(struct mg_dev *d, u8 type, u32 tblock, u32 tpage)
{
	d->last_type = type;
	d->last_tblock = tblock;
	d->last_tpage = tpage;
	d->backup_done = 0;
}

/*
 * More live patches than max_patches: writes are refused, erases still work
 * and drain the patches (MG_RO_PATCH_LIMIT). Only attach can get here: at
 * run time protect_partner() stops creating patches at max_patches.
 */
static int over_limit(const struct mg_dev *d)
{
	return d->npatches > d->max_patches;
}

/* A lower read that delivered correct data. */
static int read_ok(int err)
{
	return !err || err == -EUCLEAN;
}

/* EBADMSG beats EUCLEAN beats 0. */
static int worse(int a, int b)
{
	if (a == -EBADMSG || b == -EBADMSG)
		return -EBADMSG;
	if (a == -EUCLEAN || b == -EUCLEAN)
		return -EUCLEAN;
	return 0;
}

/* ------------------------------------------------------------------------ */
/* Patch table                                                               */

static struct mg_patch *patch_find(struct mg_dev *d, u32 blk, u32 page)
{
	u32 i;

	for (i = 0; i < d->npatches; i++)
		if (d->patches[i].blk == blk && d->patches[i].page == page)
			return &d->patches[i];
	return NULL;
}

static int block_has_patch(const struct mg_dev *d, u32 blk)
{
	u32 i;

	for (i = 0; i < d->npatches; i++)
		if (d->patches[i].blk == blk)
			return 1;
	return 0;
}

/*
 * The live patch of block @blk with the lowest page number >= @page, or
 * NULL: tells mg_read() how far it may read without looking again.
 */
static struct mg_patch *patch_next(struct mg_dev *d, u32 blk, u32 page)
{
	struct mg_patch *best = NULL;
	u32 i;

	for (i = 0; i < d->npatches; i++) {
		struct mg_patch *pt = &d->patches[i];

		if (pt->blk == blk && pt->page >= page &&
		    (!best || pt->page < best->page))
			best = pt;
	}
	return best;
}

/*
 * Add or replace a patch.
 *
 * The I/O path runs below a filesystem and must not allocate: memory reclaim
 * could write back through this very device. Patch buffers therefore come
 * from d->spare, which mg_attach() fills with max_patches buffers.
 * patch_del() gives a buffer back unless the reserve is full, so spare and
 * live buffers together never number fewer than max_patches. The I/O path
 * only creates a patch while npatches < max_patches (protect_partner()), so
 * it always finds a spare buffer. Only attach may hold more patches than
 * that; it passes @may_alloc.
 */
static int patch_set(struct mg_dev *d, u32 blk, u32 page, const u8 *data,
		     int may_alloc)
{
	struct mg_patch *pt = patch_find(d, blk, page);
	u8 *buf;

	if (pt) {
		if (pt->data != data)
			memcpy(pt->data, data, d->g.page_size);
		return 0;
	}
	if (d->npatches >= d->patch_cap)
		return -ENOSPC;
	if (d->nspare)
		buf = d->spare[--d->nspare];
	else
		buf = may_alloc ? mg_alloc(d->g.page_size) : NULL;
	if (!buf)
		return -ENOMEM;
	memcpy(buf, data, d->g.page_size);
	pt = &d->patches[d->npatches++];
	pt->blk = blk;
	pt->page = page;
	pt->data = buf;
	return 0;
}

static void patch_del(struct mg_dev *d, u32 idx)
{
	u8 *buf = d->patches[idx].data;

	if (d->nspare < d->max_patches)
		d->spare[d->nspare++] = buf;
	else
		mg_free(buf);
	d->patches[idx] = d->patches[--d->npatches];
	d->patches[d->npatches].data = NULL;
}

static void patch_drop_block(struct mg_dev *d, u32 blk)
{
	u32 i = 0;

	while (i < d->npatches) {
		if (d->patches[i].blk == blk)
			patch_del(d, i);
		else
			i++;
	}
}

static void patch_clear(struct mg_dev *d)
{
	while (d->npatches)
		patch_del(d, d->npatches - 1);
}

/* ------------------------------------------------------------------------ */
/* Lower-page cache                                                          */

static struct mg_cache_ent *cache_find(struct mg_dev *d, u32 blk, u32 page)
{
	u32 i;

	for (i = 0; i < d->ncache; i++) {
		struct mg_cache_ent *c = &d->cache[i];

		if (c->stamp && c->blk == blk && c->page == page)
			return c;
	}
	return NULL;
}

static void cache_put(struct mg_dev *d, u32 blk, u32 page, const u8 *data)
{
	struct mg_cache_ent *c, *victim = NULL;
	u32 i;

	if (!d->ncache)
		return;
	c = cache_find(d, blk, page);
	if (!c) {
		/* free entry, else the least recently written one */
		for (i = 0; i < d->ncache; i++) {
			c = &d->cache[i];
			if (!c->stamp) {
				victim = c;
				break;
			}
			if (!victim || c->stamp < victim->stamp)
				victim = c;
		}
		c = victim;
	}
	c->blk = blk;
	c->page = page;
	c->stamp = ++d->cache_clock;
	memcpy(c->data, data, d->g.page_size);
}

static void cache_drop(struct mg_dev *d, u32 blk, u32 page)
{
	struct mg_cache_ent *c = cache_find(d, blk, page);

	if (c)
		c->stamp = 0;
}

static void cache_drop_block(struct mg_dev *d, u32 blk)
{
	u32 i;

	for (i = 0; i < d->ncache; i++)
		if (d->cache[i].blk == blk)
			d->cache[i].stamp = 0;
}

/* ------------------------------------------------------------------------ */
/* Pool                                                                      */

static u32 pool_good(const struct mg_dev *d)
{
	return d->p.pool_blocks - d->nbad;
}

/*
 * Next good pool block after @from in circular order. Never returns @from
 * or the current head. @from == MG_NO_BLOCK starts at block 0 (inclusive).
 */
static u32 pool_next_good(const struct mg_dev *d, u32 from)
{
	const u32 n = d->p.pool_blocks;
	u32 i, b;

	for (i = 0; i < n; i++) {
		b = (from == MG_NO_BLOCK) ? i : (from + 1 + i) % n;
		if (!d->pool_bad[b] && b != d->head && b != from)
			return b;
	}
	return MG_NO_BLOCK;
}

/* A pool block failed to erase or program: mark it bad and stop using it. */
static void pool_retire(struct mg_dev *d, u32 blk)
{
	int err;

	if (d->pool_bad[blk])
		return;
	err = d->ops->block_markbad(d->ctx, blk);
	if (err)
		mg_pr_err_rl("pool block %u failed; marking it bad failed too (%d), retired for this session\n",
			     blk, err);
	else
		mg_pr_warn("pool block %u failed and was marked bad\n", blk);
	d->pool_bad[blk] = 1;
	d->nbad++;
	if (d->head == blk)
		d->head = MG_NO_BLOCK;
	if (pool_good(d) < 2)
		set_readonly(d, "fewer than 2 good pool blocks left");
}

/*
 * Data page of START, ERASE and CLEAN records: zeroes plus a descriptor whose
 * type field write_slot() fills in.
 */
static void meta_init(struct mg_dev *d)
{
	memset(d->meta, 0, d->g.page_size);
	if (d->g.page_size < MG_DESC_SIZE)
		return;
	memcpy(d->meta, MG_DESC_MAGIC, 8);
	put_le32(d->meta + 8, MG_DESC_VERSION);
	put_le32(d->meta + 12, d->p.pool_blocks);
	put_le32(d->meta + 16, d->g.pages_per_block);
	put_le32(d->meta + 20, d->g.page_size);
	put_le32(d->meta + 24, d->g.nblocks);
}

/* Refuse a pool written with a different layout (see mlcguard_core.h). */
static int check_desc(const struct mg_dev *d, u32 blk, const u8 *data)
{
	u32 pb, ppb, ps;

	if (d->g.page_size < MG_DESC_SIZE ||
	    memcmp(data, MG_DESC_MAGIC, 8) ||
	    get_le32(data + 8) != MG_DESC_VERSION)
		return 0;
	pb = get_le32(data + 12);
	ppb = get_le32(data + 16);
	ps = get_le32(data + 20);
	if (pb == d->p.pool_blocks && ppb == d->g.pages_per_block &&
	    ps == d->g.page_size)
		return 0;
	mg_pr_err("pool block %u was written with pool_blocks=%u, %u pages/block, %u-byte pages, but this attach uses %u, %u, %u; refusing (a different pool size moves every exposed block). Erase the pool blocks to re-format.\n",
		  blk, pb, ppb, ps, d->p.pool_blocks, d->g.pages_per_block,
		  d->g.page_size);
	return -EINVAL;
}

/* Program one record. Every attempt consumes a sequence number. */
static int write_slot(struct mg_dev *d, u32 blk, u32 slot, u8 type,
		      u32 tblock, u32 tpage, u32 count, const u8 *data)
{
	struct mg_rec_hdr h;

	if (d->seq == MG_U32_MAX) {
		set_readonly(d, "record sequence numbers exhausted");
		return -EROFS;
	}
	h.magic = MG_REC_MAGIC;
	h.version = MG_REC_VERSION;
	h.type = type;
	h.seq = ++d->seq;
	h.tblock = tblock;
	h.tpage = (u16)tpage;
	h.count = (u16)count;
	if (data == d->meta && d->g.page_size >= MG_DESC_SIZE)
		put_le32(d->meta + 28, type);
	h.dcrc = mg_crc32_le(~0u, data, d->g.page_size);
	h.hcrc = 0;
	mg_rec_encode(d->hdr, &h);
	return d->ops->write_page(d->ctx, blk, mg_slot_page(slot), data,
				  d->hdr, MG_REC_HDR_SIZE);
}

/* read_slot() results */
#define SLOT_BAD	0	/* torn, uncorrectable or bad CRC */
#define SLOT_VALID	1	/* a record: header and data check out */
#define SLOT_EMPTY	2	/* reads cleanly, but no record header (erased) */

/*
 * Read one slot. Returns SLOT_VALID (header in @h, data in @buf), SLOT_BAD,
 * SLOT_EMPTY, or a negative lower error other than -EBADMSG.
 */
static int read_slot(struct mg_dev *d, u32 blk, u32 slot, u8 *buf,
		     struct mg_rec_hdr *h)
{
	u8 oob[MG_REC_HDR_SIZE];
	int err;

	err = d->ops->read_page(d->ctx, blk, mg_slot_page(slot), buf, oob,
				MG_REC_HDR_SIZE);
	if (err == -EBADMSG) {
		mg_pr_debug("pool block %u slot %u: uncorrectable\n", blk, slot);
		return SLOT_BAD;
	}
	if (err == -EUCLEAN) {
		mg_pr_debug("pool block %u slot %u: high bitflip count\n",
			    blk, slot);
	} else if (err) {
		mg_pr_err_rl("pool block %u slot %u: read failed (%d)\n",
			     blk, slot, err);
		return err;
	}
	err = mg_rec_decode(oob, buf, d->g.page_size, h);
	if (!err)
		return SLOT_VALID;
	return err == -ENOENT ? SLOT_EMPTY : SLOT_BAD;
}

/*
 * Start a new head: erase the next good pool block, write START(count) and
 * one PATCH per live patch (patches of @skip_blk excluded), data from RAM.
 *
 * Invariant: the current head is never touched here, so a power cut at any
 * point leaves the old head as the newest complete block (or the new one,
 * once complete). Live patch data always lives in the head, which makes
 * erasing any other pool block safe.
 */
static int pool_advance(struct mg_dev *d, u32 skip_blk)
{
	const struct mg_patch *last = NULL;
	u32 from = d->head, n, i, slot, count = 0;
	int err;

	for (i = 0; i < d->npatches; i++)
		if (d->patches[i].blk != skip_blk)
			count++;

	for (;;) {
		if (d->readonly)
			return -EROFS;
		n = pool_next_good(d, from);
		if (n == MG_NO_BLOCK) {
			set_readonly(d, "no good pool block to advance into");
			return -EROFS;
		}

		err = d->ops->erase_block(d->ctx, n);
		if (!err) {
			d->st_pool_erases++;
			err = write_slot(d, n, 0, MG_REC_START, 0, 0, count,
					 d->meta);
		}
		for (i = 0, slot = 1; !err && i < d->npatches; i++) {
			const struct mg_patch *pt = &d->patches[i];

			if (pt->blk == skip_blk)
				continue;
			err = write_slot(d, n, slot++, MG_REC_PATCH, pt->blk,
					 pt->page, 0, pt->data);
			last = pt;
		}
		if (!err) {
			d->head = n;
			d->next_slot = 1 + count;
			if (last)
				note_last(d, MG_REC_PATCH, last->blk, last->page);
			else
				note_last(d, MG_REC_START, 0, 0);
			mg_pr_debug("pool head -> block %u (seq %u, %u patches)\n",
				    n, d->seq, count);
			return 0;
		}
		if (err != -EIO) {
			mg_pr_err_rl("pool block %u: advance failed (%d)\n",
				     n, err);
			return err;
		}
		/* erase or program failure: retire and try the next block */
		pool_retire(d, n);
		from = n;
		last = NULL;
	}
}

/*
 * Append one record to the head, starting a new head first if this one is
 * full. A new head always has room: it holds START and the live patches,
 * and attach and protect_partner() keep those at slots - 2 or fewer.
 */
static int pool_append(struct mg_dev *d, u8 type, u32 tblock, u32 tpage,
		       const u8 *data)
{
	u32 failed;
	int err;

	for (;;) {
		if (d->readonly)
			return -EROFS;
		if (d->head == MG_NO_BLOCK || d->next_slot >= d->slots) {
			err = pool_advance(d, MG_NO_BLOCK);
			if (err)
				return err;
		}
		if (d->next_slot >= d->slots) {
			/* cannot happen, see above */
			set_readonly(d, "live patches fill a whole pool block");
			return -EROFS;
		}
		err = write_slot(d, d->head, d->next_slot, type, tblock, tpage,
				 0, data);
		d->next_slot++;		/* a failed program burns the slot */
		if (!err) {
			note_last(d, type, tblock, tpage);
			return 0;
		}
		if (err != -EIO)
			return err;
		/*
		 * Program failure in the head. Move the live state to a fresh
		 * block first, only then retire the failing one, and retry.
		 * Each pass retires a block, so the loop terminates.
		 */
		failed = d->head;
		err = pool_advance(d, MG_NO_BLOCK);
		if (err)
			return err;
		pool_retire(d, failed);
	}
}

/* ------------------------------------------------------------------------ */
/* Forgetting a data block                                                   */

/*
 * Before data block @lb is erased, marked bad or found rewritten: make sure
 * that no later attach can resurrect a patch of @lb or promote a BACKUP of
 * @lb onto the block's next contents.
 *
 * Needed if @lb has a live patch, or if the newest record is a BACKUP of
 * @lb (it would be promoted after a power cut). Normally this writes an
 * ERASE record. Passthrough mode writes no ERASE records; it rewrites the
 * patch set without @lb into a new head instead (rare: patches only exist
 * after a power cut).
 */
static int persist_forget(struct mg_dev *d, u32 lb)
{
	int err;

	if (!block_has_patch(d, lb) &&
	    !(d->last_type == MG_REC_BACKUP && d->last_tblock == lb))
		return 0;
	if (d->p.passthrough)
		return pool_advance(d, lb);
	err = pool_append(d, MG_REC_ERASE, lb, 0, d->meta);
	if (!err)
		d->st_erase_records++;
	return err;
}

static void forget_ram(struct mg_dev *d, u32 lb)
{
	int was_over = over_limit(d);

	patch_drop_block(d, lb);
	cache_drop_block(d, lb);
	if (was_over && !over_limit(d))
		mg_pr_notice("%u live patch(es), max_patches %u: writes allowed again\n",
			     d->npatches, d->max_patches);
}

/* ------------------------------------------------------------------------ */
/* Attach                                                                    */

/*
 * Replay pool block @blk into the patch table. START resets the set, PATCH
 * adds or replaces, ERASE drops the patches of tblock, BACKUP is remembered
 * (its data copied to @bk), CLEAN only becomes the newest record.
 *
 * A slot without a valid record (ECC failure, bad CRC, torn, erased-looking)
 * is skipped, not taken as the end of the block: a damaged record loses
 * only its own information. A damaged START or record must not hide the
 * ERASE records behind it, or an old patch would come back on an erased
 * block. Replay stops at a valid record that this protocol cannot have
 * written there: seq not increasing, a field out of range, a START after
 * slot 0 or another record in slot 0, or a non-PATCH among the @count
 * records announced by START.
 *
 * Returns 1 if the block is complete, 0 if not, <0 on a lower I/O error or
 * allocation failure. Complete means that the advance which filled the
 * block finished: START and all @count PATCH records after it are valid, or
 * a valid record follows them, which only an append after a finished
 * advance can write (any record past slot @count; without a valid START, a
 * record other than PATCH, because an appended PATCH looks like a copy).
 * d->last_* describe the block's newest valid record afterwards.
 */
static int scan_block(struct mg_dev *d, u32 blk, u8 *bk, u32 *maxseq)
{
	struct mg_rec_hdr h;
	u32 slot, count = 0, copies = 0, prev = 0;
	int r, start = 0, appended = 0;

	patch_clear(d);
	note_last(d, 0, 0, 0);
	for (slot = 0; slot < d->slots; slot++) {
		r = read_slot(d, blk, slot, d->bounce, &h);
		if (r < 0)
			return r;
		if (r != SLOT_VALID)
			continue;
		if (!rec_sane(d, &h) || h.seq <= prev ||
		    (h.type == MG_REC_START) != !slot)
			break;
		if (h.type == MG_REC_START) {
			start = 1;
			count = h.count;
		} else if (start && slot <= count) {
			if (h.type != MG_REC_PATCH)
				break;
			copies++;
		} else if (start || h.type != MG_REC_PATCH) {
			appended = 1;
		}
		prev = h.seq;
		if (h.seq > *maxseq)
			*maxseq = h.seq;

		switch (h.type) {
		case MG_REC_PATCH:
			r = patch_set(d, h.tblock, h.tpage, d->bounce, 1);
			if (r)
				return r;
			break;
		case MG_REC_ERASE:
			patch_drop_block(d, h.tblock);
			break;
		case MG_REC_BACKUP:
			memcpy(bk, d->bounce, d->g.page_size);
			break;
		default:
			break;
		}
		note_last(d, h.type, h.tblock, h.tpage);
	}
	return (start && copies == count) || appended;
}

/*
 * Slot 0 of pool block @blk holds no valid record. Find the first valid
 * record behind it, so that a damaged START does not hide the block: skip
 * unreadable slots, stop at an erased-looking one (an unused block costs
 * one extra read). Returns 1 with the header in @h, 0 if there is none, or
 * a negative lower error.
 */
static int probe_block(struct mg_dev *d, u32 blk, struct mg_rec_hdr *h)
{
	u32 slot;
	int r;

	for (slot = 1; slot < d->slots; slot++) {
		r = read_slot(d, blk, slot, d->bounce, h);
		if (r < 0)
			return r;
		if (r == SLOT_EMPTY)
			return 0;
		if (r == SLOT_VALID)
			return rec_sane(d, h) && h->type != MG_REC_START;
	}
	return 0;
}

static int all_ff(const u8 *p, u32 len)
{
	while (len--)
		if (*p++ != 0xFF)
			return 0;
	return 1;
}

/*
 * Drop patches that are provably stale. The patch of lower page q is
 * dropped if
 *  - q reads correctly (0 or -EUCLEAN) with data that is not all-0xFF and
 *    differs from the patch: the block was erased and rewritten after the
 *    patch was recorded. A non-0xFF clean read is a decoded ECC codeword,
 *    and an interrupted or failed upper program cannot turn a lower page
 *    into a different valid codeword; or
 *  - q and its upper partner n both read correctly as all-0xFF: the block
 *    was erased since. An all-0xFF read of q alone proves nothing: a lower
 *    page wrecked by n's program can pass the NAND core's erased-page check
 *    as a clean 0xFF page. But a patch is only needed if a program of n was
 *    started, and that leaves n not reading erased. A program cut so early
 *    that n still reads erased has only added charge to q's cells, which
 *    flips bits from 1 to 0: q then reads with errors or as its old data,
 *    never as erased.
 * This check depends on the flash only, so it also catches stale patches
 * whose ERASE record was lost to pool damage. Unreadable pages, pages equal
 * to the patch and erased-looking q with a programmed or unreadable n keep
 * their patch.
 */
static void validate_patches(struct mg_dev *d)
{
	const u32 ps = d->g.page_size;
	const char *why;
	u32 i = 0;
	int r;

	while (i < d->npatches) {
		struct mg_patch *pt = &d->patches[i];

		why = NULL;
		r = d->ops->read_page(d->ctx, pt->blk, pt->page, d->bounce,
				      NULL, 0);
		if (read_ok(r) && !all_ff(d->bounce, ps)) {
			if (memcmp(d->bounce, pt->data, ps))
				why = "page reads cleanly with other data";
		} else if (read_ok(r)) {
			r = d->ops->read_page(d->ctx, pt->blk,
					      upper_partner(pt->page, d->g.pages_per_block),
					      d->bounce, NULL, 0);
			if (read_ok(r) && all_ff(d->bounce, ps))
				why = "page and its upper partner read erased";
		}
		if (why) {
			mg_pr_notice("patch for block %u page %u is stale (%s); dropped\n",
				     pt->blk, pt->page, why);
			patch_del(d, i);
			continue;
		}
		if (!read_ok(r) && r != -EBADMSG)
			mg_pr_warn("patch for block %u page %u not verified (read error %d); kept\n",
				   pt->blk, pt->page, r);
		i++;
	}
}

/*
 * Attach step 1: find the bad pool blocks and the candidates for the pool
 * head. @cand[b] becomes the seq of the first record of pool block b (its
 * START, or the first readable record if START is damaged), 0 if the block
 * holds none: all records of a block are newer than those of the block
 * before it, so the first one ranks the block. @unreadable counts blocks
 * with a damaged slot 0 and no record.
 *
 * Any read error other than ECC aborts the attach: concluding "no START
 * here" from a transient error could pick an old head with stale patches, or
 * re-format the pool.
 */
static int pool_survey(struct mg_dev *d, u32 *cand, u32 *unreadable)
{
	struct mg_rec_hdr h;
	u32 b;
	int r, slot0;

	for (b = 0; b < d->p.pool_blocks; b++) {
		r = d->ops->block_isbad(d->ctx, b);
		if (r < 0) {
			mg_pr_err("pool block %u: bad-block check failed (%d)\n",
				  b, r);
			return r;
		}
		if (r) {
			d->pool_bad[b] = 1;
			d->nbad++;
			continue;
		}
		slot0 = read_slot(d, b, 0, d->bounce, &h);
		if (slot0 < 0)
			return slot0;
		if (slot0 == SLOT_VALID) {
			if (h.type != MG_REC_START || !rec_sane(d, &h))
				continue;
			r = check_desc(d, b, d->bounce);
			if (r)
				return r;
		} else {
			r = probe_block(d, b, &h);
			if (r < 0)
				return r;
			if (!r) {
				if (slot0 == SLOT_BAD)
					(*unreadable)++;
				continue;
			}
			mg_pr_notice("pool block %u: START unreadable, records follow (first seq %u)\n",
				     b, h.seq);
		}
		cand[b] = h.seq;
	}
	return 0;
}

/*
 * Attach steps 2 and 3: replay the newest complete pool block. The head is
 * the candidate with the highest seq. If the advance that filled it did not
 * finish (see scan_block()), the power was cut during that advance: the
 * block only holds copies, and the next-highest candidate still holds the
 * complete state.
 *
 * On success *@src is the replayed block (MG_NO_BLOCK: the pool is empty),
 * the patch table and d->last_* describe it, @bk holds the data of its last
 * BACKUP record and *@maxseq is the highest seq seen.
 */
static int pool_replay(struct mg_dev *d, u32 *cand, u8 *bk, u32 *src,
		       u32 *maxseq)
{
	const u32 nb = d->p.pool_blocks;
	u32 b, best, newest_incomplete = MG_NO_BLOCK;
	int r;

	*src = MG_NO_BLOCK;
	for (;;) {
		best = MG_NO_BLOCK;
		for (b = 0; b < nb; b++)
			if (cand[b] && (best == MG_NO_BLOCK || cand[b] > cand[best]))
				best = b;
		if (best == MG_NO_BLOCK)
			break;
		for (b = 0; b < nb; b++)
			if (b != best && cand[b] == cand[best])
				mg_pr_warn("pool blocks %u and %u share START seq %u\n",
					   best, b, cand[b]);

		r = scan_block(d, best, bk, maxseq);
		if (r < 0)
			return r;
		if (r) {
			*src = best;
			return 0;
		}
		mg_pr_notice("pool block %u (START seq %u) is incomplete (power cut during pool advance); using the previous block\n",
			     best, cand[best]);
		if (newest_incomplete == MG_NO_BLOCK)
			newest_incomplete = best;
		cand[best] = 0;
	}

	if (newest_incomplete != MG_NO_BLOCK) {
		/* Not produced by this protocol; salvage what is readable. */
		mg_pr_err("no complete pool block; keeping the readable patches of block %u\n",
			  newest_incomplete);
		r = scan_block(d, newest_incomplete, bk, maxseq);
		if (r < 0)
			return r;
		*src = newest_incomplete;
		if (d->last_type == MG_REC_BACKUP)	/* cannot happen */
			note_last(d, 0, 0, 0);
	}
	return 0;
}

static int attach_recover(struct mg_dev *d)
{
	const u32 nb = d->p.pool_blocks;
	u32 *cand;
	u8 *bk;
	u32 i, src, maxseq = 0, unreadable = 0;
	int err = -ENOMEM;

	cand = mg_zalloc(nb * sizeof(*cand));
	bk = mg_alloc(d->g.page_size);
	if (!cand || !bk)
		goto out;

	err = pool_survey(d, cand, &unreadable);
	if (err)
		goto out;
	for (i = 0; i < nb; i++)
		if (cand[i] > maxseq)
			maxseq = cand[i];
	err = pool_replay(d, cand, bk, &src, &maxseq);
	if (err)
		goto out;

	if (src == MG_NO_BLOCK) {
		if (unreadable)
			mg_pr_warn("no valid record in lower blocks 0-%u, %u of them unreadable: formatting a new backup pool (expected only on first use)\n",
				   nb - 1, unreadable);
		else
			mg_pr_notice("no backup pool in lower blocks 0-%u: formatting a new one (first use)\n",
				     nb - 1);
		patch_clear(d);
		note_last(d, 0, 0, 0);
	} else if (d->last_type == MG_REC_BACKUP) {
		/*
		 * 4. The newest record is a BACKUP: the power may have been
		 * cut while its upper partner was programmed. Promote it
		 * unconditionally; a lower page that still reads may be weak.
		 * (After a clean shutdown the newest record is a CLEAN.)
		 */
		err = patch_set(d, d->last_tblock, d->last_tpage, bk, 1);
		if (err)
			goto out;
		d->st_patches_created++;
		mg_pr_notice("unclean shutdown: the newest backup (block %u page %u) is now a live patch\n",
			     d->last_tblock, d->last_tpage);
	}
	d->seq = maxseq;
	d->head = src;

	validate_patches(d);
	for (i = 0; i < d->npatches; i++)
		mg_pr_info("live patch: lower block %u page %u (exposed block %u)\n",
			   d->patches[i].blk, d->patches[i].page,
			   d->patches[i].blk - nb);

	/*
	 * More than max_patches live patches: refuse writes, but keep
	 * erases, which drain the patches (MG_RO_PATCH_LIMIT). The device is
	 * hard read-only if no pool block can hold START, the patches and
	 * one more record.
	 */
	if (d->npatches > d->slots - 2)
		set_readonly(d, "more live patches than a pool block can hold");
	else if (over_limit(d))
		mg_pr_warn("%u live patches, more than max_patches %u: writes are refused until erases drain them\n",
			   d->npatches, d->max_patches);
	if (pool_good(d) < 2)
		set_readonly(d, "fewer than 2 good pool blocks");

	/*
	 * 5. Never resume writing inside a block: always start a new head.
	 * The slot after the newest record may be half-programmed.
	 */
	if (!d->readonly) {
		err = pool_advance(d, MG_NO_BLOCK);
		if (err) {
			mg_pr_err("attach-time pool advance failed (%d)\n", err);
			set_readonly(d, "cannot write the backup pool");
		}
	}
	err = 0;
out:
	mg_free(bk);
	mg_free(cand);
	return err;
}

void mg_detach(struct mg_dev *d)
{
	u32 i;

	if (!d)
		return;
	if (d->patches) {
		for (i = 0; i < d->npatches; i++)
			mg_free(d->patches[i].data);
		mg_free(d->patches);
	}
	if (d->spare) {
		for (i = 0; i < d->nspare; i++)
			mg_free(d->spare[i]);
		mg_free(d->spare);
	}
	if (d->cache) {
		for (i = 0; i < d->ncache; i++)
			mg_free(d->cache[i].data);
		mg_free(d->cache);
	}
	mg_free(d->pool_bad);
	mg_free(d->bounce);
	mg_free(d->meta);
	mg_free(d);
}

int mg_attach(struct mg_dev **out, const struct mg_geometry *g,
	      const struct mg_params *p, const struct mg_lower_ops *ops,
	      void *ctx)
{
	struct mg_dev *d;
	u32 i, slots;
	int err;

	if (!out)
		return -EINVAL;
	*out = NULL;
	if (!g || !p || !ops || !ops->read_page || !ops->write_page ||
	    !ops->erase_block || !ops->block_isbad || !ops->block_markbad)
		return -EINVAL;
	if (!ppb_valid(g->pages_per_block)) {
		mg_pr_err("pages per block must be even and in [8, %u], got %u\n",
			  MG_MAX_PPB, g->pages_per_block);
		return -EINVAL;
	}
	if (!g->page_size ||
	    (u64)g->page_size * g->pages_per_block > MG_U32_MAX) {
		mg_pr_err("invalid page size %u\n", g->page_size);
		return -EINVAL;
	}
	if (g->oob_avail < MG_REC_HDR_SIZE) {
		mg_pr_err("need %u free OOB bytes per page, device has %u\n",
			  MG_REC_HDR_SIZE, g->oob_avail);
		return -EINVAL;
	}
	if (p->pool_blocks < 2 || g->nblocks <= p->pool_blocks) {
		mg_pr_err("need at least 2 pool blocks and 1 exposed block (pool_blocks %u, device %u blocks)\n",
			  p->pool_blocks, g->nblocks);
		return -EINVAL;
	}

	slots = mg_pool_slots(g->pages_per_block);
	d = mg_zalloc(sizeof(*d));
	if (!d)
		return -ENOMEM;
	d->g = *g;
	d->p = *p;
	d->ops = ops;
	d->ctx = ctx;
	d->slots = slots;
	d->exposed = g->nblocks - p->pool_blocks;
	d->exposed_bytes = (u64)d->exposed *
			   ((u64)g->pages_per_block * g->page_size);
	d->head = MG_NO_BLOCK;
	d->max_patches = p->max_patches;
	if (d->max_patches > slots - 2) {
		mg_pr_notice("max_patches %u reduced to %u: a pool block has %u record slots\n",
			     p->max_patches, slots - 2, slots);
		d->max_patches = slots - 2;
	}
	d->patch_cap = slots;	/* the most one pool block can describe */
	d->ncache = p->cache_pages;

	err = -ENOMEM;
	d->pool_bad = mg_zalloc(p->pool_blocks);
	d->patches = mg_zalloc(d->patch_cap * sizeof(*d->patches));
	d->bounce = mg_alloc(g->page_size);
	d->meta = mg_alloc(g->page_size);
	if (!d->pool_bad || !d->patches || !d->bounce || !d->meta)
		goto fail;
	if (d->max_patches) {
		d->spare = mg_zalloc(d->max_patches * sizeof(*d->spare));
		if (!d->spare)
			goto fail;
		while (d->nspare < d->max_patches) {
			d->spare[d->nspare] = mg_alloc(g->page_size);
			if (!d->spare[d->nspare])
				goto fail;
			d->nspare++;
		}
	}
	if (d->ncache) {
		d->cache = mg_zalloc(d->ncache * sizeof(*d->cache));
		if (!d->cache)
			goto fail;
		for (i = 0; i < d->ncache; i++) {
			d->cache[i].data = mg_alloc(g->page_size);
			if (!d->cache[i].data)
				goto fail;
		}
	}
	meta_init(d);

	err = attach_recover(d);
	if (err)
		goto fail;

	mg_pr_info("attached: pool %u blocks (%u bad), %u blocks exposed, head %u, seq %u, %u live patch(es)%s%s\n",
		   p->pool_blocks, d->nbad, d->exposed, d->head, d->seq,
		   d->npatches, p->passthrough ? ", PASSTHROUGH" : "",
		   d->readonly ? ", READ-ONLY" : "");
	*out = d;
	return 0;

fail:
	mg_detach(d);
	return err;
}

/* ------------------------------------------------------------------------ */
/* I/O                                                                       */

u32 mg_exposed_blocks(const struct mg_dev *d)
{
	return d ? d->exposed : 0;
}

static int range_valid(const struct mg_dev *d, u64 off, u32 len)
{
	return off <= d->exposed_bytes && len <= d->exposed_bytes - off;
}

/* Split an exposed byte offset into block, page and offset inside the page. */
static u32 locate(const struct mg_dev *d, u64 off, u32 *page, u32 *in)
{
	u64 gpage = mg_div_u64_rem(off, d->g.page_size, in);

	return (u32)mg_div_u64_rem(gpage, d->g.pages_per_block, page);
}

/*
 * Read @npages whole pages of lower block @lb: in one request if the lower
 * device offers that, else page by page. Returns 0, -EUCLEAN or -EBADMSG for
 * the range (the buffer is filled in all three cases), or the error that
 * stopped the read.
 */
static int read_run(struct mg_dev *d, u32 lb, u32 page, u32 npages, u8 *buf)
{
	int ret = 0, err;

	if (npages > 1 && d->ops->read_pages)
		return d->ops->read_pages(d->ctx, lb, page, npages, buf);

	for (; npages; npages--, page++, buf += d->g.page_size) {
		err = d->ops->read_page(d->ctx, lb, page, buf, NULL, 0);
		if (!read_ok(err) && err != -EBADMSG)
			return err;
		ret = worse(ret, err);
	}
	return ret;
}

int mg_read(struct mg_dev *d, u64 off, u32 len, u8 *buf)
{
	u32 ps, ppb, in, blk, page, lb, chunk, npages;
	struct mg_patch *pt;
	int ret = 0, err;

	if (!d)
		return -EINVAL;
	if (!len)
		return 0;
	if (!buf || !range_valid(d, off, len))
		return -EINVAL;

	ps = d->g.page_size;
	ppb = d->g.pages_per_block;
	blk = locate(d, off, &page, &in);

	while (len) {
		lb = d->p.pool_blocks + blk;
		npages = 1;
		chunk = ps - in;
		if (chunk > len)
			chunk = len;

		pt = d->npatches ? patch_next(d, lb, page) : NULL;
		if (pt && pt->page == page) {
			/* -EUCLEAN makes UBI scrub (copy, then erase) the block */
			memcpy(buf, pt->data + in, chunk);
			d->st_patch_reads++;
			err = -EUCLEAN;
		} else if (chunk < ps) {
			err = d->ops->read_page(d->ctx, lb, page, d->bounce,
						NULL, 0);
			memcpy(buf, d->bounce + in, chunk);
		} else {
			/* whole pages up to the next patch or the block end */
			npages = (pt ? pt->page : ppb) - page;
			if (npages > len / ps)
				npages = len / ps;
			chunk = npages * ps;
			err = read_run(d, lb, page, npages, buf);
		}
		if (!read_ok(err) && err != -EBADMSG)
			return err;
		ret = worse(ret, err);

		buf += chunk;
		len -= chunk;
		in = 0;
		page += npages;
		if (page == ppb) {
			page = 0;
			blk++;
		}
	}
	return ret;
}

/*
 * The upper page program failed (a program error, not a power cut). That can
 * disturb the paired lower page just like an interrupted program, so serve
 * the lower page from the backup just written until the block is erased.
 */
static void protect_partner(struct mg_dev *d, u32 lb, u32 q, const u8 *src)
{
	int err;

	if (d->npatches >= d->max_patches) {
		mg_pr_err_rl("block %u: upper page program failed, but max_patches is reached; lower page %u is unprotected\n",
			     lb, q);
		return;
	}
	err = patch_set(d, lb, q, src, 0);
	if (err) {
		mg_pr_err_rl("block %u: cannot create patch for lower page %u (%d)\n",
			     lb, q, err);
		return;
	}
	d->st_patches_created++;
	mg_pr_warn_rl("block %u: upper page program failed; lower page %u now served from its backup\n",
		      lb, q);
	err = pool_append(d, MG_REC_PATCH, lb, q, patch_find(d, lb, q)->data);
	if (err)
		mg_pr_err_rl("block %u page %u: cannot persist patch (%d)\n",
			     lb, q, err);
}

/*
 * Program lower page @page. Its content is needed again as the backup source
 * when the upper partner is programmed. If that happens later in the same
 * write request (within the next @after pages), the request buffer serves
 * (see write_upper()); otherwise keep a copy in the cache.
 */
static int write_lower(struct mg_dev *d, u32 lb, u32 page, const u8 *data,
		       u32 after)
{
	int err;

	err = d->ops->write_page(d->ctx, lb, page, data, NULL, 0);
	if (err) {
		cache_drop(d, lb, page);
		return err;
	}
	if (d->p.passthrough)
		return 0;	/* no backups, so no backup source either */
	if (upper_partner(page, d->g.pages_per_block) - page <= after)
		cache_drop(d, lb, page);
	else
		cache_put(d, lb, page, data);
	return 0;
}

/*
 * Program upper page @page: append a BACKUP of its lower partner q first.
 * The copy of q comes from, in this order:
 *  - the live patch of q, because the flash content may be damaged;
 *  - the request buffer, if q was programmed earlier in this request, i.e.
 *    it is one of the @before pages in front of @data;
 *  - the cache of recently written lower pages;
 *  - the flash.
 */
static int write_upper(struct mg_dev *d, u32 lb, u32 page, const u8 *data,
		       u32 before)
{
	const u32 q = (u32)mg_partner_lower(page, d->g.pages_per_block);
	struct mg_patch *pt = patch_find(d, lb, q);
	struct mg_cache_ent *c = NULL;
	const u8 *src = NULL;
	int err;

	if (pt) {
		src = pt->data;
	} else if (page - q <= before) {
		src = data - (size_t)(page - q) * d->g.page_size;
	} else {
		c = cache_find(d, lb, q);
		if (c) {
			src = c->data;
		} else {
			d->st_backup_reads++;
			err = d->ops->read_page(d->ctx, lb, q, d->bounce,
						NULL, 0);
			if (read_ok(err))
				src = d->bounce;
			else if (err == -EBADMSG)
				mg_pr_warn_rl("block %u: lower page %u is uncorrectable before upper page %u is programmed; no backup\n",
					      lb, q, page);
			else
				return err;
		}
	}
	if (src) {
		err = pool_append(d, MG_REC_BACKUP, lb, q, src);
		if (err)
			return err;
		d->st_backups++;
	}

	err = d->ops->write_page(d->ctx, lb, page, data, NULL, 0);
	if (!err && src)
		d->backup_done = 1;	/* mg_sync() may close this BACKUP */
	if (err && src && !pt)
		protect_partner(d, lb, q, src);
	if (c)
		c->stamp = 0;	/* a lower page has exactly one upper partner */
	return err;
}

/*
 * Program one page. @before and @after count the pages of the same block
 * that the current request programs directly before and after this one.
 */
static int write_one(struct mg_dev *d, u32 lb, u32 page, const u8 *data,
		     u32 before, u32 after)
{
	int err;

	if (d->readonly)
		return -EROFS;

	/*
	 * A live patch on a page that is being programmed: the block was
	 * erased without us (only possible after tampering or a lost pool
	 * head). The patch would hide the new data; forget the block first.
	 */
	if (d->npatches && patch_find(d, lb, page)) {
		mg_pr_warn_rl("block %u page %u written while it has a live patch; dropping the block's patches\n",
			      lb, page);
		err = persist_forget(d, lb);
		if (err)
			return err;
		forget_ram(d, lb);
	}

	if (mg_page_is_lower(page, d->g.pages_per_block) == 1)
		return write_lower(d, lb, page, data, after);
	if (d->p.passthrough)
		return d->ops->write_page(d->ctx, lb, page, data, NULL, 0);
	return write_upper(d, lb, page, data, before);
}

int mg_write_ex(struct mg_dev *d, u64 off, u32 len, const u8 *buf,
		u32 *written)
{
	u32 ps, ppb, in, blk, page, first, after, done = 0;
	int err = 0;

	if (written)
		*written = 0;
	if (!d)
		return -EINVAL;
	if (!len)
		return 0;
	ps = d->g.page_size;
	ppb = d->g.pages_per_block;
	if (!buf || !range_valid(d, off, len))
		return -EINVAL;
	blk = locate(d, off, &page, &in);
	if (in || len % ps)
		return -EINVAL;
	if (d->readonly || over_limit(d))
		return -EROFS;

	first = page;	/* first page of this request in the current block */
	while (done < len) {
		after = (len - done) / ps - 1;
		if (after > ppb - 1 - page)
			after = ppb - 1 - page;
		err = write_one(d, d->p.pool_blocks + blk, page, buf + done,
				page - first, after);
		if (err)
			break;
		done += ps;
		if (++page == ppb) {
			page = 0;
			first = 0;
			blk++;
		}
	}
	if (written)
		*written = done;
	return err;
}

int mg_write(struct mg_dev *d, u64 off, u32 len, const u8 *buf)
{
	return mg_write_ex(d, off, len, buf, NULL);
}

int mg_erase(struct mg_dev *d, u32 block)
{
	u32 lb;
	int err;

	if (!d || block >= d->exposed)
		return -EINVAL;
	if (d->readonly)
		return -EROFS;	/* hard only: erases drain MG_RO_PATCH_LIMIT */
	lb = d->p.pool_blocks + block;

	/*
	 * ERASE record first: a stale backup must never be promoted onto
	 * the block's next contents.
	 */
	err = persist_forget(d, lb);
	if (err)
		return err;
	err = d->ops->erase_block(d->ctx, lb);
	/*
	 * The record is on flash, so drop the RAM state even if the erase
	 * failed: the block's contents are dead to the caller either way.
	 */
	forget_ram(d, lb);
	return err;
}

int mg_isbad(struct mg_dev *d, u32 block)
{
	if (!d || block >= d->exposed)
		return -EINVAL;
	return d->ops->block_isbad(d->ctx, d->p.pool_blocks + block);
}

int mg_markbad(struct mg_dev *d, u32 block)
{
	u32 lb;
	int err;

	if (!d || block >= d->exposed)
		return -EINVAL;
	if (d->readonly)
		return -EROFS;
	lb = d->p.pool_blocks + block;
	/*
	 * A bad block is never erased: retire its patches now, or they
	 * would occupy patch slots forever.
	 */
	err = persist_forget(d, lb);
	if (err)
		return err;
	forget_ram(d, lb);
	return d->ops->block_markbad(d->ctx, lb);
}

int mg_sync(struct mg_dev *d)
{
	if (!d)
		return -EINVAL;
	/*
	 * Only the newest record can be promoted, and only a BACKUP whose
	 * program returned success can be closed: a failed one stays open, so
	 * the next attach protects its lower page. After CLEAN the newest
	 * record is no BACKUP, so repeated syncs write nothing.
	 */
	if (d->last_type != MG_REC_BACKUP || !d->backup_done)
		return 0;
	if (d->readonly)
		return -EROFS;
	return pool_append(d, MG_REC_CLEAN, d->last_tblock, d->last_tpage,
			   d->meta);
}

void mg_get_stats(const struct mg_dev *d, struct mg_stats *s)
{
	memset(s, 0, sizeof(*s));
	if (!d)
		return;
	s->seq = d->seq;
	s->backups = d->st_backups;
	s->patches_created = d->st_patches_created;
	s->patch_reads = d->st_patch_reads;
	s->erase_records = d->st_erase_records;
	s->pool_erases = d->st_pool_erases;
	s->backup_reads = d->st_backup_reads;
	s->patches_live = d->npatches;
	s->pool_head = d->head;
	s->pool_bad = d->nbad;
	s->readonly = d->readonly ? MG_RO_HARD :
		      over_limit(d) ? MG_RO_PATCH_LIMIT : 0;
}
