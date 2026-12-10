// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * selftest_core.c - smoke and power-cut test of the mlcguard core against a
 * small RAM model of MLC NAND. Not the full simulator (that lives in
 * ctnand/test/sim/); this only guards the core's own invariants:
 *
 *   - pool blocks are programmed in lower pages only, every block in
 *     ascending page order, nothing is programmed twice without an erase;
 *   - after a power cut at any program/erase (a torn upper page destroys its
 *     lower partner), every acknowledged page reads back correctly
 *     (0 or -EUCLEAN, never -EBADMSG or wrong data) after re-attach;
 *   - a block erased through the core never serves a patch again;
 *   - scrubbing every block that reported -EUCLEAN leaves no live patch;
 *   - with mg_sync() called at random, the same holds (CLEAN records);
 *   - with damage to an older record of the pool block a cut hits (outside
 *     the design's fault model), pages may be lost (-EBADMSG), but nothing
 *     is ever read back with 0/-EUCLEAN and wrong content;
 *   - a damaged START or ERASE record never resurrects a patch on an erased
 *     block;
 *   - clean reboots with mg_sync() do not accumulate patches, and the
 *     patch-limit state (MG_RO_PATCH_LIMIT) refuses writes, allows erases
 *     and clears once erases have drained the patches.
 *
 *   gcc -std=gnu11 -O2 -Wall -Wextra -Werror -DMG_USERSPACE \
 *       selftest_core.c -o selftest_core && ./selftest_core [iterations] [seed]
 *
 * The core is #included so that its log output can be redirected.
 */
#include <stdarg.h>

static int verbose;
static void tlog(const char *lvl, const char *fmt, ...)
	__attribute__((format(printf, 2, 3)));
#define MG_LOG(lvl, fmt, ...) tlog(lvl, fmt, ##__VA_ARGS__)

#include "mlcguard_core.c"

static void tlog(const char *lvl, const char *fmt, ...)
{
	va_list ap;

	if (!verbose)
		return;
	fprintf(stderr, "  [%s] ", lvl);
	va_start(ap, fmt);
	vfprintf(stderr, fmt, ap);
	va_end(ap);
}

#define FAIL(...)							\
	do {								\
		fprintf(stderr, "FAIL %s:%d: ", __FILE__, __LINE__);	\
		fprintf(stderr, __VA_ARGS__);				\
		fputc('\n', stderr);					\
		exit(1);						\
	} while (0)

/* ---- PRNG ---- */
static u64 rng_state = 0x9E3779B97F4A7C15ull;
static u64 rnd(void)
{
	rng_state ^= rng_state << 13;
	rng_state ^= rng_state >> 7;
	rng_state ^= rng_state << 17;
	return rng_state;
}
static u32 rnd_below(u32 n) { return (u32)(rnd() % n); }
static int chance(u32 percent) { return rnd_below(100) < percent; }

/* ---- RAM NAND model ---- */
/* PG_FFLIKE: wrecked so badly that it passes the erased-page check: clean 0xFF */
enum { PG_ERASED, PG_OK, PG_WEAK, PG_BAD, PG_FFLIKE };
#define OOBSZ 32

struct npage { u8 st; u8 oob[OOBSZ]; u8 *data; };

static struct {
	u32 nblocks, ppb, ps, pool_blocks;
	struct npage *pg;
	int *last_prog;
	u8 *bad, *dirty;
	long countdown;		/* program/erase ops until the power cut; <0 never */
	int power_off;
	u32 pool_fail_pct;	/* injected program failures in pool blocks, % */
	u32 pool_fail_budget;	/* at most this many injected failures */
	u32 fflike_pct;		/* torn partner reads as clean 0xFF, % */
	u32 pool_damage_pct;	/* a cut in a pool block also damages an older record, % */
	u64 progs, erases, cuts, pool_damaged;
} nd;

static struct npage *P(u32 b, u32 p) { return &nd.pg[(size_t)b * nd.ppb + p]; }

static void nand_init(u32 nblocks, u32 ppb, u32 ps, u32 pool_blocks)
{
	u32 i;

	nd.nblocks = nblocks;
	nd.ppb = ppb;
	nd.ps = ps;
	nd.pool_blocks = pool_blocks;
	nd.pg = calloc((size_t)nblocks * ppb, sizeof(*nd.pg));
	nd.last_prog = calloc(nblocks, sizeof(int));
	nd.bad = calloc(nblocks, 1);
	nd.dirty = calloc(nblocks, 1);
	for (i = 0; i < nblocks * ppb; i++)
		nd.pg[i].data = malloc(ps);
	for (i = 0; i < nblocks; i++)
		nd.last_prog[i] = -1;
	nd.countdown = -1;
	nd.fflike_pct = 15;
}

static void nand_free(void)
{
	u32 i;

	for (i = 0; i < nd.nblocks * nd.ppb; i++)
		free(nd.pg[i].data);
	free(nd.pg);
	free(nd.last_prog);
	free(nd.bad);
	free(nd.dirty);
	memset(&nd, 0, sizeof(nd));
}

static int nd_read(void *ctx, u32 blk, u32 page, u8 *data, u8 *oob, u32 ooblen)
{
	struct npage *p;
	u32 i;

	(void)ctx;
	if (nd.power_off)
		return -EIO;
	if (blk >= nd.nblocks || page >= nd.ppb || ooblen > OOBSZ)
		FAIL("read out of range: blk %u page %u ooblen %u", blk, page, ooblen);
	p = P(blk, page);
	switch (p->st) {
	case PG_ERASED:
	case PG_FFLIKE:
		if (data)
			memset(data, 0xFF, nd.ps);
		if (oob)
			memset(oob, 0xFF, ooblen);
		return 0;
	case PG_OK:
	case PG_WEAK:
		if (data)
			memcpy(data, p->data, nd.ps);
		if (oob)
			memcpy(oob, p->oob, ooblen);
		return p->st == PG_WEAK ? -EUCLEAN : 0;
	default:
		if (data)
			for (i = 0; i < nd.ps; i++)
				data[i] = (u8)rnd();
		if (oob)
			for (i = 0; i < ooblen; i++)
				oob[i] = (u8)rnd();
		return -EBADMSG;
	}
}

/* Power cut during a program: the page may or may not have made it; a torn
 * upper page destroys (or weakens) its lower partner. */
static void tear_program(u32 blk, u32 page)
{
	struct npage *p = P(blk, page);
	int q = mg_partner_lower(page, nd.ppb);

	if (chance(50))
		p->st = PG_BAD;
	if (q >= 0) {
		struct npage *l = P(blk, (u32)q);

		if (chance(nd.fflike_pct))
			l->st = PG_FFLIKE;
		else if (chance(70))
			l->st = PG_BAD;
		else if (l->st == PG_OK)
			l->st = PG_WEAK;
	}
	/* outside the fault model: an older record of the pool block (any
	 * slot, START included) becomes unreadable as well */
	if (nd.pool_damage_pct && blk < nd.pool_blocks && page &&
	    chance(nd.pool_damage_pct)) {
		u32 tries, o;

		for (tries = 0; tries < 16; tries++) {
			o = mg_slot_page(rnd_below((page + 1) / 2));
			if (o < page && P(blk, o)->st != PG_ERASED) {
				P(blk, o)->st = PG_BAD;
				nd.pool_damaged++;
				break;
			}
		}
	}
}

static int nd_write(void *ctx, u32 blk, u32 page, const u8 *data, const u8 *oob, u32 ooblen)
{
	struct npage *p;

	(void)ctx;
	if (nd.power_off)
		return -EIO;
	if (blk >= nd.nblocks || page >= nd.ppb || ooblen > OOBSZ || !data)
		FAIL("write out of range: blk %u page %u", blk, page);
	if (nd.bad[blk])
		FAIL("program into bad block %u", blk);
	if (nd.dirty[blk])
		FAIL("program into partially erased block %u", blk);
	if ((int)page <= nd.last_prog[blk])
		FAIL("block %u: page %u programmed after page %d", blk, page, nd.last_prog[blk]);
	if (blk < nd.pool_blocks && mg_page_is_lower(page, nd.ppb) != 1)
		FAIL("pool block %u: upper page %u programmed", blk, page);
	nd.last_prog[blk] = (int)page;
	nd.progs++;

	p = P(blk, page);
	memcpy(p->data, data, nd.ps);
	memset(p->oob, 0xFF, OOBSZ);
	if (oob)
		memcpy(p->oob, oob, ooblen);
	p->st = PG_OK;

	if (nd.countdown == 0) {
		nd.power_off = 1;
		nd.cuts++;
		tear_program(blk, page);
		return -EIO;
	}
	if (nd.countdown > 0)
		nd.countdown--;
	if (blk < nd.pool_blocks && nd.pool_fail_budget && chance(nd.pool_fail_pct)) {
		nd.pool_fail_budget--;
		p->st = PG_BAD;
		return -EIO;
	}
	return 0;
}

static int nd_erase(void *ctx, u32 blk)
{
	u32 i;

	(void)ctx;
	if (nd.power_off)
		return -EIO;
	if (blk >= nd.nblocks || nd.bad[blk])
		FAIL("erase of bad or invalid block %u", blk);
	nd.erases++;
	if (nd.countdown == 0) {
		nd.power_off = 1;
		nd.cuts++;
		if (chance(50))
			goto done;		/* the erase finished */
		for (i = 0; i < nd.ppb; i++)
			if (chance(70))
				P(blk, i)->st = PG_BAD;
		nd.dirty[blk] = 1;
		return -EIO;
	}
	if (nd.countdown > 0)
		nd.countdown--;
done:
	for (i = 0; i < nd.ppb; i++)
		P(blk, i)->st = PG_ERASED;
	nd.last_prog[blk] = -1;
	nd.dirty[blk] = 0;
	return nd.power_off ? -EIO : 0;
}

static int nd_isbad(void *ctx, u32 blk)
{
	(void)ctx;
	if (nd.power_off)
		return -EIO;
	return nd.bad[blk];
}

static int nd_markbad(void *ctx, u32 blk)
{
	(void)ctx;
	if (nd.power_off)
		return -EIO;
	nd.bad[blk] = 1;
	return 0;
}

static const struct mg_lower_ops nd_ops = {
	.read_page = nd_read,
	.write_page = nd_write,
	.erase_block = nd_erase,
	.block_isbad = nd_isbad,
	.block_markbad = nd_markbad,
};

/*
 * The same device with the optional multi-page read. Each page behaves as in
 * nd_read(); the worst result counts.
 */
static u64 nd_run_reads;

static int nd_read_pages(void *ctx, u32 blk, u32 page, u32 npages, u8 *data)
{
	int ret = 0, err;

	if (!npages || page + npages > nd.ppb)
		FAIL("multi-page read out of range: blk %u page %u + %u", blk, page, npages);
	nd_run_reads++;
	for (; npages; npages--, page++, data += nd.ps) {
		err = nd_read(ctx, blk, page, data, NULL, 0);
		if (err == -EBADMSG || (err == -EUCLEAN && !ret))
			ret = err;
		else if (err && err != -EUCLEAN)
			return err;
	}
	return ret;
}

static const struct mg_lower_ops nd_ops_runs = {
	.read_page = nd_read,
	.write_page = nd_write,
	.erase_block = nd_erase,
	.block_isbad = nd_isbad,
	.block_markbad = nd_markbad,
	.read_pages = nd_read_pages,
};

/* ---- client model (acts like UBI: sequential writes, erase, scrub) ---- */
enum { CB_FREE, CB_WRITING, CB_NEEDS_ERASE };

struct cblock {
	int state;
	u32 next;
	u32 gen[256];
	u8 ack[256];
};

static struct cblock *cb;
static u32 nexp;
static u32 gen_counter;
static u8 *buf, *rbuf;
static u32 sync_pct;		/* chance per client step of mg_sync(), % */
static int allow_loss;		/* -EBADMSG on acknowledged pages is a loss, not a failure */

static void fill(u8 *p, u32 b, u32 page, u32 gen)
{
	u64 s = ((u64)b << 40) ^ ((u64)page << 20) ^ gen ^ 0x5DEECE66Dull;
	u32 i;

	for (i = 0; i < nd.ps; i++) {
		s = s * 6364136223846793005ull + 1442695040888963407ull;
		p[i] = (u8)(s >> 56);
	}
}

static u64 page_off(u32 b, u32 p) { return ((u64)b * nd.ppb + p) * nd.ps; }

/* totals over all attach sessions of one run */
static struct {
	u64 backups, patches, pool_erases, erase_records, patch_reads, rescued;
	u64 lost, syncs;
} tot;

static void detach_acc(struct mg_dev *d)
{
	struct mg_stats st;

	mg_get_stats(d, &st);
	tot.backups += st.backups;
	tot.patches += st.patches_created;
	tot.pool_erases += st.pool_erases;
	tot.erase_records += st.erase_records;
	tot.patch_reads += st.patch_reads;
	mg_detach(d);
}

/* One workload step. Returns 0, or -1 when the power was cut. */
static int client_step(struct mg_dev *d)
{
	u32 b = rnd_below(nexp), n, i, written;
	struct cblock *c = &cb[b];
	int err;

	if (sync_pct && chance(sync_pct)) {
		err = mg_sync(d);
		tot.syncs++;
		if (nd.power_off)
			return -1;
		if (err)
			FAIL("mg_sync failed without a power cut: %d", err);
	}
	if (c->state == CB_NEEDS_ERASE || c->next == nd.ppb || chance(8)) {
		err = mg_erase(d, b);
		memset(c->ack, 0, sizeof(c->ack));
		c->next = 0;
		if (err) {
			c->state = CB_NEEDS_ERASE;
			if (!nd.power_off)
				FAIL("erase of block %u failed without a power cut: %d", b, err);
			return -1;
		}
		c->state = CB_FREE;
		return 0;
	}

	n = 1 + rnd_below(4);
	if (n > nd.ppb - c->next)
		n = nd.ppb - c->next;
	for (i = 0; i < n; i++) {
		c->gen[c->next + i] = ++gen_counter;
		fill(buf + (size_t)i * nd.ps, b, c->next + i, gen_counter);
	}
	err = mg_write_ex(d, page_off(b, c->next), n * nd.ps, buf, &written);
	for (i = 0; i < written / nd.ps; i++)
		c->ack[c->next + i] = 1;
	c->state = CB_WRITING;
	if (err) {
		if (!nd.power_off)
			FAIL("write to block %u failed without a power cut: %d", b, err);
		c->state = CB_NEEDS_ERASE;
		return -1;
	}
	c->next += n;

	/* spot check: one acknowledged page, sometimes with odd alignment */
	if (c->next && chance(30)) {
		u32 pg = rnd_below(c->next), skip = 0, len = nd.ps;

		if (chance(50)) {
			skip = rnd_below(nd.ps);
			len = 1 + rnd_below(nd.ps - skip + (c->next > pg + 1 ? nd.ps : 0));
		}
		err = mg_read(d, page_off(b, pg) + skip, len, rbuf);
		if (err == -EBADMSG && allow_loss) {
			tot.lost++;
			c->state = CB_NEEDS_ERASE;
			return 0;
		}
		if (err && err != -EUCLEAN)
			FAIL("read block %u page %u: %d", b, pg, err);
		fill(buf, b, pg, c->gen[pg]);
		if (skip + len > nd.ps)
			fill(buf + nd.ps, b, pg + 1, c->gen[pg + 1]);
		if (memcmp(rbuf, buf + skip, len))
			FAIL("read block %u page %u: wrong data", b, pg);
	}
	return 0;
}

/*
 * After (re-)attach: every acknowledged page must read back correctly; free
 * blocks must read erased without -EUCLEAN; then scrub like UBI. With
 * allow_loss, an acknowledged page may read -EBADMSG (counted as lost, its
 * block is scrubbed), but never 0/-EUCLEAN with wrong data.
 */
static void verify_and_scrub(struct mg_dev *d, u64 *euclean_blocks, int do_scrub)
{
	struct mg_stats st;
	u32 b, p;
	int err, scrub, lost;

	for (b = 0; b < nexp; b++) {
		struct cblock *c = &cb[b];

		scrub = (c->state == CB_NEEDS_ERASE);
		lost = 0;
		for (p = 0; p < nd.ppb; p++) {
			err = mg_read(d, page_off(b, p), nd.ps, rbuf);
			if (err == -EUCLEAN)
				scrub = 1;
			if (c->state == CB_FREE) {
				u32 i;

				if (err)
					FAIL("free block %u page %u reads %d (stale patch?)", b, p, err);
				for (i = 0; i < nd.ps; i++)
					if (rbuf[i] != 0xFF)
						FAIL("free block %u page %u not erased", b, p);
				continue;
			}
			if (!c->ack[p])
				continue;
			if (err == -EBADMSG && allow_loss) {
				tot.lost++;
				scrub = lost = 1;	/* scrub it even now */
				continue;
			}
			if (err && err != -EUCLEAN)
				FAIL("acknowledged block %u page %u reads %d after re-attach", b, p, err);
			fill(buf, b, p, c->gen[p]);
			if (memcmp(rbuf, buf, nd.ps))
				FAIL("acknowledged block %u page %u: wrong data after re-attach", b, p);
			if (P(nd.pool_blocks + b, p)->st >= PG_BAD)
				tot.rescued++;	/* destroyed on flash, served from a patch */
		}
		if (scrub && (do_scrub || lost)) {
			if (c->state != CB_NEEDS_ERASE)
				(*euclean_blocks)++;
			err = mg_erase(d, b);
			if (err)
				FAIL("scrub erase of block %u: %d", b, err);
			memset(c->ack, 0, sizeof(c->ack));
			c->next = 0;
			c->state = CB_FREE;
		}
	}
	mg_get_stats(d, &st);
	if (do_scrub && st.patches_live)
		FAIL("%u live patches left after scrubbing", st.patches_live);
	if (st.readonly)
		FAIL("device went read-only");
}

static struct mg_dev *attach_ops(const struct mg_params *prm,
				 const struct mg_lower_ops *ops)
{
	struct mg_geometry g = { nd.nblocks, nd.ppb, nd.ps, OOBSZ };
	struct mg_dev *d;
	int err = mg_attach(&d, &g, prm, ops, NULL);

	if (err)
		FAIL("attach: %d", err);
	return d;
}

static struct mg_dev *attach_or_die(const struct mg_params *prm)
{
	return attach_ops(prm, &nd_ops);
}

/*
 * Random power cuts. @pool_damage_pct: a cut in a pool block also damages an
 * older record of that block (outside the fault model): acknowledged pages
 * may then be lost (-EBADMSG), never read back wrong. FF-like partners are
 * off in that mode: a page whose patch record is lost and that reads as
 * clean 0xFF cannot be told from an erased page (README, limits).
 */
static void run(u32 ppb, u32 pool, u32 exposed, u32 iters, u32 pool_fail_pct,
		u32 pool_damage_pct)
{
	struct mg_params prm = { pool, 16, 4, 0 };
	struct mg_stats st;
	struct mg_dev *d;
	u64 steps = 0, euclean = 0, attach_cuts = 0;
	u32 it;

	nand_init(pool + exposed, ppb, 64, pool);
	nexp = exposed;
	cb = calloc(exposed, sizeof(*cb));
	buf = malloc((size_t)8 * 64);
	rbuf = malloc((size_t)8 * 64);
	nd.bad[1] = 1;				/* one factory-bad pool block */
	nd.pool_fail_budget = pool_fail_pct ? 3 : 0;
	nd.pool_damage_pct = pool_damage_pct;
	allow_loss = pool_damage_pct != 0;
	if (allow_loss)
		nd.fflike_pct = 0;

	d = attach_or_die(&prm);
	mg_get_stats(d, &st);
	if (st.pool_head != 0 || st.seq != 1)
		FAIL("format: head %u seq %llu", st.pool_head, (unsigned long long)st.seq);

	for (it = 0; it < iters; it++) {
		nd.countdown = (long)rnd_below(300);
		nd.pool_fail_pct = pool_fail_pct;
		while (client_step(d) == 0)
			steps++;
		/* power cut: drop RAM state, power on, re-attach */
		detach_acc(d);
		nd.power_off = 0;
		nd.pool_fail_pct = 0;
		/* sometimes cut again during the attach-time pool advance
		 * (incomplete head, repeated promotion) */
		while (chance(30)) {
			nd.countdown = (long)rnd_below(6);
			d = attach_or_die(&prm);
			detach_acc(d);
			attach_cuts += nd.power_off;
			nd.power_off = 0;
		}
		nd.countdown = -1;
		d = attach_or_die(&prm);
		/* sometimes leave patches live across sessions, as UBI may */
		mg_get_stats(d, &st);
		verify_and_scrub(d, &euclean, st.patches_live >= 2 || chance(50));
	}

	/* clean re-attach without a cut keeps everything; after mg_sync()
	 * the newest record is no BACKUP, so nothing is promoted */
	for (it = 0; it < 200; it++)
		if (client_step(d))
			FAIL("unexpected failure");
	if (mg_sync(d))
		FAIL("mg_sync before a clean detach failed");
	detach_acc(d);
	d = attach_or_die(&prm);
	mg_get_stats(d, &st);
	if (st.patches_created)
		FAIL("clean re-attach after mg_sync promoted a backup");
	verify_and_scrub(d, &euclean, 1);

	mg_get_stats(d, &st);
	printf("ppb %3u pool %u%s%s: %u cuts, %llu steps, %llu progs, %llu erases\n"
	       "    backups %llu, ERASE records %llu, pool erases %llu, patches %llu, patch reads %llu,\n"
	       "    destroyed pages rescued %llu, blocks scrubbed %llu, cuts during attach %llu, pool bad %u\n",
	       ppb, pool, sync_pct ? ", random mg_sync" : "",
	       pool_damage_pct ? ", pool damage" : "", iters, (unsigned long long)steps,
	       (unsigned long long)nd.progs, (unsigned long long)nd.erases,
	       (unsigned long long)tot.backups, (unsigned long long)tot.erase_records,
	       (unsigned long long)tot.pool_erases, (unsigned long long)tot.patches,
	       (unsigned long long)tot.patch_reads, (unsigned long long)tot.rescued,
	       (unsigned long long)euclean, (unsigned long long)attach_cuts,
	       st.pool_bad);
	if (sync_pct || pool_damage_pct)
		printf("    mg_sync calls %llu, pool records damaged %llu, pages lost (-EBADMSG) %llu, wrong data 0\n",
		       (unsigned long long)tot.syncs, (unsigned long long)nd.pool_damaged,
		       (unsigned long long)tot.lost);
	if (iters >= 100 && (!tot.rescued || !tot.backups || !tot.erase_records))
		FAIL("protection path not exercised");
	if (iters >= 100 && pool_damage_pct && !nd.pool_damaged)
		FAIL("pool damage not exercised");
	detach_acc(d);
	allow_loss = 0;
	memset(&tot, 0, sizeof(tot));
	free(cb);
	free(buf);
	free(rbuf);
	nand_free();
}

/* Passthrough writes no BACKUP or ERASE records. */
static void run_passthrough(void)
{
	struct mg_params prm = { 4, 16, 4, 1 };
	struct mg_stats st;
	struct mg_dev *d;
	u32 it;

	nand_init(4 + 8, 16, 64, 4);
	nexp = 8;
	cb = calloc(nexp, sizeof(*cb));
	buf = malloc((size_t)8 * 64);
	rbuf = malloc((size_t)8 * 64);
	d = attach_or_die(&prm);
	for (it = 0; it < 500; it++)
		if (client_step(d))
			FAIL("unexpected failure");
	mg_get_stats(d, &st);
	if (st.backups || st.erase_records || st.pool_erases != 1)
		FAIL("passthrough wrote records: backups %llu erase %llu pool erases %llu",
		     (unsigned long long)st.backups, (unsigned long long)st.erase_records,
		     (unsigned long long)st.pool_erases);
	printf("passthrough: no BACKUP/ERASE records ok\n");
	mg_detach(d);
	free(cb);
	free(buf);
	free(rbuf);
	nand_free();
}

/* Argument checks and the max_patches clamp. */
static void run_args(void)
{
	struct mg_geometry g = { 20, 16, 64, OOBSZ };
	struct mg_params prm = { 4, 16, 4, 0 };
	struct mg_dev *d;
	struct mg_stats st;
	u32 ppb, n;
	u8 b[64];

	nand_init(20, 16, 64, 4);
	g.oob_avail = 23;
	if (mg_attach(&d, &g, &prm, &nd_ops, NULL) != -EINVAL || d)
		FAIL("oob_avail 23 accepted");
	g.oob_avail = OOBSZ;
	g.pages_per_block = 6;
	if (mg_attach(&d, &g, &prm, &nd_ops, NULL) != -EINVAL)
		FAIL("ppb 6 accepted");
	g.pages_per_block = 16;
	prm.pool_blocks = 20;
	if (mg_attach(&d, &g, &prm, &nd_ops, NULL) != -EINVAL)
		FAIL("no exposed blocks accepted");
	prm.pool_blocks = 4;
	if (mg_attach(&d, &g, &prm, &nd_ops, NULL))
		FAIL("valid attach failed");
	if (mg_exposed_blocks(d) != 16)
		FAIL("exposed blocks %u", mg_exposed_blocks(d));
	if (mg_write(d, 1, 64, b) != -EINVAL || mg_write(d, 0, 63, b) != -EINVAL)
		FAIL("unaligned write accepted");
	if (mg_read(d, (u64)16 * 16 * 64 - 1, 2, b) != -EINVAL)
		FAIL("read past end accepted");
	if (mg_erase(d, 16) != -EINVAL)
		FAIL("erase past end accepted");
	mg_get_stats(d, &st);
	mg_detach(d);

	/* a different pool_blocks must be refused once a pool exists */
	prm.pool_blocks = 5;
	if (mg_attach(&d, &g, &prm, &nd_ops, NULL) != -EINVAL)
		FAIL("changed pool_blocks accepted");
	nand_free();

	/* upper_partner() inverts mg_partner_lower() */
	for (ppb = 8; ppb <= 256; ppb += ppb < 16 ? 2 : ppb)
		for (n = 0; n < ppb; n++)
			if (mg_page_is_lower(n, ppb) == 0 &&
			    upper_partner((u32)mg_partner_lower(n, ppb), ppb) != n)
				FAIL("upper_partner(partner(%u)) != %u for ppb %u", n, n, ppb);
	printf("argument checks ok\n");
}

/* ---- directed tests for damaged records and clean reboots ---- */

static int torn_b = -1;		/* page torn by cut_upper(): reads anything */
static u32 torn_p;

/* Write exposed block b, pages [from, to), and acknowledge them. */
static int wr(struct mg_dev *d, u32 b, u32 from, u32 to)
{
	u32 p;
	int err;

	for (p = from; p < to; p++) {
		cb[b].gen[p] = ++gen_counter;
		fill(buf, b, p, gen_counter);
		err = mg_write(d, page_off(b, p), nd.ps, buf);
		if (err)
			return err;
		cb[b].ack[p] = 1;
		cb[b].next = p + 1;
	}
	return 0;
}

static void forget_block(u32 b)
{
	memset(cb[b].ack, 0, sizeof(cb[b].ack));
	cb[b].next = 0;
	if (torn_b == (int)b)
		torn_b = -1;
}

/* Acknowledged pages read their content, the others read erased with 0. */
static void expect_block(struct mg_dev *d, u32 b, const char *what)
{
	u32 p;
	int err;

	for (p = 0; p < nd.ppb; p++) {
		if (torn_b == (int)b && p == torn_p)
			continue;
		err = mg_read(d, page_off(b, p), nd.ps, rbuf);
		if (cb[b].ack[p]) {
			fill(buf, b, p, cb[b].gen[p]);
			if ((err && err != -EUCLEAN) || memcmp(rbuf, buf, nd.ps))
				FAIL("%s: block %u page %u reads %d, %s data", what, b, p,
				     err, memcmp(rbuf, buf, nd.ps) ? "wrong" : "right");
		} else if (err || !all_ff(rbuf, nd.ps)) {
			FAIL("%s: erased block %u page %u reads %d, %s (stale patch?)",
			     what, b, p, err, all_ff(rbuf, nd.ps) ? "0xFF" : "data");
		}
	}
}

/* Cut during the program of exposed page b/page (an upper page) and make
 * the loss of its lower partner certain. */
static void cut_upper(struct mg_dev *d, u32 b, u32 page)
{
	nd.countdown = 1;	/* the BACKUP record passes, the program is cut */
	if (!wr(d, b, page, page + 1) || !nd.power_off)
		FAIL("cut at block %u page %u did not happen", b, page);
	P(nd.pool_blocks + b, (u32)mg_partner_lower(page, nd.ppb))->st = PG_BAD;
	torn_b = (int)b;
	torn_p = page;
	mg_detach(d);
	nd.power_off = 0;
	nd.countdown = -1;
}

struct nsnap {
	struct npage *pg;
	u8 *data;
	int *last_prog;
	u8 *bad;
};

static void nand_save(struct nsnap *s)
{
	size_t i, n = (size_t)nd.nblocks * nd.ppb;

	s->pg = malloc(n * sizeof(*s->pg));
	s->data = malloc(n * nd.ps);
	s->last_prog = malloc(nd.nblocks * sizeof(int));
	s->bad = malloc(nd.nblocks);
	for (i = 0; i < n; i++) {
		s->pg[i] = nd.pg[i];
		memcpy(s->data + i * nd.ps, nd.pg[i].data, nd.ps);
	}
	memcpy(s->last_prog, nd.last_prog, nd.nblocks * sizeof(int));
	memcpy(s->bad, nd.bad, nd.nblocks);
}

static void nand_restore(const struct nsnap *s)
{
	size_t i, n = (size_t)nd.nblocks * nd.ppb;

	for (i = 0; i < n; i++) {
		u8 *data = nd.pg[i].data;

		nd.pg[i] = s->pg[i];
		nd.pg[i].data = data;
		memcpy(data, s->data + i * nd.ps, nd.ps);
	}
	memcpy(nd.last_prog, s->last_prog, nd.nblocks * sizeof(int));
	memcpy(nd.bad, s->bad, nd.nblocks);
}

static void nand_snap_free(struct nsnap *s)
{
	free(s->pg);
	free(s->data);
	free(s->last_prog);
	free(s->bad);
}

static void test_setup(u32 nexposed, u32 ppb, u32 pool)
{
	nand_init(pool + nexposed, ppb, 64, pool);
	nd.fflike_pct = 0;
	nexp = nexposed;
	cb = calloc(nexp, sizeof(*cb));
	buf = malloc(64);
	rbuf = malloc(64);
}

static void test_teardown(void)
{
	torn_b = -1;
	free(cb);
	free(buf);
	free(rbuf);
	nand_free();
}

/*
 * Gap: a damaged record of the head (START included) used to hide every
 * record behind it, ERASE records too: an old patch came back on an erased
 * block and was served with -EUCLEAN. Head: START, PATCH(block 0 page 7),
 * backups of block 1, ERASE(block 0), backups of a rewritten block 0 and of
 * block 1. Each slot is damaged in turn, then START and the ERASE record
 * together (only the flash check can catch that). Block 0 is left erased,
 * rewritten below page 7, or rewritten past page 7 but not its partner 10.
 */
static void run_damaged_records(void)
{
	static const u32 rewrite[] = { 0, 5, 9 };
	struct mg_params prm = { 4, 16, 4, 0 };
	struct mg_rec_hdr h;
	struct mg_stats st;
	struct mg_dev *d;
	struct nsnap snap;
	struct cblock saved[2];
	u32 v, s, head, nrec, erase_slot, trials = 0;

	for (v = 0; v < 3; v++) {
		test_setup(8, 64, 4);
		d = attach_or_die(&prm);
		if (wr(d, 0, 0, 10))
			FAIL("write block 0");
		cut_upper(d, 0, 10);		/* partner: page 7 */
		d = attach_or_die(&prm);
		mg_get_stats(d, &st);
		if (st.patches_live != 1)
			FAIL("expected 1 live patch, got %u", st.patches_live);
		expect_block(d, 0, "patched block");
		if (wr(d, 1, 0, 6) || mg_erase(d, 0))
			FAIL("write block 1 / erase block 0");
		forget_block(0);
		if (wr(d, 0, 0, rewrite[v]) || wr(d, 1, 6, 12))
			FAIL("rewrite block 0 / write block 1");
		mg_get_stats(d, &st);
		head = st.pool_head;
		mg_detach(d);			/* power cut while idle */

		erase_slot = 0;
		for (nrec = 0; nrec < nd.ppb / 2 &&
		     P(head, mg_slot_page(nrec))->st != PG_ERASED; nrec++)
			if (!mg_rec_decode(P(head, mg_slot_page(nrec))->oob, NULL, nd.ps, &h) &&
			    h.type == MG_REC_ERASE)
				erase_slot = nrec;
		if (!erase_slot || nrec < 8)
			FAIL("unexpected head: %u records, ERASE in slot %u", nrec, erase_slot);
		nand_save(&snap);
		memcpy(saved, cb, sizeof(saved));
		for (s = 0; s <= nrec; s++) {
			nand_restore(&snap);
			memcpy(cb, saved, sizeof(saved));
			if (s < nrec) {
				P(head, mg_slot_page(s))->st = PG_BAD;
			} else {
				P(head, 0)->st = PG_BAD;
				P(head, mg_slot_page(erase_slot))->st = PG_BAD;
			}
			d = attach_or_die(&prm);
			expect_block(d, 0, "damaged record");
			expect_block(d, 1, "damaged record");
			/* the guard keeps working on top of the damage */
			if (wr(d, 1, 12, 20) || mg_erase(d, 1))
				FAIL("write after damaged record");
			forget_block(1);
			mg_detach(d);
			d = attach_or_die(&prm);
			expect_block(d, 0, "damaged record, next attach");
			expect_block(d, 1, "damaged record, next attach");
			mg_detach(d);
			trials++;
		}
		nand_snap_free(&snap);
		test_teardown();
	}
	printf("damaged records: %u trials (every head slot, START + ERASE), no stale patch\n",
	       trials);
}

/*
 * A head whose START decays must not lose the backups behind it: a cut
 * during an upper page program right after must still be protected.
 */
static void run_decayed_start(void)
{
	struct mg_params prm = { 4, 16, 4, 0 };
	struct mg_stats st;
	struct mg_dev *d;

	test_setup(8, 64, 4);
	d = attach_or_die(&prm);
	if (wr(d, 1, 0, 6))
		FAIL("write block 1");
	mg_get_stats(d, &st);
	P(st.pool_head, 0)->st = PG_BAD;	/* START unreadable */
	cut_upper(d, 1, 6);			/* partner: page 3 */
	d = attach_or_die(&prm);
	expect_block(d, 1, "decayed START");
	mg_get_stats(d, &st);
	if (st.patches_live != 1)
		FAIL("decayed START: %u live patches, expected 1", st.patches_live);
	mg_detach(d);
	test_teardown();
	printf("decayed START: the backup behind it is promoted\n");
}

/* Every BACKUP record of pool block @pb holds the content of its lower page. */
static u32 check_backups(u32 pb)
{
	struct mg_rec_hdr h;
	u32 slot, n = 0;

	for (slot = 0; slot < mg_pool_slots(nd.ppb); slot++) {
		struct npage *p = P(pb, mg_slot_page(slot));

		if (p->st != PG_OK || mg_rec_decode(p->oob, p->data, nd.ps, &h) ||
		    h.type != MG_REC_BACKUP)
			continue;
		if (memcmp(p->data, P(h.tblock, h.tpage)->data, nd.ps))
			FAIL("backup of block %u page %u differs from the page", h.tblock,
			     h.tpage);
		n++;
	}
	return n;
}

/*
 * The fast paths give the same results as the plain ones:
 *  - a write request that holds a lower page and its upper partner takes the
 *    backup from the request buffer (no cache, no read-back from flash);
 *  - a read is split into runs of pages around a live patch, and a lower
 *    device with the multi-page read op gets one request per run.
 */
static void run_fast_paths(void)
{
	struct mg_params prm = { 4, 16, 0, 0 };		/* no cache */
	const u32 ppb = 64, half = ppb / 2;
	struct mg_stats st;
	struct mg_dev *d;
	u8 *big, *exp;
	u32 p, len;
	u64 runs;
	int err;

	test_setup(4, ppb, 4);
	big = malloc((size_t)ppb * nd.ps);
	exp = malloc((size_t)ppb * nd.ps);
	d = attach_or_die(&prm);

	/* block 0 in one request: every backup comes from the request */
	for (p = 0; p < ppb; p++) {
		cb[0].gen[p] = ++gen_counter;
		cb[0].ack[p] = 1;
		fill(big + (size_t)p * nd.ps, 0, p, gen_counter);
	}
	if (mg_write(d, page_off(0, 0), ppb * nd.ps, big))
		FAIL("write block 0 in one request");
	mg_get_stats(d, &st);
	if (st.backups != half || st.backup_reads)
		FAIL("one request: %llu backups, %llu read from flash",
		     (unsigned long long)st.backups, (unsigned long long)st.backup_reads);
	/* block 1 page by page, without a cache: every backup is read back */
	if (wr(d, 1, 0, ppb))
		FAIL("write block 1");
	mg_get_stats(d, &st);
	if (st.backups != 2 * half || st.backup_reads != half)
		FAIL("page by page: %llu backups, %llu read from flash",
		     (unsigned long long)st.backups, (unsigned long long)st.backup_reads);
	/* a request that starts between a lower page and its partner */
	if (wr(d, 2, 0, 4))			/* pages 0-3; partner of 4 is 1 */
		FAIL("write block 2");
	for (p = 4; p < 8; p++) {
		cb[2].gen[p] = ++gen_counter;
		cb[2].ack[p] = 1;
		fill(big + (size_t)(p - 4) * nd.ps, 2, p, gen_counter);
	}
	if (mg_write(d, page_off(2, 4), 4 * nd.ps, big))
		FAIL("write block 2, pages 4-7");
	mg_get_stats(d, &st);
	/* page 2 read back 0; pages 4 and 6 read back 1 and 3 */
	if (st.backups != 2 * half + 3 || st.backup_reads != half + 3)
		FAIL("split request: %llu backups, %llu read from flash",
		     (unsigned long long)st.backups, (unsigned long long)st.backup_reads);
	for (p = 0, len = 0; p < nd.pool_blocks; p++)
		len += check_backups(p);
	if (len != 2 * half + 3)
		FAIL("%u backup records in the pool, expected %u", len, 2 * half + 3);
	expect_block(d, 0, "one request");
	expect_block(d, 1, "page by page");
	expect_block(d, 2, "split request");

	/* a live patch on block 3 page 3, then read through both devices */
	if (wr(d, 3, 0, 6))
		FAIL("write block 3");
	cut_upper(d, 3, 6);
	for (p = 0; p < 6; p++)
		fill(exp + (size_t)p * nd.ps, 3, p, cb[3].gen[p]);

	d = attach_ops(&prm, &nd_ops_runs);
	mg_get_stats(d, &st);
	if (st.patches_live != 1)
		FAIL("fast paths: %u live patches, expected 1", st.patches_live);
	/* whole pages 0-5: run 0-2, the patch, run 4-5 */
	runs = nd_run_reads;
	err = mg_read(d, page_off(3, 0), 6 * nd.ps, big);
	if (err != -EUCLEAN || memcmp(big, exp, 6 * nd.ps))
		FAIL("run read across a patch: %d", err);
	if (nd_run_reads != runs + 2)
		FAIL("run read across a patch: %llu requests, expected 2",
		     (unsigned long long)(nd_run_reads - runs));
	/* unaligned: tail of page 1 up to the head of page 5 */
	len = 3 * nd.ps + 20;
	err = mg_read(d, page_off(3, 1) + nd.ps - 10, len, big);
	if (err != -EUCLEAN || memcmp(big, exp + 2 * nd.ps - 10, len))
		FAIL("unaligned read across a patch: %d", err);
	/* a block without patches is one request */
	runs = nd_run_reads;
	err = mg_read(d, page_off(1, 0), ppb * nd.ps, big);
	if (err || nd_run_reads != runs + 1)
		FAIL("whole-block read: %d, %llu requests", err,
		     (unsigned long long)(nd_run_reads - runs));
	for (p = 0; p < ppb; p++) {
		fill(buf, 1, p, cb[1].gen[p]);
		if (memcmp(big + (size_t)p * nd.ps, buf, nd.ps))
			FAIL("whole-block read: page %u differs", p);
	}
	expect_block(d, 0, "runs");
	expect_block(d, 3, "runs");
	mg_detach(d);

	/* the same reads page by page */
	d = attach_or_die(&prm);
	runs = nd_run_reads;
	err = mg_read(d, page_off(3, 0), 6 * nd.ps, big);
	if (err != -EUCLEAN || memcmp(big, exp, 6 * nd.ps) || nd_run_reads != runs)
		FAIL("paged read across a patch: %d", err);
	mg_detach(d);

	free(big);
	free(exp);
	test_teardown();
	printf("fast paths: backups from the request buffer, reads in runs around a patch\n");
}

/*
 * Gap: every attach promoted the newest BACKUP, also after a clean shutdown.
 * Without scrubbing, patches grew by one per reboot up to max_patches, and
 * then the device was read-only for good, erases included.
 */
static void run_clean_reboots(void)
{
	struct mg_params prm = { 4, 3, 4, 0 };
	struct mg_stats st;
	struct mg_dev *d;
	u64 progs, erases;
	u32 it, b;
	int err;

	test_setup(12, 16, 4);
	d = attach_or_die(&prm);

	/* 1. mg_sync() before every detach: nothing promoted, nothing grows */
	for (it = 0; it < 300; it++) {
		b = it % nexp;
		if (mg_erase(d, b))
			FAIL("erase block %u", b);
		forget_block(b);
		if (wr(d, b, 0, 3))	/* page 2 is upper: newest record BACKUP */
			FAIL("write block %u", b);
		progs = nd.progs;
		if (mg_sync(d) || nd.progs != progs + 1)
			FAIL("mg_sync: %llu records written, expected 1",
			     (unsigned long long)(nd.progs - progs));
		if (mg_sync(d) || nd.progs != progs + 1)
			FAIL("second mg_sync wrote again");
		detach_acc(d);
		d = attach_or_die(&prm);
		mg_get_stats(d, &st);
		if (st.patches_live || st.readonly)
			FAIL("clean reboot %u: %u live patches, readonly %u", it,
			     st.patches_live, st.readonly);
		expect_block(d, b, "clean reboot");
	}
	/* a CLEAN record does not weaken the protection of the next write */
	if (mg_erase(d, 0))
		FAIL("erase block 0");
	forget_block(0);
	if (wr(d, 0, 0, 2) || mg_sync(d))
		FAIL("write block 0");
	cut_upper(d, 0, 2);			/* partner: page 0 */
	d = attach_or_die(&prm);
	expect_block(d, 0, "cut after CLEAN");
	if (mg_erase(d, 0))
		FAIL("erase block 0");
	forget_block(0);

	/* 2. reboots without mg_sync (panic, watchdog): one promotion each */
	mg_get_stats(d, &st);
	for (it = 0; it < 8 && !st.readonly; it++) {
		if (mg_erase(d, it))
			FAIL("erase block %u", it);
		forget_block(it);
		if (wr(d, it, 0, 3))
			FAIL("write block %u", it);
		detach_acc(d);
		d = attach_or_die(&prm);
		mg_get_stats(d, &st);
	}
	if (st.readonly != MG_RO_PATCH_LIMIT || st.patches_live != 4)
		FAIL("expected the patch limit with 4 patches, got readonly %u, %u patches",
		     st.readonly, st.patches_live);
	progs = nd.progs;
	erases = nd.erases;
	fill(buf, 8, 0, 1);
	err = mg_write(d, page_off(8, 0), nd.ps, buf);
	if (err != -EROFS || nd.progs != progs || nd.erases != erases)
		FAIL("write at the patch limit: %d, flash touched %d", err,
		     nd.progs != progs || nd.erases != erases);
	for (b = 0; b < 4; b++)
		expect_block(d, b, "patch limit");

	/* a cut during the draining erase leaves a consistent state */
	nd.countdown = 0;
	if (!mg_erase(d, 0) || !nd.power_off)
		FAIL("erase at the patch limit was not cut");
	forget_block(0);
	mg_detach(d);
	nd.power_off = 0;
	nd.countdown = -1;
	d = attach_or_die(&prm);
	mg_get_stats(d, &st);
	if ((st.readonly == MG_RO_PATCH_LIMIT) != (st.patches_live > 3) ||
	    (st.readonly && st.readonly != MG_RO_PATCH_LIMIT))
		FAIL("after a cut erase: readonly %u with %u patches", st.readonly,
		     st.patches_live);

	/* erases drain the patches, and writes work again */
	if (mg_erase(d, 0))
		FAIL("erase at the patch limit");
	mg_get_stats(d, &st);
	if (st.readonly || st.patches_live != 3)
		FAIL("after draining: readonly %u, %u patches", st.readonly, st.patches_live);
	if (mg_erase(d, 8))
		FAIL("erase block 8");
	forget_block(8);
	if (wr(d, 8, 0, 3) || mg_sync(d))
		FAIL("write after draining the patch limit");
	detach_acc(d);
	d = attach_or_die(&prm);
	mg_get_stats(d, &st);
	if (st.readonly || st.patches_live != 3)
		FAIL("after re-attach: readonly %u, %u patches", st.readonly, st.patches_live);
	for (b = 0; b < nexp; b++)
		expect_block(d, b, "after draining");
	detach_acc(d);
	memset(&tot, 0, sizeof(tot));
	test_teardown();
	printf("clean reboots: 300 with mg_sync, 0 patches; without: patch limit at 4, drained by erase\n");
}

int main(int argc, char **argv)
{
	u32 iters = argc > 1 ? (u32)strtoul(argv[1], NULL, 0) : 2000;

	if (argc > 2)
		rng_state = strtoull(argv[2], NULL, 0) ^ 0x9E3779B97F4A7C15ull;
	if (!rng_state)
		rng_state = 1;
	verbose = getenv("MG_VERBOSE") != NULL;

	run_args();
	run_passthrough();
	run(16, 6, 20, iters, 0, 0);
	run(8, 4, 12, iters, 0, 0);
	run(64, 4, 8, iters / 4 + 1, 0, 0);
	run(16, 8, 20, iters, 2, 0);	/* plus program failures in the pool */
	sync_pct = 3;			/* UBI syncs now and then: CLEAN records */
	run(16, 6, 20, iters, 0, 0);
	run(16, 8, 20, iters, 2, 0);
	sync_pct = 0;
	run(16, 6, 20, iters, 0, 100);	/* damaged pool records */
	sync_pct = 3;
	run(8, 4, 12, iters, 0, 100);
	sync_pct = 0;
	run_damaged_records();
	run_decayed_start();
	run_clean_reboots();
	run_fast_paths();
	printf("selftest_core: all checks passed\n");
	return 0;
}
