// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * simnand: userspace MLC NAND model for the mlcguard power-cut harness.
 * See simnand.h for the model summary and README.md for the fault model.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <errno.h>
#include "simnand.h"
#include "prng.h"

void (*sim_fatal_hook)(const char *why);

struct sblk {
	u32 next_page;      /* lowest page that may be programmed (highest non-erased + 1) */
	u8 bad;             /* factory bad or marked bad */
	u8 worn_erase;      /* every erase fails */
	u8 worn_prog;       /* every program fails */
	u32 erase_count;
};

struct simnand {
	struct sim_cfg cfg;
	size_t npages;
	u8 *data;           /* npages * page_size */
	u8 *oob;            /* npages * oob_avail */
	u8 *pstate;         /* npages */
	struct sblk *blk;   /* nblocks */
	struct rng rng;

	uint64_t ops;       /* program + erase */
	uint64_t io;        /* every lower-op call */

	/* cut arming */
	int armed;          /* 0 none, 1 countdown, 2 at page */
	uint64_t countdown;
	u32 arm_blk, arm_page;
	int dead;
	struct sim_cut_info last_cut;

	int nviol;
	char viol[512];

	int have_last_pool;
	u32 last_pool_blk, last_pool_page;

	struct sim_stats st;
	FILE *trace;
	uint64_t trace_from;
};

/* ---------- reference pairing (dist3) ---------- */

int sim_ref_is_lower(u32 page, u32 ppb)
{
	if (page == 0)
		return 1;
	if (page == ppb - 1)
		return 0;
	return page & 1;
}

int sim_ref_partner(u32 page, u32 ppb)
{
	if (sim_ref_is_lower(page, ppb))
		return -1;
	if (page == 2)
		return 0;
	if (page == ppb - 1)
		return (int)ppb - 3;
	return (int)page - 3;
}

/* ---------- helpers ---------- */

static size_t pidx(const struct simnand *s, u32 blk, u32 page)
{
	return (size_t)blk * s->cfg.ppb + page;
}

static void fatal(const char *why)
{
	fprintf(stderr, "SIMNAND FATAL: %s\n", why);
	if (sim_fatal_hook)
		sim_fatal_hook(why);
	abort();
}

static void violation(struct simnand *s, const char *fmt, ...)
{
	va_list ap;

	s->nviol++;
	if (s->nviol > 1)
		return;
	va_start(ap, fmt);
	vsnprintf(s->viol, sizeof(s->viol), fmt, ap);
	va_end(ap);
	fprintf(stderr, "NAND RULE VIOLATION (op #%llu): %s\n",
		(unsigned long long)s->ops, s->viol);
}

static void tracef(struct simnand *s, const char *fmt, ...)
{
	va_list ap;

	if (!s->trace || s->ops < s->trace_from)
		return;
	va_start(ap, fmt);
	fprintf(s->trace, "[sim op %llu io %llu] ", (unsigned long long)s->ops,
		(unsigned long long)s->io);
	vfprintf(s->trace, fmt, ap);
	fputc('\n', s->trace);
	va_end(ap);
}

static void fill_garbage(struct simnand *s, u8 *p, u32 n)
{
	u32 i = 0;

	while (i + 8 <= n) {
		uint64_t v = rng_next(&s->rng);
		memcpy(p + i, &v, 8);
		i += 8;
	}
	while (i < n)
		p[i++] = (u8)rng_next(&s->rng);
}

static void damage(struct simnand *s, u32 blk, u32 page)
{
	s->pstate[pidx(s, blk, page)] = PG_DAMAGED;
	s->st.pages_damaged++;
}

static void recompute_next(struct simnand *s, u32 blk)
{
	u32 p, nx = 0;

	for (p = 0; p < s->cfg.ppb; p++)
		if (s->pstate[pidx(s, blk, p)] != PG_ERASED)
			nx = p + 1;
	s->blk[blk].next_page = nx;
}

/* interrupted or failed erase: pages holding charge end up erased or damaged */
static void partial_erase(struct simnand *s, u32 blk)
{
	double p_erased = rng_unit(&s->rng);
	u32 p;

	for (p = 0; p < s->cfg.ppb; p++) {
		size_t i = pidx(s, blk, p);

		if (s->pstate[i] == PG_ERASED)
			continue;
		if (rng_unit(&s->rng) < p_erased)
			s->pstate[i] = PG_ERASED;
		else
			damage(s, blk, p);
	}
	recompute_next(s, blk);
}

static int dead_op(struct simnand *s)
{
	s->st.ops_after_death++;
	if (s->st.ops_after_death > 50000000ull)
		fatal("code under test issued >50M flash ops after a power cut "
		      "(endless retry loop on -EIO?)");
	return -EIO;
}

static int check_range(struct simnand *s, const char *what, u32 blk, u32 page)
{
	if (blk >= s->cfg.nblocks || page >= s->cfg.ppb) {
		violation(s, "%s out of range: blk %u page %u (nblocks %u ppb %u)",
			  what, blk, page, s->cfg.nblocks, s->cfg.ppb);
		return -EINVAL;
	}
	return 0;
}

/* ---------- mg_lower_ops ---------- */

/*
 * Set while the flash is dead after a power cut: what the core logs then
 * comes from code that would not run on a real device (see mg_sim_log()).
 */
static int flash_dead;

/* every lower-op call starts here */
static void op_enter(struct simnand *s)
{
	s->io++;
	flash_dead = s->dead;
}

static int read_one(struct simnand *s, u32 blk, u32 page, u8 *data, u8 *oob, u32 ooblen)
{
	size_t i;
	int st;

	if (check_range(s, "read", blk, page))
		return -EINVAL;
	if (oob && ooblen > s->cfg.oob_avail) {
		violation(s, "read asks %u OOB bytes, only %u free", ooblen, s->cfg.oob_avail);
		return -EINVAL;
	}
	s->st.reads++;
	i = pidx(s, blk, page);
	st = s->pstate[i];
	tracef(s, "READ  blk %u page %u -> %s", blk, page,
	       st == PG_ERASED ? "erased" : st == PG_PROG ? "prog" : "DAMAGED");
	switch (st) {
	case PG_ERASED:
		if (data)
			memset(data, 0xff, s->cfg.page_size);
		if (oob && ooblen)
			memset(oob, 0xff, ooblen);
		return 0;
	case PG_PROG:
		if (data)
			memcpy(data, s->data + i * s->cfg.page_size, s->cfg.page_size);
		if (oob && ooblen)
			memcpy(oob, s->oob + i * s->cfg.oob_avail, ooblen);
		if (rng_chance(&s->rng, s->cfg.euclean_rate)) {
			s->st.euclean_injected++;
			return -EUCLEAN;
		}
		return 0;
	default:
		if (data)
			fill_garbage(s, data, s->cfg.page_size);
		if (oob && ooblen)
			fill_garbage(s, oob, ooblen);
		return -EBADMSG;
	}
}

static int sim_read_page(void *ctx, u32 blk, u32 page, u8 *data, u8 *oob, u32 ooblen)
{
	struct simnand *s = ctx;

	op_enter(s);
	if (s->dead)
		return dead_op(s);
	s->st.read_calls++;
	return read_one(s, blk, page, data, oob, ooblen);
}

/*
 * Several pages of one block in one request (optional op of the contract).
 * Each page behaves exactly as in sim_read_page(); the worst result counts.
 */
static int sim_read_pages(void *ctx, u32 blk, u32 page, u32 npages, u8 *data)
{
	struct simnand *s = ctx;
	int ret = 0, err;

	op_enter(s);
	if (s->dead)
		return dead_op(s);
	if (!npages || !data) {
		violation(s, "multi-page read of %u pages, data %p", npages, (void *)data);
		return -EINVAL;
	}
	if (check_range(s, "read", blk, page + npages - 1))
		return -EINVAL;
	s->st.read_calls++;
	for (; npages; npages--, page++, data += s->cfg.page_size) {
		err = read_one(s, blk, page, data, NULL, 0);
		if (err == -EBADMSG || (err == -EUCLEAN && !ret))
			ret = err;
		else if (err && err != -EUCLEAN)
			return err;
	}
	return ret;
}

static void do_cut_program(struct simnand *s, u32 blk, u32 page, const u8 *data,
			   const u8 *oob, u32 ooblen)
{
	struct sim_cut_info *c = &s->last_cut;
	size_t i = pidx(s, blk, page);
	int partner = sim_ref_partner(page, s->cfg.ppb);

	memset(c, 0, sizeof(*c));
	c->blk = blk;
	c->page = page;
	c->op_index = s->ops;
	c->extra_page = (u32)-1;
	s->st.cuts++;

	/* target page: torn */
	s->blk[blk].next_page = page + 1;
	if (s->cfg.torn_mixed) {
		u32 r = rng_below(&s->rng, 4);

		if (r == 0) {
			s->pstate[i] = PG_ERASED;  /* looks erased, but is NOT reprogrammable */
		} else if (r == 1) {
			s->pstate[i] = PG_PROG;    /* completed just in time */
			if (data)
				memcpy(s->data + i * s->cfg.page_size, data, s->cfg.page_size);
			else
				memset(s->data + i * s->cfg.page_size, 0xff, s->cfg.page_size);
			memset(s->oob + i * s->cfg.oob_avail, 0xff, s->cfg.oob_avail);
			if (oob && ooblen)
				memcpy(s->oob + i * s->cfg.oob_avail, oob, ooblen);
		} else {
			damage(s, blk, page);
		}
	} else {
		damage(s, blk, page);
	}

	if (partner < 0) {
		c->kind = CUT_PROG_LOWER;
		s->st.cuts_lower++;
	} else {
		size_t pi = pidx(s, blk, (u32)partner);

		c->kind = CUT_PROG_UPPER;
		c->partner = (u32)partner;
		c->partner_was_prog = s->pstate[pi] == PG_PROG;
		s->st.cuts_upper++;
		if (c->partner_was_prog)
			s->st.cuts_upper_partner_prog++;
		if (!s->cfg.torn_mixed || rng_below(&s->rng, 2))
			damage(s, blk, (u32)partner);
	}

	if (s->cfg.extra_damage && page > 0 &&
	    !(s->cfg.extra_damage == 2 && blk < s->cfg.pool_blocks)) {
		/* one more programmed page of the same block, not the partner */
		u32 tries;

		for (tries = 0; tries < 16; tries++) {
			u32 q = rng_below(&s->rng, page);

			if ((int)q == partner || s->pstate[pidx(s, blk, q)] != PG_PROG)
				continue;
			damage(s, blk, q);
			s->st.extra_damaged++;
			if (blk < s->cfg.pool_blocks)
				s->st.extra_damaged_pool++;
			c->extra_page = q;
			break;
		}
	}
	s->dead = 1;
	flash_dead = 1;
	s->armed = 0;
	tracef(s, "CUT during PROG blk %u page %u (%s%s)", blk, page,
	       partner < 0 ? "lower" : "upper, partner ",
	       partner < 0 ? "" : "damaged");
}

static int cut_now(struct simnand *s, int is_prog, u32 blk, u32 page)
{
	if (!s->armed)
		return 0;
	if (s->armed == 1)
		return --s->countdown == 0;
	return is_prog && blk == s->arm_blk && page == s->arm_page;
}

static int sim_write_page(void *ctx, u32 blk, u32 page, const u8 *data,
			  const u8 *oob, u32 ooblen)
{
	struct simnand *s = ctx;
	struct sblk *b;
	size_t i;

	op_enter(s);
	if (s->dead)
		return dead_op(s);
	if (check_range(s, "program", blk, page))
		return -EINVAL;
	if (oob && ooblen > s->cfg.oob_avail) {
		violation(s, "program writes %u OOB bytes, only %u free", ooblen, s->cfg.oob_avail);
		return -EINVAL;
	}
	b = &s->blk[blk];
	if (b->bad) {
		violation(s, "program of bad block %u (page %u)", blk, page);
		return -EIO;
	}
	if (page < b->next_page) {
		violation(s, "program out of order / reprogram: blk %u page %u, but pages up to %u "
			  "already hold charge (state of page %u: %s)%s",
			  blk, page, b->next_page - 1, page,
			  s->pstate[pidx(s, blk, page)] == PG_ERASED ? "reads erased" :
			  s->pstate[pidx(s, blk, page)] == PG_PROG ? "programmed" : "damaged",
			  s->pstate[pidx(s, blk, page)] == PG_ERASED ?
			  " -- a torn or skipped page may read erased but cannot be programmed again" : "");
		return -EIO;
	}
	s->ops++;
	s->st.programs++;
	if (blk < s->cfg.pool_blocks && !sim_ref_is_lower(page, s->cfg.ppb))
		s->st.pool_upper_programs++;
	tracef(s, "PROG  blk %u page %u (%s)", blk, page,
	       sim_ref_is_lower(page, s->cfg.ppb) ? "lower" : "upper");

	if (cut_now(s, 1, blk, page)) {
		do_cut_program(s, blk, page, data, oob, ooblen);
		return -EIO;
	}
	if (b->worn_prog || rng_chance(&s->rng, s->cfg.prog_fail_rate)) {
		if (!b->worn_prog)
			s->st.prog_fail_injected++;
		b->worn_prog = b->worn_erase = 1;
		damage(s, blk, page);
		b->next_page = page + 1;
		tracef(s, "PROG  blk %u page %u FAILED (worn block)", blk, page);
		return -EIO;
	}
	i = pidx(s, blk, page);
	if (data)
		memcpy(s->data + i * s->cfg.page_size, data, s->cfg.page_size);
	else
		memset(s->data + i * s->cfg.page_size, 0xff, s->cfg.page_size);
	memset(s->oob + i * s->cfg.oob_avail, 0xff, s->cfg.oob_avail);
	if (oob && ooblen)
		memcpy(s->oob + i * s->cfg.oob_avail, oob, ooblen);
	s->pstate[i] = PG_PROG;
	b->next_page = page + 1;
	if (blk < s->cfg.pool_blocks) {
		s->have_last_pool = 1;
		s->last_pool_blk = blk;
		s->last_pool_page = page;
	}
	return 0;
}

static int sim_erase_block(void *ctx, u32 blk)
{
	struct simnand *s = ctx;
	struct sblk *b;
	u32 p;

	op_enter(s);
	if (s->dead)
		return dead_op(s);
	if (check_range(s, "erase", blk, 0))
		return -EINVAL;
	b = &s->blk[blk];
	if (b->bad) {
		violation(s, "erase of bad block %u", blk);
		return -EIO;
	}
	s->ops++;
	s->st.erases++;
	tracef(s, "ERASE blk %u", blk);

	if (cut_now(s, 0, blk, 0)) {
		struct sim_cut_info *c = &s->last_cut;

		memset(c, 0, sizeof(*c));
		c->kind = CUT_ERASE;
		c->blk = blk;
		c->op_index = s->ops;
		c->extra_page = (u32)-1;
		s->st.cuts++;
		s->st.cuts_erase++;
		partial_erase(s, blk);
		s->dead = 1;
		flash_dead = 1;
		s->armed = 0;
		tracef(s, "CUT during ERASE blk %u (next_page now %u)", blk, b->next_page);
		return -EIO;
	}
	if (b->worn_erase || rng_chance(&s->rng, s->cfg.erase_fail_rate)) {
		if (!b->worn_erase)
			s->st.erase_fail_injected++;
		b->worn_prog = b->worn_erase = 1;
		partial_erase(s, blk);
		tracef(s, "ERASE blk %u FAILED (worn block)", blk);
		return -EIO;
	}
	for (p = 0; p < s->cfg.ppb; p++)
		s->pstate[pidx(s, blk, p)] = PG_ERASED;
	b->next_page = 0;
	b->erase_count++;
	return 0;
}

static int sim_block_isbad(void *ctx, u32 blk)
{
	struct simnand *s = ctx;

	op_enter(s);
	if (s->dead)
		return dead_op(s);
	if (check_range(s, "isbad", blk, 0))
		return -EINVAL;
	s->st.isbad++;
	return s->blk[blk].bad ? 1 : 0;
}

static int sim_block_markbad(void *ctx, u32 blk)
{
	struct simnand *s = ctx;

	op_enter(s);
	if (s->dead)
		return dead_op(s);
	if (check_range(s, "markbad", blk, 0))
		return -EINVAL;
	s->st.markbad++;
	tracef(s, "MARKBAD blk %u", blk);
	s->blk[blk].bad = 1;
	return 0;
}

const struct mg_lower_ops sim_lower_ops = {
	.read_page = sim_read_page,
	.write_page = sim_write_page,
	.erase_block = sim_erase_block,
	.block_isbad = sim_block_isbad,
	.block_markbad = sim_block_markbad,
	.read_pages = sim_read_pages,
};

/* the same device without the optional multi-page read */
const struct mg_lower_ops sim_lower_ops_paged = {
	.read_page = sim_read_page,
	.write_page = sim_write_page,
	.erase_block = sim_erase_block,
	.block_isbad = sim_block_isbad,
	.block_markbad = sim_block_markbad,
};

/* ---------- lifecycle ---------- */

void sim_cfg_defaults(struct sim_cfg *c)
{
	memset(c, 0, sizeof(*c));
	c->nblocks = 96;
	c->ppb = 256;
	c->page_size = 2048;
	c->oob_avail = 30;
	c->seed = 1;
}

struct simnand *sim_create(const struct sim_cfg *cfg)
{
	struct simnand *s = calloc(1, sizeof(*s));
	u32 n;

	if (!s)
		return NULL;
	if (cfg->ppb < 4 || cfg->page_size % 8 || cfg->nblocks == 0) {
		fprintf(stderr, "simnand: bad geometry\n");
		free(s);
		return NULL;
	}
	s->cfg = *cfg;
	s->npages = (size_t)cfg->nblocks * cfg->ppb;
	s->data = malloc(s->npages * cfg->page_size);
	s->oob = malloc(s->npages * (cfg->oob_avail ? cfg->oob_avail : 1));
	s->pstate = calloc(s->npages, 1);
	s->blk = calloc(cfg->nblocks, sizeof(*s->blk));
	if (!s->data || !s->oob || !s->pstate || !s->blk) {
		sim_destroy(s);
		return NULL;
	}
	memset(s->data, 0xff, s->npages * cfg->page_size);
	memset(s->oob, 0xff, s->npages * (cfg->oob_avail ? cfg->oob_avail : 1));
	rng_seed(&s->rng, cfg->seed, 0x51A4);
	for (n = 0; n < cfg->factory_bad && cfg->factory_bad_from < cfg->nblocks; ) {
		u32 b = cfg->factory_bad_from +
			rng_below(&s->rng, cfg->nblocks - cfg->factory_bad_from);

		if (s->blk[b].bad)
			continue;
		s->blk[b].bad = 1;
		n++;
	}
	return s;
}

void sim_destroy(struct simnand *s)
{
	if (!s)
		return;
	free(s->data);
	free(s->oob);
	free(s->pstate);
	free(s->blk);
	free(s);
}

void sim_restore(struct simnand *dst, const struct simnand *src)
{
	u8 *data = dst->data, *oob = dst->oob, *pstate = dst->pstate;
	struct sblk *blk = dst->blk;
	FILE *trace = dst->trace;
	uint64_t trace_from = dst->trace_from;

	memcpy(data, src->data, src->npages * src->cfg.page_size);
	memcpy(oob, src->oob, src->npages * (src->cfg.oob_avail ? src->cfg.oob_avail : 1));
	memcpy(pstate, src->pstate, src->npages);
	memcpy(blk, src->blk, src->cfg.nblocks * sizeof(*blk));
	*dst = *src;
	dst->data = data;
	dst->oob = oob;
	dst->pstate = pstate;
	dst->blk = blk;
	dst->trace = trace;
	dst->trace_from = trace_from;
}

struct simnand *sim_clone(const struct simnand *src)
{
	struct simnand *s = sim_create(&src->cfg);

	if (s)
		sim_restore(s, src);
	return s;
}

const struct sim_cfg *sim_get_cfg(const struct simnand *s) { return &s->cfg; }

/* ---------- cut control ---------- */

void sim_arm_countdown(struct simnand *s, uint64_t n)
{
	s->armed = n ? 1 : 0;
	s->countdown = n;
}

void sim_arm_at_page(struct simnand *s, u32 blk, u32 page)
{
	s->armed = 2;
	s->arm_blk = blk;
	s->arm_page = page;
}

void sim_disarm(struct simnand *s) { s->armed = 0; }
int sim_armed(const struct simnand *s) { return s->armed; }
int sim_is_dead(const struct simnand *s) { return s->dead; }

void sim_power_on(struct simnand *s)
{
	s->dead = 0;
	flash_dead = 0;
	s->st.ops_after_death = 0;
}

const struct sim_cut_info *sim_last_cut(const struct simnand *s) { return &s->last_cut; }
uint64_t sim_op_index(const struct simnand *s) { return s->ops; }
uint64_t sim_io_count(const struct simnand *s) { return s->io; }
int sim_violations(const struct simnand *s) { return s->nviol; }
const char *sim_violation_msg(const struct simnand *s) { return s->viol; }

/* ---------- backdoors ---------- */

int sim_page_state(const struct simnand *s, u32 blk, u32 page)
{
	return s->pstate[pidx(s, blk, page)];
}

u8 *sim_page_data(struct simnand *s, u32 blk, u32 page)
{
	return s->data + pidx(s, blk, page) * s->cfg.page_size;
}

u8 *sim_page_oob(struct simnand *s, u32 blk, u32 page)
{
	return s->oob + pidx(s, blk, page) * s->cfg.oob_avail;
}

void sim_damage_page(struct simnand *s, u32 blk, u32 page)
{
	damage(s, blk, page);
	if (page + 1 > s->blk[blk].next_page)
		s->blk[blk].next_page = page + 1;
}

void sim_set_worn(struct simnand *s, u32 blk, int erase_fails, int prog_fails)
{
	s->blk[blk].worn_erase = !!erase_fails;
	s->blk[blk].worn_prog = !!prog_fails;
}

void sim_set_bad(struct simnand *s, u32 blk) { s->blk[blk].bad = 1; }
int sim_block_bad(const struct simnand *s, u32 blk) { return s->blk[blk].bad; }
u32 sim_block_next_page(const struct simnand *s, u32 blk) { return s->blk[blk].next_page; }

int sim_last_program_below(const struct simnand *s, u32 blk_limit, u32 *blk, u32 *page)
{
	if (!s->have_last_pool || s->last_pool_blk >= blk_limit)
		return -1;
	*blk = s->last_pool_blk;
	*page = s->last_pool_page;
	return 0;
}

void sim_get_stats(const struct simnand *s, struct sim_stats *st) { *st = s->st; }

void sim_set_trace(struct simnand *s, FILE *f, uint64_t from_op)
{
	s->trace = f;
	s->trace_from = from_op;
}

/* ---------- core log hook (see simlog.h) ---------- */

long mg_sim_log_limit = 3;
unsigned long long mg_sim_log_count[5];
unsigned long long mg_sim_log_dead;
static const char *const lvl_names[5] = { "err", "warn", "notice", "info", "debug" };

void mg_sim_log(const char *lvl, const char *fmt, ...)
{
	va_list ap;
	int i;

	/*
	 * After a cut every flash op fails until the harness reboots, and the
	 * core's error paths run to completion (README, "Power cut"). On a
	 * real device that code never runs: the power is off. Its messages
	 * are counted apart and only printed with --core-log.
	 */
	if (flash_dead) {
		mg_sim_log_dead++;
		if (mg_sim_log_limit >= 0)
			return;
	}
	for (i = 0; i < 4; i++)
		if (!strcmp(lvl, lvl_names[i]))
			break;
	if (!flash_dead)
		mg_sim_log_count[i]++;
	if (mg_sim_log_limit >= 0 && mg_sim_log_count[i] > (unsigned long long)mg_sim_log_limit)
		return;
	fprintf(stderr, "core[%s]: ", lvl);
	va_start(ap, fmt);
	vfprintf(stderr, fmt, ap);
	va_end(ap);
	if (mg_sim_log_limit >= 0 && mg_sim_log_count[i] == (unsigned long long)mg_sim_log_limit)
		fprintf(stderr, "core[%s]: (further %s messages counted, not printed)\n", lvl, lvl);
}

/* ---------- core allocation hook (see simlog.h) ---------- */

struct mg_sim_alloc_stats mg_sim_alloc;

/* size header in front of every block; 16 bytes keep malloc's alignment */
#define ALLOC_HDR 16

void *mg_sim_malloc(size_t size)
{
	struct mg_sim_alloc_stats *a = &mg_sim_alloc;
	unsigned char *p = malloc(size + ALLOC_HDR);

	if (!p)
		return NULL;
	memcpy(p, &size, sizeof(size));
	a->calls++;
	a->live_bytes += size;
	if (++a->live > a->peak_live)
		a->peak_live = a->live;
	if (a->live_bytes > a->peak_bytes)
		a->peak_bytes = a->live_bytes;
	return p + ALLOC_HDR;
}

void mg_sim_free(void *ptr)
{
	unsigned char *p = ptr;
	size_t size;

	if (!p)
		return;
	p -= ALLOC_HDR;
	memcpy(&size, p, sizeof(size));
	mg_sim_alloc.live--;
	mg_sim_alloc.live_bytes -= size;
	free(p);
}

void mg_sim_log_summary(void *file)
{
	fprintf((FILE *)file, "core log lines     : err %llu, warn %llu, notice %llu, info %llu "
		"(plus %llu while the flash was dead after a cut)\n",
		mg_sim_log_count[0], mg_sim_log_count[1], mg_sim_log_count[2], mg_sim_log_count[3],
		mg_sim_log_dead);
}
