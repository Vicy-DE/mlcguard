// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Directed tests for the mlcguard core (see README.md).
 *
 *   ./tests-real            run all
 *   ./tests-real NAME...    run only the named tests (substring match)
 *   ./tests-real -l         list tests
 *
 * Exit status 0 only if every check passed. "WARN" lines are observations
 * that do not fail the run (contract questions, see README).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include "mlcguard_core.h"
#include "simnand.h"
#include "workload.h"
#include "prng.h"

#ifndef GUARD_NAME
#define GUARD_NAME "unknown"
#endif

static int t_checks_failed, t_warns;
static const char *t_cur;

#define CHECK(cond, ...) do { \
	if (!(cond)) { \
		t_checks_failed++; \
		if (t_checks_failed <= 40) { \
			printf("    CHECK FAILED %s:%d: ", __FILE__, __LINE__); \
			printf(__VA_ARGS__); \
			printf("\n"); \
		} \
	} \
} while (0)

#define WARN(...) do { t_warns++; printf("    WARN: "); printf(__VA_ARGS__); printf("\n"); } while (0)
#define INFO(...) do { printf("    info: "); printf(__VA_ARGS__); printf("\n"); } while (0)

/* ---------------- environment ---------------- */

struct tenv {
	struct sim_cfg sc;
	struct mg_geometry geo;
	struct mg_params par;
	struct simnand *sim;
	struct mg_dev *dev;
	struct workload wl;
	u32 pool, ppb, ps;
	uint64_t seed;
};

static void env_cfg(struct tenv *e, u32 nblocks, u32 ppb, u32 ps, u32 pool, u32 maxp, uint64_t seed)
{
	memset(e, 0, sizeof(*e));
	sim_cfg_defaults(&e->sc);
	e->sc.nblocks = nblocks;
	e->sc.ppb = ppb;
	e->sc.page_size = ps;
	e->sc.oob_avail = 30;
	e->sc.seed = seed;
	e->sc.pool_blocks = pool;
	e->geo.nblocks = nblocks;
	e->geo.pages_per_block = ppb;
	e->geo.page_size = ps;
	e->geo.oob_avail = 30;
	e->par.pool_blocks = pool;
	e->par.max_patches = maxp;
	e->par.cache_pages = 8;
	e->par.passthrough = 0;
	e->pool = pool;
	e->ppb = ppb;
	e->ps = ps;
	e->seed = seed;
}

static int env_attach(struct tenv *e)
{
	int rc = mg_attach(&e->dev, &e->geo, &e->par, &sim_lower_ops, e->sim);

	if (rc || sim_is_dead(e->sim)) {
		if (rc == 0 && e->dev)
			mg_detach(e->dev);
		e->dev = NULL;
		return rc ? rc : -EIO;
	}
	wl_set_dev(&e->wl, e->dev);
	return 0;
}

/* create flash (with an optional hook to modify it first), attach, init workload */
static int env_start2(struct tenv *e, void (*prep)(struct simnand *, void *), void *arg)
{
	struct wl_cfg c;
	int rc;

	e->sim = sim_create(&e->sc);
	if (!e->sim)
		return -ENOMEM;
	if (prep)
		prep(e->sim, arg);
	rc = mg_attach(&e->dev, &e->geo, &e->par, &sim_lower_ops, e->sim);
	if (rc) {
		e->dev = NULL;
		return rc;
	}
	wl_cfg_defaults(&c);
	c.seed = e->seed;
	c.max_fail_print = 10;
	if (wl_init(&e->wl, &c, e->sim, mg_exposed_blocks(e->dev), e->ppb, e->ps))
		return -ENOMEM;
	wl_set_dev(&e->wl, e->dev);
	wl_scan_bad(&e->wl);
	e->wl.ctx = t_cur;
	return 0;
}

static int env_start(struct tenv *e)
{
	return env_start2(e, NULL, NULL);
}

static void env_detach(struct tenv *e)
{
	uint64_t io0;

	if (!e->dev)
		return;
	io0 = sim_io_count(e->sim);
	mg_detach(e->dev);
	CHECK(sim_io_count(e->sim) == io0, "mg_detach performed flash I/O");
	e->dev = NULL;
}

/* power cycle; after_cut selects how the workload's RAM state is rebuilt */
static int env_reboot(struct tenv *e, int after_cut)
{
	int rc;

	env_detach(e);
	sim_power_on(e->sim);
	if (after_cut)
		wl_after_cut(&e->wl);
	else
		wl_after_clean_reboot(&e->wl);
	rc = env_attach(e);
	CHECK(rc == 0, "mg_attach after reboot failed: %d", rc);
	return rc;
}

static uint64_t env_verify(struct tenv *e, int check_free)
{
	if (!e->dev)
		return 0;
	return wl_verify(&e->wl, check_free);
}

static void env_free(struct tenv *e)
{
	if (e->dev)
		mg_detach(e->dev);
	e->dev = NULL;
	wl_free(&e->wl);
	sim_destroy(e->sim);
	e->sim = NULL;
}

static void env_stats(struct tenv *e, struct mg_stats *s)
{
	memset(s, 0, sizeof(*s));
	if (e->dev)
		mg_get_stats(e->dev, s);
}

static int first_free(struct tenv *e)
{
	u32 b;

	for (b = 0; b < e->wl.nexp; b++)
		if (e->wl.blk[b].state == WB_FREE)
			return (int)b;
	return -1;
}

/* erase every full/dirty block that is not pinned */
static void recycle(struct tenv *e)
{
	u32 b;

	for (b = 0; b < e->wl.nexp && !sim_is_dead(e->sim); b++)
		if ((e->wl.blk[b].state == WB_FULL || e->wl.blk[b].state == WB_DIRTY) &&
		    !e->wl.blk[b].pinned)
			wl_erase(&e->wl, b);
}

/* open a free block and acknowledge pages [0, upto) in chunks of 1..maxchunk */
static int fill_block(struct tenv *e, u32 upto, u32 maxchunk, struct rng *r)
{
	int b = first_free(e);

	if (b < 0) {
		recycle(e);
		b = first_free(e);
	}
	if (b < 0)
		return -1;
	wl_open_block(&e->wl, (u32)b);
	while (e->wl.blk[b].next < upto) {
		u32 n = 1 + rng_below(r, maxchunk);

		if (n > upto - e->wl.blk[b].next)
			n = upto - e->wl.blk[b].next;
		if (wl_write_pages(&e->wl, (u32)b, n))
			return -1;
	}
	return b;
}

static int run_steps(struct tenv *e, uint64_t n)
{
	uint64_t i;

	for (i = 0; i < n && !sim_is_dead(e->sim) && !sim_violations(e->sim); i++)
		wl_step(&e->wl);
	return sim_is_dead(e->sim);
}

/* ---------------- snapshots (flash + ledger; guard must be detached) ---------------- */

struct snap {
	struct simnand *sim;
	struct workload wl;
};

static void snap_take(struct snap *s, struct tenv *e)
{
	s->sim = sim_clone(e->sim);
	wl_init(&s->wl, &e->wl.cfg, s->sim, e->wl.nexp, e->wl.ppb, e->wl.page_size);
	wl_copy_state(&s->wl, &e->wl);
}

static void snap_restore(struct tenv *e, struct snap *s)
{
	if (e->dev)
		mg_detach(e->dev);
	e->dev = NULL;
	sim_restore(e->sim, s->sim);
	wl_copy_state(&e->wl, &s->wl);
}

static void snap_free(struct snap *s)
{
	wl_free(&s->wl);
	sim_destroy(s->sim);
}

/* ---------------- cut sweeps ---------------- */

typedef void (*sweep_fn)(struct tenv *e, void *arg); /* attach + actions; stop when dead */

/* after a cut: optionally cut again during the next attach (nested_k), then
 * attach cleanly, verify, scrub, verify. Returns failures. */
static uint64_t recover_and_verify(struct tenv *e, u32 nested_k, const char *what, u64 k)
{
	uint64_t f = 0;
	int rc;

	env_detach(e);
	sim_power_on(e->sim);
	wl_after_cut(&e->wl);
	if (nested_k) {
		sim_arm_countdown(e->sim, nested_k);
		rc = env_attach(e);
		sim_disarm(e->sim);
		if (sim_is_dead(e->sim)) {
			env_detach(e);
			sim_power_on(e->sim);
		} else if (rc == 0) {
			env_detach(e);   /* attach completed before the nested cut */
		}
	}
	rc = env_attach(e);
	CHECK(rc == 0, "%s: attach after cut at op %llu (nested %u) failed: %d", what,
	      (unsigned long long)k, nested_k, rc);
	if (rc)
		return 1;
	f += env_verify(e, 1);
	if (e->wl.cfg.scrub) {
		wl_run_scrubs(&e->wl);
		f += env_verify(e, 1);
	}
	CHECK(f == 0, "%s: %llu failures after cut at op %llu (nested %u)", what,
	      (unsigned long long)f, (unsigned long long)k, nested_k);
	CHECK(!sim_violations(e->sim), "%s: NAND violation: %s", what, sim_violation_msg(e->sim));
	env_detach(e);
	return f;
}

/* e must be detached. Sweeps a cut over ops [k_lo, k_hi] (1-based, 0 = all) of fn. */
static uint64_t sweep(struct tenv *e, const char *what, sweep_fn fn, void *arg,
		      uint64_t k_lo, uint64_t k_hi, u32 nested_max, uint64_t *nops)
{
	struct snap s;
	uint64_t K, k, f = 0, ops0;
	u32 j;

	snap_take(&s, e);
	snap_restore(e, &s);
	ops0 = sim_op_index(e->sim);
	fn(e, arg);
	K = sim_op_index(e->sim) - ops0;
	env_detach(e);
	if (nops)
		*nops = K;
	if (!k_lo)
		k_lo = 1;
	if (!k_hi || k_hi > K)
		k_hi = K;
	for (k = k_lo; k <= k_hi; k++) {
		for (j = 0; j <= nested_max; j++) {
			snap_restore(e, &s);
			sim_arm_countdown(e->sim, k);
			fn(e, arg);
			sim_disarm(e->sim);
			if (!sim_is_dead(e->sim)) {
				env_detach(e);
				continue;   /* non-deterministic op count; nothing cut */
			}
			f += recover_and_verify(e, j, what, k);
			if (sim_violations(e->sim))
				goto out;
		}
	}
out:
	snap_restore(e, &s);
	snap_free(&s);
	return f;
}

/* ================================================================ */
/*                              tests                               */
/* ================================================================ */

static void t_pairing(void)
{
	static const u32 sizes[] = { 8, 64, 256 };
	u32 si;

	for (si = 0; si < 3; si++) {
		u32 ppb = sizes[si], p, nl = 0, nu = 0;
		u8 seen[256] = { 0 };

		for (p = 0; p < ppb; p++) {
			int il = !!mg_page_is_lower(p, ppb), ref = sim_ref_is_lower(p, ppb);
			int part = mg_partner_lower(p, ppb), refp = sim_ref_partner(p, ppb);

			CHECK(il == ref, "ppb %u page %u: mg_page_is_lower=%d, expected %d", ppb, p, il, ref);
			CHECK(part == refp, "ppb %u page %u: mg_partner_lower=%d, expected %d", ppb, p, part, refp);
			if (ref) {
				nl++;
				continue;
			}
			nu++;
			if (part < 0 || (u32)part >= p) {
				CHECK(0, "ppb %u upper %u: partner %d not below it", ppb, p, part);
				continue;
			}
			CHECK(sim_ref_is_lower((u32)part, ppb), "ppb %u upper %u: partner %d is not a lower page",
			      ppb, p, part);
			CHECK(!seen[part], "ppb %u: lower page %d is partner of two upper pages", ppb, part);
			seen[part] = 1;
		}
		CHECK(nl == ppb / 2 && nu == ppb / 2, "ppb %u: %u lower / %u upper pages", ppb, nl, nu);
		for (p = 0; p < ppb; p++)
			if (sim_ref_is_lower(p, ppb))
				CHECK(seen[p], "ppb %u: lower page %u has no upper partner", ppb, p);
	}
}

/* basic protection: cut during the program of every upper page of a block */
static void t_cut_every_upper(void)
{
	struct tenv e;
	struct rng r;
	u32 u, variant;
	uint64_t total_patches = 0;

	env_cfg(&e, 40, 64, 512, 4, 32, 11);
	CHECK(env_start(&e) == 0, "attach on blank flash");
	if (!e.dev)
		goto out;
	rng_seed(&r, 11, 1);
	for (variant = 0; variant < 2; variant++) {
		for (u = 2; u < e.ppb; u++) {
			int b, part = sim_ref_partner(u, e.ppb), rc;
			u8 *buf = malloc(3 * e.ps), *exp = malloc(e.ps);
			struct mg_stats ms;
			uint64_t f;

			if (part < 0 || (variant == 1 && u < 4)) {
				free(buf);
				free(exp);
				continue;
			}
			/* variant 0: page u written alone; 1: u in the middle of a 3-page call */
			b = fill_block(&e, variant ? u - 1 : u, 3, &r);
			CHECK(b >= 0, "fill_block");
			if (b < 0) {
				free(buf);
				free(exp);
				break;
			}
			sim_arm_at_page(e.sim, e.pool + (u32)b, u);
			wl_write_pages(&e.wl, (u32)b, variant ? 3 : 1);
			sim_disarm(e.sim);
			CHECK(sim_is_dead(e.sim), "upper page %u: cut did not happen", u);
			env_reboot(&e, 1);
			if (!e.dev) {
				free(buf);
				free(exp);
				break;
			}
			env_stats(&e, &ms);
			total_patches += ms.patches_created;
			f = env_verify(&e, 1);
			CHECK(f == 0, "variant %u: upper page %u cut: %llu acknowledged pages lost (partner %d)",
			      variant, u, (unsigned long long)f, part);
			/* the partner must be served from the backup and flagged -EUCLEAN */
			rc = mg_read(e.dev, wl_off(&e.wl, (u32)b, (u32)part), e.ps, buf);
			wl_gen_page(&e.wl, e.wl.tok[(size_t)b * e.ppb + (u32)part], exp);
			CHECK(rc == -EUCLEAN, "upper %u: read of damaged partner %d returned %d, expected -EUCLEAN",
			      u, part, rc);
			CHECK(!memcmp(buf, exp, e.ps), "upper %u: partner %d content wrong", u, part);
			/* unaligned read across the patched page */
			if ((u32)part >= 1) {
				rc = mg_read(e.dev, wl_off(&e.wl, (u32)b, (u32)part - 1) + 100, 2 * e.ps - 50, buf);
				CHECK(rc == -EUCLEAN, "upper %u: unaligned read across patched page returned %d", u, rc);
				CHECK(!memcmp(buf + e.ps - 100, exp, e.ps - 50),
				      "upper %u: unaligned read across patched page: wrong bytes", u);
			}
			/* UBI scrubs: copy + erase; then nothing stale may remain */
			wl_run_scrubs(&e.wl);
			f = env_verify(&e, 1);
			CHECK(f == 0, "upper %u: failures after scrub", u);
			recycle(&e);
			env_reboot(&e, 0);
			f = env_verify(&e, 1);
			CHECK(f == 0, "upper %u: failures after scrub + erase + reboot", u);
			free(buf);
			free(exp);
			if (sim_violations(e.sim))
				break;
		}
	}
	CHECK(total_patches > 0, "no patches were ever created");
	CHECK(!sim_violations(e.sim), "NAND violation: %s", sim_violation_msg(e.sim));
	INFO("patches created over all cuts: %llu", (unsigned long long)total_patches);
out:
	env_free(&e);
}

/* ---- sweep: every op of attach + one upper-page write ---- */
struct upw_arg { u32 blk, n; };

static void fn_attach_write(struct tenv *e, void *a)
{
	struct upw_arg *x = a;

	if (env_attach(e))
		return;
	if (sim_is_dead(e->sim))
		return;
	wl_write_pages(&e->wl, x->blk, x->n);
}

static void t_cut_sweep_write(void)
{
	struct tenv e;
	struct rng r;
	static const u32 pages[] = { 2, 4, 5, 10, 31, 62, 63 };
	u32 i;
	uint64_t f = 0, nops;

	env_cfg(&e, 40, 64, 512, 4, 32, 12);
	CHECK(env_start(&e) == 0, "attach");
	if (!e.dev)
		goto out;
	rng_seed(&r, 12, 1);
	for (i = 0; i < sizeof(pages) / sizeof(pages[0]); i++) {
		struct upw_arg a;
		int b = fill_block(&e, pages[i], 4, &r);

		if (b < 0)
			break;
		env_detach(&e);
		a.blk = (u32)b;
		a.n = pages[i] + 2 <= e.ppb ? 2 : 1;
		f += sweep(&e, "attach+write", fn_attach_write, &a, 0, 0, 2, &nops);
		INFO("write of pages %u..%u: %llu flash ops incl. attach swept (x3 nested)", pages[i],
		     pages[i] + a.n - 1, (unsigned long long)nops);
		env_attach(&e);
		if (!e.dev)
			break;
		recycle(&e);
	}
	CHECK(f == 0, "%llu failures over the sweep", (unsigned long long)f);
out:
	env_free(&e);
}

/* ---- record corruption ---- */
static void t_record_corruption(void)
{
	struct tenv e;
	struct snap s;
	struct rng r;
	struct mg_stats ms;
	u32 trial, warn_data = 0, attach_fail = 0;
	uint64_t f_total = 0;

	env_cfg(&e, 40, 64, 512, 4, 32, 13);
	CHECK(env_start(&e) == 0, "attach");
	if (!e.dev)
		goto out;
	rng_seed(&r, 13, 1);
	run_steps(&e, 600);
	env_stats(&e, &ms);
	INFO("backups before corruption: %llu", (unsigned long long)ms.backups);
	CHECK(ms.backups > 0, "no backup records to corrupt");
	env_detach(&e);
	snap_take(&s, &e);
	for (trial = 0; trial < 400; trial++) {
		u32 mode = trial % 5, pb, pp, nflip, i;
		int rc;
		uint64_t f;

		snap_restore(&e, &s);
		if (mode >= 2) {
			if (sim_last_program_below(e.sim, e.pool, &pb, &pp))
				continue;
		} else {
			u32 tries = 0;

			do {
				pb = rng_below(&r, e.pool);
				pp = rng_below(&r, e.ppb);
			} while (sim_page_state(e.sim, pb, pp) != PG_PROG && ++tries < 10000);
			if (sim_page_state(e.sim, pb, pp) != PG_PROG)
				continue;
		}
		nflip = 1 + rng_below(&r, 4);
		switch (mode) {
		case 0:   /* random record: header bytes in OOB */
		case 2:   /* newest record: header bytes in OOB */
			for (i = 0; i < nflip; i++)
				sim_page_oob(e.sim, pb, pp)[rng_below(&r, 24)] ^= (u8)(1 + rng_below(&r, 255));
			break;
		case 1:   /* random record uncorrectable */
		case 3:   /* newest record uncorrectable */
			sim_damage_page(e.sim, pb, pp);
			break;
		case 4:   /* newest record: data bytes flipped, OOB intact (ECC would normally catch this) */
			for (i = 0; i < nflip; i++)
				sim_page_data(e.sim, pb, pp)[rng_below(&r, e.ps)] ^= (u8)(1 + rng_below(&r, 255));
			break;
		}
		rc = env_attach(&e);
		if (rc) {
			attach_fail++;
			CHECK(0, "trial %u mode %u: attach failed (%d) with corrupted pool page %u/%u", trial,
			      mode, rc, pb, pp);
			continue;
		}
		f = env_verify(&e, 1);
		wl_run_scrubs(&e.wl);
		f += env_verify(&e, 1);
		/* keep going: more writes after the corrupted record must not violate NAND rules */
		run_steps(&e, 200);
		env_reboot(&e, 0);
		f += env_verify(&e, 1);
		if (mode == 4) {
			if (f)
				warn_data++;
		} else {
			f_total += f;
			CHECK(f == 0, "trial %u mode %u (pool page %u/%u): %llu failures", trial, mode, pb, pp,
			      (unsigned long long)f);
		}
		CHECK(!sim_violations(e.sim), "trial %u mode %u: NAND violation: %s", trial, mode,
		      sim_violation_msg(e.sim));
		env_detach(&e);
		if (sim_violations(e.sim))
			break;
	}
	if (warn_data)
		WARN("%u/80 trials: a data-only flip in the newest record was served as a patch "
		     "(record CRC does not cover the data?). Only reachable if ECC miscorrects.", warn_data);
	snap_free(&s);
out:
	env_free(&e);
}

/* ---- pool wraparound with live patches ---- */
static void t_pool_wrap_live(void)
{
	struct tenv e;
	struct rng r;
	struct mg_stats ms;
	uint64_t f = 0, pool_erases = 0, created = 0;
	u32 i, pinned = 0, b;

	env_cfg(&e, 48, 64, 512, 4, 64, 14);
	CHECK(env_start(&e) == 0, "attach");
	if (!e.dev)
		goto out;
	e.wl.cfg.scrub = 0;       /* keep patches live: pin instead of scrubbing */
	rng_seed(&r, 14, 1);
	for (i = 0; i < 12; i++) {
		run_steps(&e, 50 + rng_below(&r, 300));
		/* cut at the next upper-page program of some open block */
		sim_arm_countdown(e.sim, 1 + rng_below(&r, 300));
		while (!sim_is_dead(e.sim) && !sim_violations(e.sim))
			wl_step(&e.wl);
		env_stats(&e, &ms);
		pool_erases += ms.pool_erases;
		created += ms.patches_created;
		env_reboot(&e, 1);
		f += env_verify(&e, 1);
	}
	/* lots of traffic: several pool wraps with the patches live */
	run_steps(&e, 6000);
	env_stats(&e, &ms);
	pool_erases += ms.pool_erases;
	created += ms.patches_created;
	INFO("live patches %u, pool erases so far %llu, patches created %llu", ms.patches_live,
	     (unsigned long long)pool_erases, (unsigned long long)created);
	CHECK(pool_erases >= 3 * e.pool, "pool wrapped only %llu erases", (unsigned long long)pool_erases);
	CHECK(ms.patches_live > 0, "no live patches during the wrap test");
	env_reboot(&e, 0);
	f += env_verify(&e, 1);
	CHECK(f == 0, "%llu failures with live patches across pool wraps", (unsigned long long)f);
	/* now scrub everything that was pinned: patches must drain */
	for (b = 0; b < e.wl.nexp; b++)
		if (e.wl.blk[b].pinned) {
			e.wl.blk[b].pinned = 0;
			e.wl.blk[b].scrub = 1;
			pinned++;
		}
	e.wl.cfg.scrub = 1;
	wl_run_scrubs(&e.wl);
	f = env_verify(&e, 1);
	wl_run_scrubs(&e.wl);
	env_reboot(&e, 0);
	f += env_verify(&e, 1);
	wl_run_scrubs(&e.wl);
	env_stats(&e, &ms);
	INFO("after scrubbing %u pinned blocks: patches_live %u", pinned, ms.patches_live);
	CHECK(ms.patches_live <= 1, "patches did not drain after scrub+erase: %u live", ms.patches_live);
	CHECK(f == 0, "%llu failures after draining", (unsigned long long)f);
	CHECK(!sim_violations(e.sim), "NAND violation: %s", sim_violation_msg(e.sim));
out:
	env_free(&e);
}

/* ---- max_patches overflow -> read-only, reads still work ---- */
static void t_max_patches_ro(void)
{
	struct tenv e;
	struct rng r;
	struct mg_stats ms;
	uint64_t f = 0;
	u32 i, ro_at = 0;
	int rc, b;

	env_cfg(&e, 48, 64, 512, 4, 3, 15);
	CHECK(env_start(&e) == 0, "attach");
	if (!e.dev)
		goto out;
	e.wl.cfg.scrub = 0;
	rng_seed(&r, 15, 1);
	for (i = 0; i < 12; i++) {
		b = fill_block(&e, 10, 3, &r);
		if (b < 0)
			break;
		sim_arm_at_page(e.sim, e.pool + (u32)b, 10);   /* upper, partner 7 */
		rc = wl_write_pages(&e.wl, (u32)b, 1);
		sim_disarm(e.sim);
		if (!sim_is_dead(e.sim)) {
			CHECK(rc == -EROFS, "cycle %u: write neither cut nor -EROFS: %d", i, rc);
			ro_at = i;
			break;
		}
		if (env_reboot(&e, 1))
			break;
		f += env_verify(&e, 0);
		env_stats(&e, &ms);
		if (ms.readonly) {
			ro_at = i + 1;
			break;
		}
	}
	env_stats(&e, &ms);
	INFO("readonly=%u after %u patch-creating cuts (max_patches 3), patches_live %u", ms.readonly,
	     ro_at, ms.patches_live);
	CHECK(ms.readonly, "guard never went read-only with max_patches=3");
	CHECK(f == 0, "%llu failures before read-only", (unsigned long long)f);
	if (e.dev && ms.readonly) {
		u8 *buf = calloc(1, e.ps);
		int fb = first_free(&e);
		uint64_t ops0 = sim_op_index(e.sim);

		if (fb >= 0) {
			rc = mg_write(e.dev, wl_off(&e.wl, (u32)fb, 0), e.ps, buf);
			CHECK(rc == -EROFS, "mg_write in read-only mode returned %d, expected -EROFS", rc);
		}
		CHECK(sim_op_index(e.sim) == ops0, "read-only guard still programmed/erased flash");
		f = env_verify(&e, 0);
		CHECK(f == 0, "%llu failures reading in read-only mode", (unsigned long long)f);
		rc = mg_erase(e.dev, (u32)(fb >= 0 ? fb : 0));
		INFO("mg_erase in read-only mode returned %d", rc);
		env_reboot(&e, 0);
		env_stats(&e, &ms);
		f = env_verify(&e, 0);
		CHECK(f == 0, "%llu failures after re-attach in read-only state", (unsigned long long)f);
		INFO("after re-attach: readonly=%u patches_live=%u", ms.readonly, ms.patches_live);
		free(buf);
	}
	CHECK(!sim_violations(e.sim), "NAND violation: %s", sim_violation_msg(e.sim));
out:
	env_free(&e);
}

/* ---- pool block failures ---- */
struct worn_arg { u32 blk; int erase, prog, bad; };

static void prep_worn(struct simnand *s, void *a)
{
	struct worn_arg *w = a;

	if (w->bad)
		sim_set_bad(s, w->blk);
	else
		sim_set_worn(s, w->blk, w->erase, w->prog);
}

static void pool_failure_case(const char *name, struct worn_arg *w, uint64_t seed)
{
	struct tenv e;
	struct rng r;
	struct mg_stats ms;
	uint64_t f = 0, pool_erases = 0;
	u32 i, max_bad = 0, nocut_bad = 0;
	int rc;

	env_cfg(&e, 40, 64, 512, 4, 32, seed);
	rc = env_start2(&e, prep_worn, w);
	CHECK(rc == 0, "%s: attach with failing pool block %u: %d", name, w->blk, rc);
	if (!e.dev)
		goto out;
	rng_seed(&r, seed, 1);
	/* phase 1, no cuts: the pool must wrap so the failing block is used, and
	 * the guard must retire it (only this block can fail here) */
	for (i = 0; i < 40 && !sim_violations(e.sim); i++) {
		run_steps(&e, 400);
		env_stats(&e, &ms);
		if (ms.pool_erases >= 3 * e.pool)
			break;
	}
	env_stats(&e, &ms);
	pool_erases += ms.pool_erases;
	nocut_bad = ms.pool_bad;
	CHECK(ms.pool_erases >= 2 * e.pool, "%s: pool did not wrap (%llu erases)", name,
	      (unsigned long long)ms.pool_erases);
	if (!w->bad)
		CHECK(nocut_bad == 1, "%s: without cuts pool_bad=%u, expected exactly the failing block",
		      name, nocut_bad);
	else
		CHECK(nocut_bad == 1, "%s: factory-bad pool block not counted (pool_bad=%u)", name, nocut_bad);
	env_reboot(&e, 0);
	f += env_verify(&e, 1);
	env_stats(&e, &ms);
	CHECK(ms.pool_bad >= 1, "%s: retired block forgotten after re-attach (pool_bad=%u)", name,
	      ms.pool_bad);
	/* phase 2: power cuts on top */
	for (i = 0; i < 20 && !sim_violations(e.sim); i++) {
		run_steps(&e, 400);
		sim_arm_countdown(e.sim, 1 + rng_below(&r, 200));
		while (!sim_is_dead(e.sim) && !sim_violations(e.sim))
			wl_step(&e.wl);
		if (env_reboot(&e, 1))
			break;
		f += env_verify(&e, 1);
		env_stats(&e, &ms);
		if (ms.pool_bad > max_bad)
			max_bad = ms.pool_bad;
	}
	INFO("%s: pool_bad without cuts %u (after re-attaches max %u), pool erases %llu, "
	     "write errors seen by UBI %llu, block marked bad on flash: %s",
	     name, nocut_bad, max_bad, (unsigned long long)pool_erases,
	     (unsigned long long)e.wl.c.write_errors, sim_block_bad(e.sim, w->blk) ? "yes" : "no");
	CHECK(f == 0, "%s: %llu failures", name, (unsigned long long)f);
	CHECK(!sim_violations(e.sim), "%s: NAND violation: %s", name, sim_violation_msg(e.sim));
	if (e.wl.c.write_errors)
		WARN("%s: %llu user writes failed because of the pool block (could be retried internally)",
		     name, (unsigned long long)e.wl.c.write_errors);
out:
	env_free(&e);
}

static void t_pool_erase_fail(void)
{
	struct worn_arg w = { .blk = 1, .erase = 1, .prog = 0, .bad = 0 };

	pool_failure_case("pool block 1 fails erase", &w, 16);
}

static void t_pool_prog_fail(void)
{
	struct worn_arg w = { .blk = 2, .erase = 0, .prog = 1, .bad = 0 };

	pool_failure_case("pool block 2 fails program", &w, 17);
}

static void t_pool_factory_bad(void)
{
	struct worn_arg w = { .blk = 0, .erase = 0, .prog = 0, .bad = 1 };

	pool_failure_case("pool block 0 factory-bad", &w, 18);
}

/* ---- cut during attach (double faults) and during pool advance ---- */
static void fn_attach_only(struct tenv *e, void *a)
{
	(void)a;
	env_attach(e);
}

struct adv_arg { u32 nwrites; };

/* attach, then nwrites single-page writes into consecutive free blocks */
static void fn_attach_writes(struct tenv *e, void *a)
{
	struct adv_arg *x = a;
	u32 i;
	int b = -1;

	if (env_attach(e))
		return;
	for (i = 0; i < x->nwrites && !sim_is_dead(e->sim); i++) {
		if (b < 0 || e->wl.blk[b].state != WB_OPEN) {
			b = first_free(e);
			if (b < 0)
				return;
			wl_open_block(&e->wl, (u32)b);
		}
		wl_write_pages(&e->wl, (u32)b, 1);
	}
}

static void t_cut_attach_advance(void)
{
	struct tenv e;
	struct rng r;
	struct mg_stats ms;
	struct snap s;
	uint64_t f = 0, nops, ops_before[400], ops_after[400], pe_prev = 0;
	u32 i, nadv = 0, adv_at[4];
	int b;

	env_cfg(&e, 64, 64, 512, 4, 32, 19);
	CHECK(env_start(&e) == 0, "attach");
	if (!e.dev)
		goto out;
	rng_seed(&r, 19, 1);
	e.wl.cfg.scrub = 0;
	/* (a) a pending patch, then every op of the next attach, with nested cuts */
	b = fill_block(&e, 20, 3, &r);
	sim_arm_at_page(e.sim, e.pool + (u32)b, 20);
	wl_write_pages(&e.wl, (u32)b, 1);
	sim_disarm(e.sim);
	CHECK(sim_is_dead(e.sim), "setup cut did not happen");
	env_detach(&e);
	sim_power_on(e.sim);
	wl_after_cut(&e.wl);
	f += sweep(&e, "attach", fn_attach_only, NULL, 0, 0, 3, &nops);
	INFO("attach with a pending patch performs %llu flash ops; each cut (x4 nested) recovered",
	     (unsigned long long)nops);
	if (nops == 0)
		WARN("attach after a cut did no flash I/O: the newest record is not persisted as a patch "
		     "record (design §5.1 attach step 2)");

	/* second patch, still pinned */
	env_attach(&e);
	env_verify(&e, 0);
	b = fill_block(&e, 33, 3, &r);
	sim_arm_at_page(e.sim, e.pool + (u32)b, 34);
	wl_write_pages(&e.wl, (u32)b, 1);
	sim_disarm(e.sim);
	env_detach(&e);
	sim_power_on(e.sim);
	wl_after_cut(&e.wl);
	env_attach(&e);
	f += env_verify(&e, 0);
	env_detach(&e);

	/* (b) probe where the pool head advances during single-page writes */
	snap_take(&s, &e);
	{
		struct adv_arg a = { 0 };
		uint64_t ops_start = sim_op_index(e.sim);

		env_attach(&e);
		env_stats(&e, &ms);
		pe_prev = ms.pool_erases;
		b = -1;
		for (i = 0; i < 400 && nadv < 4; i++) {
			if (b < 0 || e.wl.blk[b].state != WB_OPEN) {
				b = first_free(&e);
				if (b < 0)
					break;
				wl_open_block(&e.wl, (u32)b);
			}
			ops_before[i] = sim_op_index(e.sim) - ops_start;
			wl_write_pages(&e.wl, (u32)b, 1);
			ops_after[i] = sim_op_index(e.sim) - ops_start;
			env_stats(&e, &ms);
			if (ms.pool_erases != pe_prev) {
				adv_at[nadv++] = i;
				pe_prev = ms.pool_erases;
			}
		}
		INFO("pool advances (pool_erases++) during writes #%u %u %u %u; live patches %u",
		     nadv > 0 ? adv_at[0] : 0, nadv > 1 ? adv_at[1] : 0, nadv > 2 ? adv_at[2] : 0,
		     nadv > 3 ? adv_at[3] : 0, ms.patches_live);
		CHECK(nadv > 0, "no pool advance observed in 400 single-page writes");
		env_detach(&e);
		snap_restore(&e, &s);
		for (i = 0; i < nadv; i++) {
			u32 w = adv_at[i];
			uint64_t lo, hi;

			/* replay attach + writes 0..w+1; cut at every op from the write
			 * before the advancing one up to just after it */
			a.nwrites = w + 2;
			lo = (w >= 1 ? ops_before[w - 1] : ops_before[w]) + 1;
			hi = ops_after[w] + 3;
			f += sweep(&e, "pool advance", fn_attach_writes, &a, lo, hi, 1, &nops);
			INFO("advance #%u: swept ops %llu..%llu of %llu (x2 nested)", i,
			     (unsigned long long)lo, (unsigned long long)hi, (unsigned long long)nops);
		}
	}
	snap_free(&s);
	CHECK(f == 0, "%llu failures", (unsigned long long)f);
out:
	env_free(&e);
}

/* ---- erase after backup: no stale patch ---- */
static void t_no_stale_patch(void)
{
	struct tenv e;
	struct rng r;
	uint64_t f;
	int b, c;
	u32 v;

	env_cfg(&e, 40, 64, 512, 4, 32, 20);
	CHECK(env_start(&e) == 0, "attach");
	if (!e.dev)
		goto out;
	rng_seed(&r, 20, 1);
	for (v = 0; v < 5; v++) {
		switch (v) {
		case 0:  /* backups of pages 0,1; erase; reboot; block must read erased; rewrite */
			b = fill_block(&e, 6, 1, &r);
			wl_erase(&e.wl, (u32)b);
			env_reboot(&e, 0);
			f = env_verify(&e, 1);
			CHECK(f == 0, "v0: erased block %d not clean after reboot", b);
			wl_open_block(&e.wl, (u32)b);
			wl_write_pages(&e.wl, (u32)b, 6);
			env_reboot(&e, 0);
			f = env_verify(&e, 1);
			CHECK(f == 0, "v0: rewritten block %d wrong after reboot", b);
			break;
		case 1:  /* backup, erase, then a cut on a lower page elsewhere */
			b = fill_block(&e, 6, 1, &r);
			wl_erase(&e.wl, (u32)b);
			c = first_free(&e);
			if (c == b) {
				wl_open_block(&e.wl, (u32)b);
				e.wl.blk[b].state = WB_FULL;
				c = first_free(&e);
			}
			wl_open_block(&e.wl, (u32)c);
			sim_arm_at_page(e.sim, e.pool + (u32)c, 0);
			wl_write_pages(&e.wl, (u32)c, 1);
			sim_disarm(e.sim);
			env_reboot(&e, 1);
			f = env_verify(&e, 1);
			CHECK(f == 0, "v1: stale data after erase + unrelated cut");
			break;
		case 2:  /* newest record = backup of page 1; erase; rewrite pages 0..1 (no backup) */
			b = fill_block(&e, 5, 1, &r);
			wl_erase(&e.wl, (u32)b);
			wl_open_block(&e.wl, (u32)b);
			wl_write_pages(&e.wl, (u32)b, 2);
			env_reboot(&e, 0);
			f = env_verify(&e, 1);
			CHECK(f == 0, "v2: old backup served after erase + rewrite");
			break;
		case 3:  /* cache: content A, erase, content B, cut on page 2 -> page 0 must be B */
			b = fill_block(&e, 2, 1, &r);
			wl_erase(&e.wl, (u32)b);
			wl_open_block(&e.wl, (u32)b);
			wl_write_pages(&e.wl, (u32)b, 2);
			sim_arm_at_page(e.sim, e.pool + (u32)b, 2);
			wl_write_pages(&e.wl, (u32)b, 1);
			sim_disarm(e.sim);
			CHECK(sim_is_dead(e.sim), "v3: cut did not happen");
			env_reboot(&e, 1);
			f = env_verify(&e, 1);
			CHECK(f == 0, "v3: stale (pre-erase) content backed up / patched");
			break;
		case 4:  /* cut during the erase itself, then reuse */
			b = fill_block(&e, 8, 2, &r);
			e.wl.blk[b].state = WB_FULL;
			sim_arm_countdown(e.sim, 1);
			wl_erase(&e.wl, (u32)b);
			sim_disarm(e.sim);
			CHECK(sim_is_dead(e.sim), "v4: erase cut did not happen");
			env_reboot(&e, 1);
			f = env_verify(&e, 1);
			wl_erase(&e.wl, (u32)b);
			wl_open_block(&e.wl, (u32)b);
			wl_write_pages(&e.wl, (u32)b, 8);
			env_reboot(&e, 0);
			f += env_verify(&e, 1);
			CHECK(f == 0, "v4: failures after interrupted erase + reuse");
			break;
		}
		wl_run_scrubs(&e.wl);
		recycle(&e);
		env_reboot(&e, 0);
		f = env_verify(&e, 1);
		CHECK(f == 0, "variant %u: failures after cleanup", v);
		CHECK(!sim_violations(e.sim), "variant %u: NAND violation: %s", v, sim_violation_msg(e.sim));
		if (!e.dev || sim_violations(e.sim))
			break;
	}
out:
	env_free(&e);
}

/* ---- damaged pool records must never resurrect a patch (gap 1) ---- */
static void t_pool_damage_sweep(void)
{
#ifndef MG_REC_MAGIC
	INFO("skipped: needs the real core's record format");
#else
	struct tenv e;
	struct snap s;
	struct rng r;
	struct mg_stats ms;
	struct mg_rec_hdr h;
	uint64_t f, w0;
	u32 head, nrec, slot, erase_slot = 0, trials = 0;
	int b, c;

	env_cfg(&e, 40, 64, 512, 4, 32, 21);
	CHECK(env_start(&e) == 0, "attach");
	if (!e.dev)
		goto out;
	e.wl.cfg.scrub = 0;
	rng_seed(&r, 21, 1);
	/* a live patch on block b: cut during upper page 10 (partner 7) */
	b = fill_block(&e, 10, 3, &r);
	sim_arm_at_page(e.sim, e.pool + (u32)b, 10);
	wl_write_pages(&e.wl, (u32)b, 1);
	sim_disarm(e.sim);
	CHECK(sim_is_dead(e.sim), "cut did not happen");
	env_reboot(&e, 1);
	env_stats(&e, &ms);
	CHECK(ms.patches_live == 1, "expected 1 live patch, got %u", ms.patches_live);
	/* behind the PATCH copy in the head: backups, ERASE(b), backups */
	c = fill_block(&e, 6, 2, &r);
	wl_erase(&e.wl, (u32)b);
	wl_write_pages(&e.wl, (u32)c, 6);
	env_stats(&e, &ms);
	head = ms.pool_head;
	CHECK(ms.patches_live == 0, "patch not dropped by the erase");
	env_detach(&e);           /* power cut while idle */

	for (nrec = 0; nrec < e.ppb / 2 &&
	     sim_page_state(e.sim, head, mg_slot_page(nrec)) != PG_ERASED; nrec++)
		if (!mg_rec_decode(sim_page_oob(e.sim, head, mg_slot_page(nrec)), NULL, e.ps, &h) &&
		    h.type == MG_REC_ERASE)
			erase_slot = nrec;
	CHECK(erase_slot && nrec > erase_slot + 1, "head: %u records, ERASE in slot %u", nrec,
	      erase_slot);
	snap_take(&s, &e);
	for (slot = 0; slot <= nrec; slot++) {
		snap_restore(&e, &s);
		if (slot < nrec) {
			sim_damage_page(e.sim, head, mg_slot_page(slot));
		} else {  /* START and ERASE: only the flash check is left */
			sim_damage_page(e.sim, head, 0);
			sim_damage_page(e.sim, head, mg_slot_page(erase_slot));
		}
		if (env_attach(&e)) {
			CHECK(0, "slot %u damaged: attach failed", slot);
			continue;
		}
		w0 = e.wl.c.fail_wrong_data;
		f = env_verify(&e, 1);
		run_steps(&e, 300);
		env_reboot(&e, 0);
		f += env_verify(&e, 1);
		CHECK(e.wl.c.fail_wrong_data == w0, "slot %u damaged: %llu pages with wrong data",
		      slot, (unsigned long long)(e.wl.c.fail_wrong_data - w0));
		CHECK(f == 0, "slot %u damaged: %llu failures", slot, (unsigned long long)f);
		CHECK(!sim_violations(e.sim), "slot %u: NAND violation: %s", slot,
		      sim_violation_msg(e.sim));
		env_detach(&e);
		trials++;
	}
	INFO("%u trials: each of %u head records damaged, then START + ERASE together", trials, nrec);
	snap_free(&s);
out:
	env_free(&e);
#endif
}

/* ---- clean reboots with mg_sync: no promotion, no growth (gap 2) ---- */
static void t_clean_reboot(void)
{
	struct tenv e;
	struct rng r;
	struct mg_stats ms;
	uint64_t f = 0, ops0;
	u32 i, max_live = 0;
	int b;

	env_cfg(&e, 40, 64, 512, 4, 32, 22);
	CHECK(env_start(&e) == 0, "attach");
	if (!e.dev)
		goto out;
	e.wl.cfg.scrub = 0;       /* nothing would drain promoted patches */
	rng_seed(&r, 22, 1);
	for (i = 0; i < 200; i++) {
		run_steps(&e, 20 + rng_below(&r, 200));
		CHECK(mg_sync(e.dev) == 0, "mg_sync failed");
		env_reboot(&e, 0);
		env_stats(&e, &ms);
		if (ms.patches_live > max_live)
			max_live = ms.patches_live;
		f += env_verify(&e, 1);
	}
	INFO("200 clean reboots with mg_sync, no scrubbing: max live patches %u", max_live);
	CHECK(max_live == 0, "clean reboots promoted backups (max %u live)", max_live);
	CHECK(f == 0, "%llu failures", (unsigned long long)f);

	/* one CLEAN record per BACKUP at most */
	b = fill_block(&e, 3, 3, &r);  /* page 2 is upper: newest record is a BACKUP */
	CHECK(b >= 0, "no free block");
	ops0 = sim_op_index(e.sim);
	mg_sync(e.dev);
	CHECK(sim_op_index(e.sim) - ops0 == 1, "mg_sync: %llu flash ops, expected 1",
	      (unsigned long long)(sim_op_index(e.sim) - ops0));
	ops0 = sim_op_index(e.sim);
	mg_sync(e.dev);
	CHECK(sim_op_index(e.sim) == ops0, "second mg_sync touched the flash");
	/* a CLEAN record does not weaken the next write's protection */
	if (b >= 0) {
		wl_write_pages(&e.wl, (u32)b, 2);
		sim_arm_at_page(e.sim, e.pool + (u32)b, 6);   /* upper, partner 3 */
		wl_write_pages(&e.wl, (u32)b, 2);
		sim_disarm(e.sim);
		CHECK(sim_is_dead(e.sim), "cut did not happen");
		env_reboot(&e, 1);
		f = env_verify(&e, 1);
		CHECK(f == 0, "cut after a CLEAN record: %llu failures", (unsigned long long)f);
	}
	CHECK(!sim_violations(e.sim), "NAND violation: %s", sim_violation_msg(e.sim));
out:
	env_free(&e);
}

/* ---- patch limit: writes refused, erases drain it, then writes again (gap 2) ---- */
static void t_patch_limit_recovers(void)
{
	struct tenv e;
	struct rng r;
	struct mg_stats ms;
	uint64_t f = 0, ops0;
	u32 i, b, drained = 0;
	int rc, fb;

	env_cfg(&e, 48, 64, 512, 4, 3, 23);
	CHECK(env_start(&e) == 0, "attach");
	if (!e.dev)
		goto out;
	e.wl.cfg.scrub = 0;
	rng_seed(&r, 23, 1);
	memset(&ms, 0, sizeof(ms));
	/* reboots without mg_sync (panic, watchdog): the newest BACKUP is
	 * promoted every time and nothing scrubs */
	for (i = 0; i < 10 && !ms.readonly; i++) {
		fb = fill_block(&e, 3 + 2 * rng_below(&r, 20), 3, &r);  /* ends on an upper page */
		CHECK(fb >= 0, "no free block");
		env_reboot(&e, 0);
		f += env_verify(&e, 1);
		env_stats(&e, &ms);
	}
	INFO("after %u reboots without mg_sync: patches_live %u, readonly %u", i, ms.patches_live,
	     ms.readonly);
	CHECK(ms.readonly == MG_RO_PATCH_LIMIT && ms.patches_live == 4,
	      "expected the patch limit with 4 patches");
	fb = first_free(&e);
	if (fb >= 0) {
		ops0 = sim_op_index(e.sim);
		rc = mg_write(e.dev, wl_off(&e.wl, (u32)fb, 0), e.ps, e.wl.buf);
		CHECK(rc == -EROFS, "write at the patch limit returned %d", rc);
		CHECK(sim_op_index(e.sim) == ops0, "refused write touched the flash");
	}
	f += env_verify(&e, 1);
	/* survives a re-attach */
	env_reboot(&e, 0);
	env_stats(&e, &ms);
	CHECK(ms.readonly == MG_RO_PATCH_LIMIT, "patch limit lost across re-attach");
	/* UBI erases the patched blocks (here: the pinned ones) */
	for (b = 0; b < e.wl.nexp && ms.readonly; b++) {
		if (!e.wl.blk[b].pinned)
			continue;
		CHECK(wl_erase(&e.wl, b) == 0, "erase at the patch limit failed");
		drained++;
		env_stats(&e, &ms);
	}
	INFO("%u erases drained it: patches_live %u, readonly %u", drained, ms.patches_live,
	     ms.readonly);
	CHECK(ms.readonly == 0, "patch limit not cleared after erases");
	fb = fill_block(&e, 8, 3, &r);
	CHECK(fb >= 0, "write after the patch limit cleared failed");
	mg_sync(e.dev);
	env_reboot(&e, 0);
	env_stats(&e, &ms);
	CHECK(ms.readonly == 0, "readonly %u after re-attach", ms.readonly);
	f += env_verify(&e, 1);
	CHECK(f == 0, "%llu failures", (unsigned long long)f);
	CHECK(!sim_violations(e.sim), "NAND violation: %s", sim_violation_msg(e.sim));
out:
	env_free(&e);
}

/* ---- API argument checks ---- */
static void t_alignment(void)
{
	struct tenv e;
	u8 *buf;
	uint64_t size, ops0;
	int rc;

	env_cfg(&e, 40, 64, 512, 4, 32, 21);
	CHECK(env_start(&e) == 0, "attach");
	if (!e.dev)
		goto out;
	buf = calloc(3, e.ps);
	size = (uint64_t)e.wl.nexp * e.wl.blk_bytes;
	ops0 = sim_op_index(e.sim);
	rc = mg_write(e.dev, 1, e.ps, buf);
	CHECK(rc == -EINVAL, "write off=1: %d", rc);
	rc = mg_write(e.dev, e.ps / 2, e.ps, buf);
	CHECK(rc == -EINVAL, "write off=ps/2: %d", rc);
	rc = mg_write(e.dev, 0, e.ps - 1, buf);
	CHECK(rc == -EINVAL, "write len=ps-1: %d", rc);
	rc = mg_write(e.dev, 0, e.ps + 1, buf);
	CHECK(rc == -EINVAL, "write len=ps+1: %d", rc);
	rc = mg_write(e.dev, e.ps, 7, buf);
	CHECK(rc == -EINVAL, "write len=7: %d", rc);
	rc = mg_write(e.dev, size, e.ps, buf);
	CHECK(rc < 0, "write past end: %d", rc);
	if (rc < 0 && rc != -EINVAL)
		WARN("write past end returned %d (not -EINVAL)", rc);
	rc = mg_write(e.dev, size - e.ps, 2 * e.ps, buf);
	CHECK(rc < 0, "write crossing end: %d", rc);
	rc = mg_erase(e.dev, e.wl.nexp);
	CHECK(rc < 0, "erase of block == exposed count: %d", rc);
	rc = mg_read(e.dev, size, 1, buf);
	CHECK(rc < 0, "read past end: %d", rc);
	rc = mg_isbad(e.dev, e.wl.nexp);
	CHECK(rc != 0, "isbad of block == exposed count returned 0 (should be error)");
	CHECK(sim_op_index(e.sim) == ops0, "rejected calls still programmed/erased flash");
	rc = mg_write(e.dev, 0, 0, buf);
	INFO("mg_write(len=0) returned %d", rc);
	CHECK(sim_op_index(e.sim) == ops0, "zero-length write programmed flash");
	/* unaligned reads of written data */
	{
		struct rng r;
		int b;
		u8 *exp = malloc(3 * e.ps);

		rng_seed(&r, 21, 1);
		b = fill_block(&e, 6, 2, &r);
		for (u32 k = 0; k < 3; k++)
			wl_gen_page(&e.wl, e.wl.tok[(size_t)b * e.ppb + 1 + k], exp + k * e.ps);
		rc = mg_read(e.dev, wl_off(&e.wl, (u32)b, 1) + 13, 3 * e.ps - 40, buf);
		CHECK(rc == 0 || rc == -EUCLEAN, "unaligned read rc %d", rc);
		CHECK(!memcmp(buf, exp + 13, 3 * e.ps - 40), "unaligned read returned wrong bytes");
		rc = mg_read(e.dev, wl_off(&e.wl, (u32)b, 2) + 5, 1, buf);
		CHECK((rc == 0 || rc == -EUCLEAN) && buf[0] == exp[e.ps + 5], "1-byte read wrong (rc %d)", rc);
		free(exp);
	}
	/* bad-block forwarding */
	rc = mg_markbad(e.dev, 7);
	CHECK(rc == 0, "markbad: %d", rc);
	CHECK(sim_block_bad(e.sim, e.pool + 7), "markbad(7) did not reach lower block pool+7");
	CHECK(mg_isbad(e.dev, 7) == 1, "isbad(7) after markbad != 1");
	CHECK(mg_isbad(e.dev, 8) == 0, "isbad(8) != 0");
	sim_set_bad(e.sim, e.pool + 9);
	CHECK(mg_isbad(e.dev, 9) == 1, "isbad(9) of a factory-bad lower block != 1");
	free(buf);
out:
	env_free(&e);
}

/* ---- passthrough really passes through ---- */
static void t_passthrough(void)
{
	struct tenv e;
	struct rng r;
	struct mg_stats ms;
	uint64_t f;
	int b;

	env_cfg(&e, 40, 64, 512, 4, 32, 22);
	e.par.passthrough = 1;
	CHECK(env_start(&e) == 0, "attach (passthrough)");
	if (!e.dev)
		goto out;
	rng_seed(&r, 22, 1);
	b = fill_block(&e, 30, 3, &r);
	env_stats(&e, &ms);
	CHECK(ms.backups == 0, "passthrough made %llu backups", (unsigned long long)ms.backups);
	sim_arm_at_page(e.sim, e.pool + (u32)b, 30);
	wl_write_pages(&e.wl, (u32)b, 1);
	sim_disarm(e.sim);
	env_reboot(&e, 1);
	e.wl.cfg.max_fail_print = 0;
	f = env_verify(&e, 1);
	INFO("passthrough: cut at upper page 30 lost %llu acknowledged page(s) (expected 1: no protection)",
	     (unsigned long long)f);
	CHECK(f == 1, "passthrough: expected exactly the partner page lost, got %llu", (unsigned long long)f);
out:
	env_free(&e);
}

/* ================================================================ */

struct test { const char *name; void (*fn)(void); };

static const struct test tests[] = {
	{ "pairing", t_pairing },
	{ "cut-every-upper-page", t_cut_every_upper },
	{ "cut-sweep-write", t_cut_sweep_write },
	{ "record-corruption", t_record_corruption },
	{ "pool-wrap-live-patches", t_pool_wrap_live },
	{ "max-patches-readonly", t_max_patches_ro },
	{ "pool-erase-fail", t_pool_erase_fail },
	{ "pool-program-fail", t_pool_prog_fail },
	{ "pool-factory-bad", t_pool_factory_bad },
	{ "cut-attach-advance", t_cut_attach_advance },
	{ "no-stale-patch-after-erase", t_no_stale_patch },
	{ "pool-damage-sweep", t_pool_damage_sweep },
	{ "clean-reboot-no-promotion", t_clean_reboot },
	{ "patch-limit-recovers", t_patch_limit_recovers },
	{ "alignment-and-args", t_alignment },
	{ "passthrough", t_passthrough },
};

int main(int argc, char **argv)
{
	size_t i, n = sizeof(tests) / sizeof(tests[0]);
	int failed = 0, ran = 0, a;

	if (argc > 1 && !strcmp(argv[1], "-l")) {
		for (i = 0; i < n; i++)
			printf("%s\n", tests[i].name);
		return 0;
	}
	printf("directed tests, guard=%s\n", GUARD_NAME);
	for (i = 0; i < n; i++) {
		int sel = argc == 1;

		for (a = 1; a < argc; a++)
			if (strstr(tests[i].name, argv[a]))
				sel = 1;
		if (!sel)
			continue;
		t_cur = tests[i].name;
		t_checks_failed = 0;
		printf("[ RUN  ] %s\n", tests[i].name);
		fflush(stdout);
		tests[i].fn();
		printf("[ %s ] %s%s\n", t_checks_failed ? "FAIL" : " OK ", tests[i].name,
		       t_checks_failed ? "" : "");
		fflush(stdout);
		failed += t_checks_failed != 0;
		ran++;
	}
	mg_sim_log_summary(stdout);
	printf("\n%d of %d tests failed, %d warnings -- RESULT: %s\n", failed, ran, t_warns,
	       failed ? "FAIL" : "PASS");
	return failed ? 1 : 0;
}
