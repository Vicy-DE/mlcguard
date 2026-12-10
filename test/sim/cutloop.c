// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * cutloop: run the UBI-like workload on the guard, cut power at random flash
 * operations (including during attach and recovery), re-attach on the same
 * simulated flash and verify every acknowledged page. See README.md.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <time.h>
#include "mlcguard_core.h"
#include "simnand.h"
#include "workload.h"
#include "prng.h"

#ifndef GUARD_NAME
#define GUARD_NAME "unknown"
#endif

struct opts {
	uint64_t cuts, seed, max_gap, trace_from;
	u32 short_gap_max;
	double short_gap_prob;
	int passthrough, extra_damage, torn_mixed, clean, no_scrub, expect_fail, verbose, trace;
	int no_unaligned, core_log, allow_readonly, lazy_recovery, async_scrub;
	int allow_loss, no_sync, page_reads;
	double sync_prob;
	long max_live;
	u32 pool_blocks, max_patches, cache_pages, nblocks, ppb, page_size, oob;
	double euclean, prog_fail, erase_fail;
	u32 bad_blocks, free_check_every, heads, max_fail_print;
};

static struct opts o;
static int g_argc;
static char **g_argv;
static uint64_t g_reboot;
static struct simnand *g_sim;

/* allocations the core made inside mg_attach(); the rest is the I/O path */
static unsigned long long attach_allocs;

static int do_attach(struct mg_dev **dev, const struct mg_geometry *geo,
		     const struct mg_params *par)
{
	unsigned long long a0 = mg_sim_alloc.calls;
	int rc = mg_attach(dev, geo, par, o.page_reads ? &sim_lower_ops_paged : &sim_lower_ops,
			   g_sim);

	attach_allocs += mg_sim_alloc.calls - a0;
	return rc;
}

static double now_sec(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
}

static void usage(void)
{
	fprintf(stderr,
"usage: cutloop [options]\n"
"  --cuts N            power cuts to inject (default 1000)\n"
"  --seed S            PRNG seed (default 1)\n"
"  --clean             reboot cleanly instead of cutting power (control run)\n"
"  --passthrough       mg_params.passthrough = 1 (protection off)\n"
"  --extra-damage      a cut also damages one unpaired page (NOT covered by design)\n"
"  --extra-damage-exposed  same, but only in exposed (data) blocks, never in the pool\n"
"  --torn-mixed        torn pages may read erased/intact, partner may survive\n"
"  --pool-blocks P     (default 8)    --max-patches M (default 32)\n"
"  --cache-pages C     (default 8)    --heads H       (default 3)\n"
"  --nblocks N --ppb N --page-size N --oob N   geometry (96/256/2048/30)\n"
"  --max-gap N         max program/erase ops between cuts (default 2500)\n"
"  --short-gap-prob p  chance the next cut comes within 1..16 ops, hitting\n"
"                      attach / recovery (default 0.2)\n"
"  --euclean p         random -EUCLEAN per good read (default 0.00002)\n"
"  --prog-fail p --erase-fail p   failure injection per op (default 0)\n"
"  --bad-blocks N      random factory-bad blocks (default 2)\n"
"  --free-check-every N  check free blocks read erased every N reboots (default 1)\n"
"  --no-scrub          do not scrub on -EUCLEAN (patches stay live)\n"
"  --async-scrub       scrubs lag (2 %% chance per step); heads keep appending to\n"
"                      blocks that returned -EUCLEAN, as with UBI's background thread\n"
"  --lazy-recovery     do not move the interrupted block after reboot (UBIFS\n"
"                      recovery does); leave it to random GC: patches live longer\n"
"  --no-unaligned      random reads only page aligned\n"
"  --expect-fail       exit 0 only if failures WERE detected (harness self-test)\n"
"  --allow-readonly    guard going read-only (pool exhausted) ends the run as PASS\n"
"  --allow-loss        -EBADMSG losses do not fail the run; wrong data (0/-EUCLEAN\n"
"                      with wrong content) and NAND violations still do\n"
"  --sync-prob p       chance per workload step of calling mg_sync() (UBI sync) (default 0)\n"
"  --no-sync           clean reboots skip mg_sync() (as a panic/watchdog reboot would)\n"
"  --max-live-patches N  FAIL if patches_live after any attach exceeds N\n"
"  --page-reads        lower device without the multi-page read op (the core then\n"
"                      reads page by page)\n"
"  --trace-from OP     trace every flash op from global op index OP\n"
"  --max-fail-print N  detailed FAIL lines (default 20)\n"
"  --core-log          print every core log line (default: first 3 per level)\n"
"  -v                  one line per cut\n");
	exit(2);
}

static void parse(int argc, char **argv)
{
	int i;

	o.cuts = 1000;
	o.seed = 1;
	o.max_gap = 2500;
	o.short_gap_max = 16;
	o.short_gap_prob = 0.2;
	o.pool_blocks = 8;
	o.max_patches = 32;
	o.cache_pages = 8;
	o.nblocks = 96;
	o.ppb = 256;
	o.page_size = 2048;
	o.oob = 30;
	o.euclean = 0.00002;
	o.bad_blocks = 2;
	o.free_check_every = 1;
	o.heads = 3;
	o.max_fail_print = 20;
	o.max_live = -1;
	for (i = 1; i < argc; i++) {
		const char *a = argv[i];
		const char *v = i + 1 < argc ? argv[i + 1] : NULL;
#define NUM(name, field) if (!strcmp(a, name)) { if (!v) usage(); o.field = strtoull(v, NULL, 0); i++; continue; }
#define DBL(name, field) if (!strcmp(a, name)) { if (!v) usage(); o.field = strtod(v, NULL); i++; continue; }
#define FLAG(name, field) if (!strcmp(a, name)) { o.field = 1; continue; }
		NUM("--cuts", cuts) NUM("--seed", seed) NUM("--max-gap", max_gap)
		NUM("--pool-blocks", pool_blocks) NUM("--max-patches", max_patches)
		NUM("--cache-pages", cache_pages) NUM("--nblocks", nblocks) NUM("--ppb", ppb)
		NUM("--page-size", page_size) NUM("--oob", oob) NUM("--bad-blocks", bad_blocks)
		NUM("--free-check-every", free_check_every) NUM("--heads", heads)
		NUM("--max-fail-print", max_fail_print)
		DBL("--short-gap-prob", short_gap_prob) DBL("--euclean", euclean)
		DBL("--prog-fail", prog_fail) DBL("--erase-fail", erase_fail)
		FLAG("--passthrough", passthrough) FLAG("--extra-damage", extra_damage)
		FLAG("--torn-mixed", torn_mixed) FLAG("--clean", clean)
		if (!strcmp(a, "--extra-damage-exposed")) { o.extra_damage = 2; continue; }
		FLAG("--no-scrub", no_scrub) FLAG("--expect-fail", expect_fail)
		FLAG("--no-unaligned", no_unaligned) FLAG("-v", verbose)
		FLAG("--core-log", core_log) FLAG("--allow-readonly", allow_readonly)
		FLAG("--lazy-recovery", lazy_recovery) FLAG("--async-scrub", async_scrub)
		FLAG("--allow-loss", allow_loss) FLAG("--no-sync", no_sync)
		FLAG("--page-reads", page_reads)
		DBL("--sync-prob", sync_prob) NUM("--max-live-patches", max_live)
		if (!strcmp(a, "--trace-from")) {
			if (!v)
				usage();
			o.trace = 1;
			o.trace_from = strtoull(v, NULL, 0);
			i++;
			continue;
		}
		fprintf(stderr, "unknown option %s\n", a);
		usage();
	}
	if (!o.free_check_every)
		o.free_check_every = 1;
}

/* command line to reproduce: same options, --cuts replaced, --trace-from added */
static void print_repro(FILE *f, uint64_t cuts, uint64_t trace_from)
{
	int i;

	fprintf(f, "  reproduce: %s", g_argv[0]);
	for (i = 1; i < g_argc; i++) {
		if (!strcmp(g_argv[i], "--cuts") || !strcmp(g_argv[i], "--trace-from") ||
		    !strcmp(g_argv[i], "--seed")) {
			i++;
			continue;
		}
		fprintf(f, " %s", g_argv[i]);
	}
	fprintf(f, " --seed %llu --cuts %llu --trace-from %llu\n", (unsigned long long)o.seed,
		(unsigned long long)cuts, (unsigned long long)trace_from);
}

static void fatal_hook(const char *why)
{
	(void)why;
	fprintf(stderr, "  guard=%s seed=%llu reboot #%llu sim op %llu\n", GUARD_NAME,
		(unsigned long long)o.seed, (unsigned long long)g_reboot,
		g_sim ? (unsigned long long)sim_op_index(g_sim) : 0ull);
}

static const char *cut_kind(int k)
{
	switch (k) {
	case CUT_PROG_LOWER: return "lower-page program";
	case CUT_PROG_UPPER: return "upper-page program";
	case CUT_ERASE: return "erase";
	default: return "none";
	}
}

enum { PH_WORK = 0, PH_ATTACH, PH_RECOVERY, PH_N };
static const char *phname[PH_N] = { "workload", "attach", "recovery-scrub" };

int main(int argc, char **argv)
{
	struct sim_cfg sc;
	struct wl_cfg wc;
	struct mg_geometry geo;
	struct mg_params par;
	struct workload wl;
	struct mg_dev *dev = NULL;
	struct rng arm_rng;
	struct mg_stats ms;
	struct sim_stats ss;
	uint64_t cuts_done = 0, reboots = 0, next_clean_at = 0, idle = 0;
	uint64_t fail_at_last_cut = 0, cuts_with_loss = 0, first_fail_reboot = 0,
		 first_fail_op = 0, epoch_start_op = 0, detach_io_viol = 0;
	uint64_t cuts_by_phase[PH_N] = { 0 }, attach_fail = 0, patches_created_total = 0;
	uint64_t pool_erases_total = 0, backups_total = 0, patch_reads_total = 0;
	uint64_t backup_reads_total = 0;
	uint64_t erase_records_total = 0, readonly_seen = 0, syncs = 0, limit_seen = 0;
	u32 max_live_seen = 0;
	struct rng sync_rng;
	int have_last_cut = 0, stop_reason = 0, rc, in_recovery = 0, have_first_fail = 0;
	char ctxbuf[160];
	double t0 = now_sec(), elapsed;

	g_argc = argc;
	g_argv = argv;
	parse(argc, argv);
	sim_fatal_hook = fatal_hook;
	if (o.core_log)
		mg_sim_log_limit = -1;

	sim_cfg_defaults(&sc);
	sc.nblocks = o.nblocks;
	sc.ppb = o.ppb;
	sc.page_size = o.page_size;
	sc.oob_avail = o.oob;
	sc.seed = o.seed;
	sc.euclean_rate = o.euclean;
	sc.prog_fail_rate = o.prog_fail;
	sc.erase_fail_rate = o.erase_fail;
	sc.factory_bad = o.bad_blocks;
	sc.extra_damage = o.extra_damage;
	sc.torn_mixed = o.torn_mixed;
	sc.pool_blocks = o.pool_blocks;
	g_sim = sim_create(&sc);
	if (!g_sim)
		return 2;
	if (o.trace)
		sim_set_trace(g_sim, stderr, o.trace_from);

	memset(&geo, 0, sizeof(geo));
	geo.nblocks = o.nblocks;
	geo.pages_per_block = o.ppb;
	geo.page_size = o.page_size;
	geo.oob_avail = o.oob;
	memset(&par, 0, sizeof(par));
	par.pool_blocks = o.pool_blocks;
	par.max_patches = o.max_patches;
	par.cache_pages = o.cache_pages;
	par.passthrough = o.passthrough;

	rng_seed(&arm_rng, o.seed, 0xC07);
	rng_seed(&sync_rng, o.seed, 0x5C);

	printf("cutloop: guard=%s seed=%llu %s=%llu geometry %u x %u x %u (oob %u) pool %u%s%s%s\n",
	       GUARD_NAME, (unsigned long long)o.seed, o.clean ? "clean-reboots" : "cuts",
	       (unsigned long long)o.cuts, o.nblocks, o.ppb, o.page_size, o.oob, o.pool_blocks,
	       o.passthrough ? " passthrough" : "", o.extra_damage == 1 ? " extra-damage" : o.extra_damage == 2 ? " extra-damage-exposed" : "",
	       o.torn_mixed ? " torn-mixed" : "");
	fflush(stdout);

	rc = do_attach(&dev, &geo, &par);
	if (rc || !dev) {
		fprintf(stderr, "FATAL: initial mg_attach on blank flash failed: %d\n", rc);
		return 2;
	}
	if (mg_exposed_blocks(dev) != o.nblocks - o.pool_blocks) {
		fprintf(stderr, "FATAL: mg_exposed_blocks()=%u, expected nblocks-pool_blocks=%u\n",
			mg_exposed_blocks(dev), o.nblocks - o.pool_blocks);
		return 2;
	}
	wl_cfg_defaults(&wc);
	wc.seed = o.seed;
	wc.heads = o.heads;
	wc.scrub = !o.no_scrub;
	wc.unaligned_reads = !o.no_unaligned;
	wc.lazy_recovery = o.lazy_recovery;
	if (o.async_scrub)
		wc.p_scrub = 0.02;
	wc.max_fail_print = o.max_fail_print;
	if (wl_init(&wl, &wc, g_sim, mg_exposed_blocks(dev), o.ppb, o.page_size))
		return 2;
	wl_set_dev(&wl, dev);
	wl_scan_bad(&wl);
	snprintf(ctxbuf, sizeof(ctxbuf), "guard=%s seed=%llu", GUARD_NAME,
		 (unsigned long long)o.seed);
	wl.ctx = ctxbuf;

#define NEXT_GAP() (rng_chance(&arm_rng, o.short_gap_prob) ? \
		    1 + rng_below(&arm_rng, o.short_gap_max) : \
		    1 + (uint64_t)rng_below(&arm_rng, (u32)o.max_gap))
	if (o.clean)
		next_clean_at = sim_op_index(g_sim) + NEXT_GAP();
	else
		sim_arm_countdown(g_sim, NEXT_GAP());

	while (cuts_done < o.cuts) {
		if (sim_violations(g_sim)) {
			stop_reason = 1;
			break;
		}
		if (!dev) {
			uint64_t f0;

			rc = do_attach(&dev, &geo, &par);
			if (sim_violations(g_sim)) {
				stop_reason = 1;
				break;
			}
			if (sim_is_dead(g_sim)) {
				/* double fault: cut during attach */
				if (rc == 0 && dev)
					mg_detach(dev);
				dev = NULL;
				cuts_by_phase[PH_ATTACH]++;
				goto power_cut;
			}
			if (rc || !dev) {
				attach_fail++;
				fprintf(stderr, "FAIL: mg_attach returned %d without a power cut "
					"[reboot #%llu, sim op %llu] guard=%s seed=%llu\n", rc,
					(unsigned long long)reboots,
					(unsigned long long)sim_op_index(g_sim), GUARD_NAME,
					(unsigned long long)o.seed);
				print_repro(stderr, cuts_done, epoch_start_op);
				dev = NULL;
				stop_reason = 2;
				break;
			}
			wl_set_dev(&wl, dev);
			wl.ctx_reboot = reboots;
			mg_get_stats(dev, &ms);
			if (ms.patches_live > max_live_seen)
				max_live_seen = ms.patches_live;
			limit_seen += ms.readonly == MG_RO_PATCH_LIMIT;
			f0 = wl.c.failures;
			wl_verify(&wl, (reboots % o.free_check_every) == 0);
			if (wl.c.failures > f0 && !have_first_fail) {
				have_first_fail = 1;
				first_fail_reboot = reboots;
				first_fail_op = epoch_start_op;
			}
			in_recovery = 1;
			continue;
		}

		{
			uint64_t ops0 = sim_op_index(g_sim), f0 = wl.c.failures;
			int scrub_pending = 0;

			for (u32 b = 0; b < wl.nexp && in_recovery; b++)
				scrub_pending |= wl.blk[b].scrub;
			if (!scrub_pending)
				in_recovery = 0;
			if (o.sync_prob > 0 && rng_chance(&sync_rng, o.sync_prob)) {
				/* UBI sync (sync(2), unmount): closes the newest backup */
				mg_sync(dev);
				syncs++;
				if (sim_is_dead(g_sim)) {
					cuts_by_phase[in_recovery ? PH_RECOVERY : PH_WORK]++;
					goto power_cut;
				}
			}
			wl_step(&wl);
			if (wl.c.failures > f0 && !have_first_fail) {
				have_first_fail = 1;
				first_fail_reboot = reboots;
				first_fail_op = epoch_start_op;
			}
			if (sim_violations(g_sim)) {
				stop_reason = 1;
				break;
			}
			if (sim_is_dead(g_sim)) {
				cuts_by_phase[in_recovery ? PH_RECOVERY : PH_WORK]++;
				goto power_cut;
			}
			if (wl.readonly) {
				mg_get_stats(dev, &ms);
				fprintf(stderr, "NOTE: guard went read-only at reboot #%llu (patches_live=%u "
					"pool_bad=%u readonly=%u) -- stopping the run\n",
					(unsigned long long)reboots, ms.patches_live, ms.pool_bad,
					ms.readonly);
				readonly_seen++;
				stop_reason = 3;
				break;
			}
			idle = sim_op_index(g_sim) == ops0 ? idle + 1 : 0;
			if (idle > 100000) {
				fprintf(stderr, "STOP: workload starved (no flash op in 100000 steps)\n");
				stop_reason = 4;
				break;
			}
			if (o.clean && sim_op_index(g_sim) >= next_clean_at) {
				uint64_t io0;

				if (!o.no_sync) {
					/* orderly shutdown: reboot notifier / unbind */
					mg_sync(dev);
					syncs++;
				}
				io0 = sim_io_count(g_sim);
				mg_get_stats(dev, &ms);
				patches_created_total += ms.patches_created;
				pool_erases_total += ms.pool_erases;
				backups_total += ms.backups;
				backup_reads_total += ms.backup_reads;
				patch_reads_total += ms.patch_reads;
				erase_records_total += ms.erase_records;
				mg_detach(dev);
				if (sim_io_count(g_sim) != io0)
					detach_io_viol++;
				dev = NULL;
				wl_after_clean_reboot(&wl);
				cuts_done++;
				reboots++;
				g_reboot = reboots;
				epoch_start_op = sim_op_index(g_sim);
				next_clean_at = sim_op_index(g_sim) + NEXT_GAP();
			}
			continue;
		}

power_cut:
		{
			const struct sim_cut_info *ci = sim_last_cut(g_sim);

			if (have_last_cut && wl.c.failures > fail_at_last_cut)
				cuts_with_loss++;
			have_last_cut = 1;
			fail_at_last_cut = wl.c.failures;
			cuts_done++;
			reboots++;
			g_reboot = reboots;
			if (o.verbose) {
				printf("cut %llu: %s lower-blk %u%s page %u op %llu (phase %s)",
				       (unsigned long long)cuts_done, cut_kind(ci->kind), ci->blk,
				       ci->blk < o.pool_blocks ? " (POOL)" : "", ci->page,
				       (unsigned long long)ci->op_index,
				       phname[dev ? (in_recovery ? PH_RECOVERY : PH_WORK) : PH_ATTACH]);
				if (ci->kind == CUT_PROG_UPPER)
					printf(", partner %u", ci->partner);
				if (ci->extra_page != (u32)-1)
					printf(", extra damage page %u", ci->extra_page);
				printf("\n");
			}
			if (dev) {
				uint64_t io0 = sim_io_count(g_sim);

				mg_get_stats(dev, &ms);
				patches_created_total += ms.patches_created;
				pool_erases_total += ms.pool_erases;
				backups_total += ms.backups;
				backup_reads_total += ms.backup_reads;
				patch_reads_total += ms.patch_reads;
				erase_records_total += ms.erase_records;
				mg_detach(dev);
				if (sim_io_count(g_sim) != io0)
					detach_io_viol++;
				dev = NULL;
			}
			sim_power_on(g_sim);
			wl_after_cut(&wl);
			epoch_start_op = ci->op_index > 64 ? ci->op_index - 64 : 0;
			sim_arm_countdown(g_sim, NEXT_GAP());
			if (o.verbose && (cuts_done % 1000) == 0)
				fflush(stdout);
		}
	}

	/* final: clean re-attach and full verification */
	sim_disarm(g_sim);
	if (stop_reason == 0 || stop_reason == 3) {
		uint64_t f0;

		if (dev) {
			if (o.clean && !o.no_sync)
				mg_sync(dev);
			mg_get_stats(dev, &ms);
			patches_created_total += ms.patches_created;
			pool_erases_total += ms.pool_erases;
			backups_total += ms.backups;
			backup_reads_total += ms.backup_reads;
			patch_reads_total += ms.patch_reads;
			erase_records_total += ms.erase_records;
			mg_detach(dev);
			dev = NULL;
		}
		if (sim_is_dead(g_sim))
			sim_power_on(g_sim);
		wl_after_clean_reboot(&wl);
		rc = do_attach(&dev, &geo, &par);
		if (rc || !dev) {
			fprintf(stderr, "FAIL: final mg_attach returned %d\n", rc);
			attach_fail++;
			dev = NULL;
		} else {
			wl_set_dev(&wl, dev);
			wl.ctx_reboot = reboots + 1;
			mg_get_stats(dev, &ms);
			if (ms.patches_live > max_live_seen)
				max_live_seen = ms.patches_live;
			f0 = wl.c.failures;
			wl_verify(&wl, 1);
			if (wl.c.failures > f0 && !have_first_fail) {
				have_first_fail = 1;
				first_fail_reboot = reboots;
				first_fail_op = epoch_start_op;
			}
		}
	}
	if (have_last_cut && wl.c.failures > fail_at_last_cut)
		cuts_with_loss++;

	if (dev) {
		mg_get_stats(dev, &ms);
		patches_created_total += ms.patches_created;
		pool_erases_total += ms.pool_erases;
		backups_total += ms.backups;
		backup_reads_total += ms.backup_reads;
		patch_reads_total += ms.patch_reads;
		erase_records_total += ms.erase_records;
	} else {
		memset(&ms, 0, sizeof(ms));
	}
	sim_get_stats(g_sim, &ss);

	elapsed = now_sec() - t0;
	printf("\n=== cutloop summary: guard=%s seed=%llu (%.1fs) ===\n", GUARD_NAME,
	       (unsigned long long)o.seed, elapsed);
	if (o.clean)
		printf("clean reboots      : %llu (no power cuts)\n", (unsigned long long)reboots);
	else
		printf("power cuts         : %llu  (in workload %llu, in attach %llu, in recovery scrub %llu)\n"
		       "  by operation     : upper-page program %llu (partner held data %llu), "
		       "lower-page program %llu, erase %llu\n",
		       (unsigned long long)ss.cuts, (unsigned long long)cuts_by_phase[PH_WORK],
		       (unsigned long long)cuts_by_phase[PH_ATTACH],
		       (unsigned long long)cuts_by_phase[PH_RECOVERY],
		       (unsigned long long)ss.cuts_upper,
		       (unsigned long long)ss.cuts_upper_partner_prog,
		       (unsigned long long)ss.cuts_lower, (unsigned long long)ss.cuts_erase);
	printf("flash ops          : %llu programs, %llu erases, %llu page reads; "
	       "pages damaged by cuts %llu (extra-damage %llu, of which in pool %llu)\n",
	       (unsigned long long)ss.programs, (unsigned long long)ss.erases,
	       (unsigned long long)ss.reads, (unsigned long long)ss.pages_damaged,
	       (unsigned long long)ss.extra_damaged, (unsigned long long)ss.extra_damaged_pool);
	if (wl.c.pages_acked)
		printf("cost per acked page: %.4f programs, %.4f erases, %.4f page reads in %.4f read calls "
		       "(all flash ops of the run, verification and attach included)\n",
		       (double)ss.programs / (double)wl.c.pages_acked,
		       (double)ss.erases / (double)wl.c.pages_acked,
		       (double)ss.reads / (double)wl.c.pages_acked,
		       (double)ss.read_calls / (double)wl.c.pages_acked);
	if (reboots)
		printf("wall time          : %.2f s per 1000 reboots\n",
		       elapsed * 1000.0 / (double)reboots);
	printf("core allocations   : %llu calls (%llu outside mg_attach), peak live %llu blocks / %llu bytes\n",
	       mg_sim_alloc.calls, mg_sim_alloc.calls - attach_allocs, mg_sim_alloc.peak_live,
	       mg_sim_alloc.peak_bytes);
	printf("workload           : %llu write calls, %llu pages acknowledged, %llu scrubs done, "
	       "%llu gc erases, %llu write errors, %llu erase errors\n",
	       (unsigned long long)wl.c.write_calls, (unsigned long long)wl.c.pages_acked,
	       (unsigned long long)wl.c.scrubs_done, (unsigned long long)wl.c.gc_erases,
	       (unsigned long long)wl.c.write_errors, (unsigned long long)wl.c.erase_errors);
	printf("verified pages     : %llu (reads returning -EUCLEAN: %llu)\n",
	       (unsigned long long)wl.c.pages_verified, (unsigned long long)wl.c.eucleans);
	printf("guard stats (sum over attaches): backups %llu (source read from flash %llu), "
	       "patches created %llu, patch reads %llu, erase records %llu, pool erases %llu\n",
	       (unsigned long long)backups_total, (unsigned long long)backup_reads_total,
	       (unsigned long long)patches_created_total,
	       (unsigned long long)patch_reads_total, (unsigned long long)erase_records_total,
	       (unsigned long long)pool_erases_total);
	printf("guard state at end : patches_live %u, pool_head %u, pool_bad %u, readonly %u\n",
	       ms.patches_live, ms.pool_head, ms.pool_bad, ms.readonly);
	printf("live patches       : max %u after any attach; attaches at the patch limit %llu; "
	       "mg_sync calls %llu\n", max_live_seen, (unsigned long long)limit_seen,
	       (unsigned long long)syncs);
	printf("injected           : -EUCLEAN %llu, program fails %llu, erase fails %llu; "
	       "pool upper-page programs %llu\n",
	       (unsigned long long)ss.euclean_injected, (unsigned long long)ss.prog_fail_injected,
	       (unsigned long long)ss.erase_fail_injected,
	       (unsigned long long)ss.pool_upper_programs);
	printf("FAILURES           : %llu pages (mismatch %llu, unreadable -EBADMSG %llu, other rc %llu, "
	       "erased block not erased %llu, unaligned read %llu)\n",
	       (unsigned long long)wl.c.failures, (unsigned long long)wl.c.fail_mismatch,
	       (unsigned long long)wl.c.fail_ebadmsg, (unsigned long long)wl.c.fail_other,
	       (unsigned long long)wl.c.fail_free_dirty, (unsigned long long)wl.c.fail_unaligned);
	printf("WRONG DATA         : %llu (mg_read returned 0/-EUCLEAN with wrong content)\n",
	       (unsigned long long)wl.c.fail_wrong_data);
	if (!o.clean)
		printf("cuts followed by loss: %llu of %llu (%.2f %%)\n",
		       (unsigned long long)cuts_with_loss, (unsigned long long)ss.cuts,
		       ss.cuts ? 100.0 * (double)cuts_with_loss / (double)ss.cuts : 0.0);
	mg_sim_log_summary(stdout);
	printf("NAND rule violations: %d%s%s\n", sim_violations(g_sim),
	       sim_violations(g_sim) ? " -- first: " : "", sim_violation_msg(g_sim));
	printf("attach failures w/o cut: %llu, detach doing flash I/O: %llu\n",
	       (unsigned long long)attach_fail, (unsigned long long)detach_io_viol);

	{
		int failed = wl.c.failures || sim_violations(g_sim) || attach_fail || detach_io_viol;
		int ret, live_fail = o.max_live >= 0 && max_live_seen > (u32)o.max_live;

		if (o.allow_loss)   /* only detectable (-EBADMSG) losses are tolerated */
			failed = wl.c.fail_wrong_data || wl.c.fail_other || sim_violations(g_sim) ||
				 attach_fail || detach_io_viol;
		if (live_fail) {
			printf("max live patches %u exceeds --max-live-patches %ld\n", max_live_seen,
			       o.max_live);
			failed = 1;
		}

		if (failed) {
			printf("first failure found after reboot #%llu; ",
			       (unsigned long long)first_fail_reboot);
			print_repro(stdout, have_first_fail ? first_fail_reboot : cuts_done,
				    sim_violations(g_sim) ? sim_op_index(g_sim) : first_fail_op);
		}
		if (stop_reason == 3)
			printf("run stopped early: guard went read-only\n");
		if (stop_reason == 4)
			printf("run stopped early: workload starved\n");
		if (o.expect_fail) {
			ret = (wl.c.failures && !sim_violations(g_sim)) ? 0 : 1;
			printf("RESULT: %s (expect-fail mode: harness %s paired-page loss)\n",
			       ret ? "SELF-TEST FAILED" : "SELF-TEST OK",
			       wl.c.failures ? "detected" : "did NOT detect");
		} else {
			int incomplete = stop_reason && !(stop_reason == 3 && o.allow_readonly);

			ret = failed ? 1 : (incomplete ? 3 : 0);
			printf("RESULT: %s%s\n", failed ? "FAIL" : incomplete ? "INCOMPLETE" : "PASS",
			       !failed && o.allow_loss && wl.c.failures ?
			       " (allow-loss: only -EBADMSG losses, no wrong data)" : "");
		}
		if (dev)
			mg_detach(dev);
		wl_free(&wl);
		sim_destroy(g_sim);
		return ret;
	}
}
