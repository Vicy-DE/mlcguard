// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * UBI-like workload, ledger and verification for the mlcguard harness.
 *
 * The workload behaves like UBI on an MTD device:
 *  - erase blocks are written strictly front to back, 1..8 pages per call,
 *    with a few blocks open at once (UBIFS journal heads);
 *  - full blocks are erased by "garbage collection" (and at random);
 *  - a read returning -EUCLEAN makes the block a scrub candidate: its
 *    acknowledged pages are copied (as read through mg_read) to a free block
 *    with mg_write, then the old block is erased;
 *  - a failed write moves the block's data away and erases / marks it bad.
 *
 * The ledger is the oracle: a page enters it only after mg_write returned 0
 * for the call that wrote it, and leaves it when the workload starts erasing
 * the block. Content is a deterministic function of (origin block, origin
 * page, generation), carried along unchanged when a block is copied.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include "workload.h"

#define TOK_B(t) ((u32)((t) >> 40))
#define TOK_P(t) ((u32)(((t) >> 24) & 0xffff))
#define TOK_G(t) ((u32)((t) & 0xffffff))

void wl_cfg_defaults(struct wl_cfg *c)
{
	memset(c, 0, sizeof(*c));
	c->heads = 3;
	c->max_write_pages = 8;
	c->p_read = 0.15;
	c->p_gc = 0.01;
	c->free_low = 0;      /* 0: auto = nexp/3 */
	c->scrub = 1;
	c->unaligned_reads = 1;
	c->p_scrub = 1.0;
	c->max_fail_print = 20;
	c->seed = 1;
}

uint64_t wl_off(const struct workload *wl, u32 b, u32 p)
{
	return (uint64_t)b * wl->blk_bytes + (uint64_t)p * wl->page_size;
}

uint64_t wl_token(const struct workload *wl, u32 b, u32 p, u32 gen)
{
	(void)wl;
	return ((uint64_t)b << 40) | ((uint64_t)(p & 0xffff) << 24) | (gen & 0xffffff);
}

void wl_gen_page(const struct workload *wl, uint64_t token, u8 *buf)
{
	uint64_t w0 = token, w1 = mix64(token ^ mix64(wl->cfg.seed + 0x1234567));
	u32 i, n = wl->page_size / 8;

	memcpy(buf, &w0, 8);
	memcpy(buf + 8, &w1, 8);
	for (i = 2; i < n; i++) {
		uint64_t v = mix64(w1 + i);

		memcpy(buf + 8 * i, &v, 8);
	}
}

static size_t li(const struct workload *wl, u32 b, u32 p)
{
	return (size_t)b * wl->ppb + p;
}

int wl_init(struct workload *wl, const struct wl_cfg *cfg, struct simnand *sim,
	    u32 nexp, u32 ppb, u32 page_size)
{
	u32 i;

	memset(wl, 0, sizeof(*wl));
	wl->cfg = *cfg;
	if (wl->cfg.heads == 0 || wl->cfg.heads > WL_MAX_HEADS)
		wl->cfg.heads = 3;
	if (wl->cfg.max_write_pages == 0)
		wl->cfg.max_write_pages = 8;
	if (wl->cfg.free_low == 0)
		wl->cfg.free_low = nexp / 3 > 4 ? nexp / 3 : 4;
	wl->sim = sim;
	wl->nexp = nexp;
	wl->ppb = ppb;
	wl->page_size = page_size;
	wl->blk_bytes = (uint64_t)ppb * page_size;
	wl->blk = calloc(nexp, sizeof(*wl->blk));
	wl->tok = calloc((size_t)nexp * ppb, sizeof(*wl->tok));
	wl->lst = calloc((size_t)nexp * ppb, 1);
	wl->bufpages = wl->cfg.max_write_pages > 8 ? wl->cfg.max_write_pages : 8;
	wl->buf = malloc((size_t)wl->bufpages * page_size);
	wl->exp = malloc((size_t)wl->bufpages * page_size);
	wl->pg = malloc(page_size);
	if (!wl->blk || !wl->tok || !wl->lst || !wl->buf || !wl->exp || !wl->pg)
		return -ENOMEM;
	for (i = 0; i < nexp; i++)
		wl->blk[i].head = -1;
	for (i = 0; i < WL_MAX_HEADS; i++)
		wl->head_blk[i] = -1;
	rng_seed(&wl->rng, cfg->seed, 0x3017);
	wl->ctx = "";
	return 0;
}

void wl_free(struct workload *wl)
{
	free(wl->blk);
	free(wl->tok);
	free(wl->lst);
	free(wl->buf);
	free(wl->exp);
	free(wl->pg);
	memset(wl, 0, sizeof(*wl));
}

void wl_copy_state(struct workload *dst, const struct workload *src)
{
	struct wl_block *blk = dst->blk;
	uint64_t *tok = dst->tok;
	u8 *lst = dst->lst, *buf = dst->buf, *exp = dst->exp, *pg = dst->pg;
	struct mg_dev *dev = dst->dev;
	struct simnand *sim = dst->sim;

	memcpy(blk, src->blk, src->nexp * sizeof(*blk));
	memcpy(tok, src->tok, (size_t)src->nexp * src->ppb * sizeof(*tok));
	memcpy(lst, src->lst, (size_t)src->nexp * src->ppb);
	*dst = *src;
	dst->blk = blk;
	dst->tok = tok;
	dst->lst = lst;
	dst->buf = buf;
	dst->exp = exp;
	dst->pg = pg;
	dst->dev = dev;
	dst->sim = sim;
}

void wl_set_dev(struct workload *wl, struct mg_dev *dev)
{
	wl->dev = dev;
}

int wl_scan_bad(struct workload *wl)
{
	u32 b;
	int n = 0;

	for (b = 0; b < wl->nexp; b++) {
		int r = mg_isbad(wl->dev, b);

		if (r > 0 && wl->blk[b].state == WB_FREE) {
			wl->blk[b].state = WB_BAD;
			n++;
		}
	}
	return n;
}

u32 wl_count_state(const struct workload *wl, int state)
{
	u32 b, n = 0;

	for (b = 0; b < wl->nexp; b++)
		n += wl->blk[b].state == state;
	return n;
}

uint64_t wl_acked_pages(const struct workload *wl)
{
	size_t i, n = (size_t)wl->nexp * wl->ppb;
	uint64_t a = 0;

	for (i = 0; i < n; i++)
		a += wl->lst[i] == LP_ACKED;
	return a;
}

/* ---------- failure reporting ---------- */

static const char *errname(int rc)
{
	static char tmp[32];

	switch (rc) {
	case 0: return "0";
	case -EUCLEAN: return "-EUCLEAN";
	case -EBADMSG: return "-EBADMSG";
	case -EIO: return "-EIO";
	case -EINVAL: return "-EINVAL";
	case -EROFS: return "-EROFS";
	case -ENOMEM: return "-ENOMEM";
	default:
		snprintf(tmp, sizeof(tmp), "%d", rc);
		return tmp;
	}
}

static void describe_content(const struct workload *wl, const u8 *buf, char *out, size_t n)
{
	uint64_t t;
	u32 i;
	int all_ff = 1;

	for (i = 0; i < wl->page_size; i++)
		if (buf[i] != 0xff) {
			all_ff = 0;
			break;
		}
	if (all_ff) {
		snprintf(out, n, "reads erased (all 0xFF)");
		return;
	}
	memcpy(&t, buf, 8);
	if (TOK_B(t) < wl->nexp && TOK_P(t) < wl->ppb) {
		u8 *tmp = malloc(wl->page_size);

		if (tmp) {
			wl_gen_page(wl, t, tmp);
			if (!memcmp(tmp, buf, wl->page_size)) {
				snprintf(out, n, "holds intact content of origin blk %u page %u gen %u",
					 TOK_B(t), TOK_P(t), TOK_G(t));
				free(tmp);
				return;
			}
			free(tmp);
		}
	}
	snprintf(out, n, "garbage");
}

static void record_fail(struct workload *wl, u32 b, u32 p, int rc, const u8 *got,
			const char *why)
{
	uint64_t t = wl->tok[li(wl, b, p)];
	char desc[128] = "";

	wl->c.failures++;
	if (rc == -EBADMSG)
		wl->c.fail_ebadmsg++;
	else if (rc == 0 || rc == -EUCLEAN) {
		wl->c.fail_mismatch++;
		wl->c.fail_wrong_data++;
	} else
		wl->c.fail_other++;
	wl->lst[li(wl, b, p)] = LP_LOST;
	if (wl->c.failures > wl->cfg.max_fail_print)
		return;
	if (got && (rc == 0 || rc == -EUCLEAN))
		describe_content(wl, got, desc, sizeof(desc));
	fprintf(stderr,
		"FAIL: exposed blk %u page %u (%s): %s, mg_read=%s%s%s; expected origin blk %u page %u gen %u "
		"[reboot #%llu, sim op %llu] %s\n",
		b, p, sim_ref_is_lower(p, wl->ppb) ? "lower" : "upper", why, errname(rc),
		desc[0] ? ", page " : "", desc, TOK_B(t), TOK_P(t), TOK_G(t),
		(unsigned long long)wl->ctx_reboot,
		(unsigned long long)sim_op_index(wl->sim), wl->ctx);
}

/* ---------- verification ---------- */

static void note_euclean(struct workload *wl, u32 b)
{
	struct wl_block *bk = &wl->blk[b];

	wl->c.eucleans++;
	if (wl->cfg.scrub) {
		bk->scrub = 1;
		return;
	}
	bk->pinned = 1;
	if (bk->head >= 0) {           /* UBI would not keep appending to it */
		wl->head_blk[bk->head] = -1;
		bk->head = -1;
		bk->state = WB_FULL;
	}
}

/* single page, attributes failures. Returns 0 ok, 1 failed. Leaves data in wl->pg. */
static int verify_page(struct workload *wl, u32 b, u32 p)
{
	size_t i = li(wl, b, p);
	int rc;

	rc = mg_read(wl->dev, wl_off(wl, b, p), wl->page_size, wl->pg);
	wl->c.read_calls++;
	if (sim_is_dead(wl->sim))
		return 0;
	if (wl->lst[i] != LP_ACKED)
		return 0;
	wl->c.pages_verified++;
	wl_gen_page(wl, wl->tok[i], wl->exp);
	if ((rc == 0 || rc == -EUCLEAN) && !memcmp(wl->pg, wl->exp, wl->page_size)) {
		if (rc == -EUCLEAN)
			note_euclean(wl, b);
		return 0;
	}
	record_fail(wl, b, p, rc, wl->pg,
		    (rc == 0 || rc == -EUCLEAN) ? "data mismatch" : "acknowledged page unreadable");
	return 1;
}

/* n pages starting at p in one mg_read; falls back to per-page on any problem */
static uint64_t verify_range(struct workload *wl, u32 b, u32 p, u32 n)
{
	uint64_t before = wl->c.failures;
	u32 k;
	int rc, ok = 1;

	if (n > wl->bufpages)
		n = wl->bufpages;
	rc = mg_read(wl->dev, wl_off(wl, b, p), n * wl->page_size, wl->buf);
	wl->c.read_calls++;
	if (sim_is_dead(wl->sim))
		return 0;
	if (rc == 0 || rc == -EUCLEAN) {
		for (k = 0; k < n; k++) {
			size_t i = li(wl, b, p + k);

			if (wl->lst[i] != LP_ACKED)
				continue;
			wl_gen_page(wl, wl->tok[i], wl->exp);
			if (memcmp(wl->buf + (size_t)k * wl->page_size, wl->exp, wl->page_size)) {
				ok = 0;
				break;
			}
		}
	} else {
		ok = 0;
	}
	if (ok) {
		for (k = 0; k < n; k++)
			wl->c.pages_verified += wl->lst[li(wl, b, p + k)] == LP_ACKED;
		if (rc == -EUCLEAN)
			note_euclean(wl, b);
		return 0;
	}
	for (k = 0; k < n; k++) {
		verify_page(wl, b, p + k);
		if (sim_is_dead(wl->sim))
			break;
	}
	return wl->c.failures - before;
}

uint64_t wl_verify_block(struct workload *wl, u32 b)
{
	struct wl_block *bk = &wl->blk[b];
	uint64_t f = 0;
	u32 p;

	if (bk->state != WB_OPEN && bk->state != WB_FULL)
		return 0;
	for (p = 0; p < bk->next; p += 8) {
		u32 n = bk->next - p < 8 ? bk->next - p : 8;

		f += verify_range(wl, b, p, n);
	}
	return f;
}

static uint64_t verify_free_block(struct workload *wl, u32 b)
{
	uint64_t f = 0;
	u32 p, i;

	for (p = 0; p < wl->ppb; p++) {
		int rc, bad = 0;

		if (!sim_ref_is_lower(p, wl->ppb))
			continue;         /* patches only ever target lower pages */
		rc = mg_read(wl->dev, wl_off(wl, b, p), wl->page_size, wl->buf);
		wl->c.read_calls++;
		if (rc != 0 && rc != -EUCLEAN)
			bad = 1;
		for (i = 0; !bad && i < wl->page_size; i++)
			if (wl->buf[i] != 0xff)
				bad = 1;
		if (!bad)
			continue;
		if (wl->blk[b].free_fail)
			break;            /* counted once per block per erase */
		wl->blk[b].free_fail = 1;
		f++;
		wl->c.failures++;
		wl->c.fail_free_dirty++;
		if (rc == 0 || rc == -EUCLEAN)
			wl->c.fail_wrong_data++;   /* e.g. a stale patch served */
		if (wl->c.failures <= wl->cfg.max_fail_print) {
			char desc[128] = "";

			if (rc == 0 || rc == -EUCLEAN)
				describe_content(wl, wl->buf, desc, sizeof(desc));
			fprintf(stderr,
				"FAIL: exposed blk %u page %u was erased (mg_erase returned 0) but "
				"mg_read=%s, page %s (stale patch?) [reboot #%llu, sim op %llu] %s\n",
				b, p, errname(rc), desc, (unsigned long long)wl->ctx_reboot,
				(unsigned long long)sim_op_index(wl->sim), wl->ctx);
		}
		break;            /* one report per block */
	}
	return f;
}

uint64_t wl_verify(struct workload *wl, int check_free)
{
	uint64_t before = wl->c.failures;
	u32 b;

	for (b = 0; b < wl->nexp; b++) {
		if (wl->blk[b].state == WB_OPEN || wl->blk[b].state == WB_FULL)
			wl_verify_block(wl, b);
		else if (check_free && wl->blk[b].state == WB_FREE)
			verify_free_block(wl, b);
		if (sim_is_dead(wl->sim))
			break;
	}
	return wl->c.failures - before;
}

/* ---------- block management ---------- */

static int take_free(struct workload *wl)
{
	u32 n = wl_count_state(wl, WB_FREE), k, b;

	if (!n)
		return -1;
	k = rng_below(&wl->rng, n);
	for (b = 0; b < wl->nexp; b++)
		if (wl->blk[b].state == WB_FREE && k-- == 0)
			return (int)b;
	return -1;
}

static void release_head(struct workload *wl, u32 b)
{
	struct wl_block *bk = &wl->blk[b];

	if (bk->head >= 0) {
		wl->head_blk[bk->head] = -1;
		bk->head = -1;
	}
}

int wl_erase(struct workload *wl, u32 b)
{
	struct wl_block *bk = &wl->blk[b];
	int rc;

	release_head(wl, b);
	memset(wl->lst + li(wl, b, 0), LP_NONE, wl->ppb);  /* ledger dropped at erase start */
	bk->state = WB_DIRTY;
	bk->next = 0;
	bk->pinned = bk->scrub = bk->recover = bk->moveout = bk->free_fail = 0;
	wl->cur_kind = WOP_ERASE;
	wl->cur_blk = b;
	rc = mg_erase(wl->dev, b);
	if (sim_is_dead(wl->sim))
		return rc ? rc : -EIO;
	wl->cur_kind = WOP_NONE;
	if (rc == 0) {
		bk->state = WB_FREE;
		wl->c.erases_ok++;
		return 0;
	}
	if (rc == -EROFS) {
		wl->readonly = 1;
		wl->c.readonly_hits++;
		return rc;
	}
	wl->c.erase_errors++;
	rc = mg_markbad(wl->dev, b);
	if (sim_is_dead(wl->sim))
		return -EIO;
	wl->c.markbads++;
	bk->state = WB_BAD;
	return -EIO;
}

int wl_open_block(struct workload *wl, u32 b)
{
	struct wl_block *bk = &wl->blk[b];

	if (bk->state != WB_FREE)
		return -EINVAL;
	bk->state = WB_OPEN;
	bk->next = 0;
	bk->gen++;
	return 0;
}

/* GC: erase a dirty block, or a random full block that is not pinned */
static int gc_one(struct workload *wl, int exclude)
{
	u32 b, n = 0, k;

	for (b = 0; b < wl->nexp; b++)
		if (wl->blk[b].state == WB_DIRTY && (int)b != exclude)
			return wl_erase(wl, b);
	for (b = 0; b < wl->nexp; b++)
		n += wl->blk[b].state == WB_FULL && !wl->blk[b].pinned && (int)b != exclude;
	if (!n)
		return 1;
	k = rng_below(&wl->rng, n);
	for (b = 0; b < wl->nexp; b++)
		if (wl->blk[b].state == WB_FULL && !wl->blk[b].pinned && (int)b != exclude &&
		    k-- == 0) {
			wl->c.gc_erases++;
			return wl_erase(wl, b);
		}
	return 1;
}

/* append n pages to block b (must be OPEN, or FULL dest during a scrub) */
int wl_write_pages(struct workload *wl, u32 b, u32 n)
{
	struct wl_block *bk = &wl->blk[b];
	u32 p0 = bk->next, k;
	int rc;

	if (n > wl->bufpages)
		n = wl->bufpages;
	if (p0 + n > wl->ppb)
		n = wl->ppb - p0;
	if (!n)
		return 0;
	for (k = 0; k < n; k++)
		wl_gen_page(wl, wl_token(wl, b, p0 + k, bk->gen),
			    wl->buf + (size_t)k * wl->page_size);
	wl->cur_kind = WOP_WRITE;
	wl->cur_blk = b;
	rc = mg_write(wl->dev, wl_off(wl, b, p0), n * wl->page_size, wl->buf);
	wl->c.write_calls++;
	if (rc == 0) {
		/* acknowledged: enters the ledger (even if the flash died meanwhile) */
		for (k = 0; k < n; k++) {
			wl->tok[li(wl, b, p0 + k)] = wl_token(wl, b, p0 + k, bk->gen);
			wl->lst[li(wl, b, p0 + k)] = LP_ACKED;
		}
		wl->c.pages_acked += n;
		bk->next = p0 + n;
		if (bk->next == wl->ppb) {
			release_head(wl, b);
			bk->state = WB_FULL;
		}
	}
	if (sim_is_dead(wl->sim))
		return rc ? rc : -EIO;
	wl->cur_kind = WOP_NONE;
	if (rc == 0)
		return 0;
	if (rc == -EROFS) {
		wl->readonly = 1;
		wl->c.readonly_hits++;
		release_head(wl, b);
		bk->state = WB_FULL;
		return rc;
	}
	/* write failure: UBI moves the data away and tortures / marks the block */
	wl->c.write_errors++;
	release_head(wl, b);
	bk->state = WB_FULL;
	bk->recover = 1;
	bk->scrub = 1;
	return rc;
}

/* copy acknowledged pages of b to a free block, then erase b */
static void scrub_block(struct workload *wl, u32 b)
{
	struct wl_block *bk = &wl->blk[b], *dk;
	u32 n = bk->next, p = 0;
	int d, rc;

	if (n == 0) {
		bk->scrub = 0;
		if (bk->head < 0)
			wl_erase(wl, b);
		return;
	}
	d = take_free(wl);
	if (d < 0) {
		gc_one(wl, (int)b);
		return;
	}
	wl->c.scrubs_started++;
	dk = &wl->blk[d];
	dk->state = WB_FULL;     /* closed destination until the copy completes */
	dk->next = 0;
	dk->gen++;
	while (p < n) {
		u32 k = 1 + rng_below(&wl->rng, 8), i;

		if (k > n - p)
			k = n - p;
		wl->cur_kind = WOP_SCRUB;
		wl->cur_blk = (u32)d;
		wl->cur_blk2 = b;
		rc = mg_read(wl->dev, wl_off(wl, b, p), k * wl->page_size, wl->buf);
		wl->c.read_calls++;
		if (sim_is_dead(wl->sim))
			return;
		for (i = 0; i < k; i++) {
			size_t si = li(wl, b, p + i);
			u8 *pg = wl->buf + (size_t)i * wl->page_size;

			if (wl->lst[si] != LP_ACKED)
				continue;
			wl_gen_page(wl, wl->tok[si], wl->exp);
			if ((rc == 0 || rc == -EUCLEAN) && !memcmp(pg, wl->exp, wl->page_size)) {
				wl->c.pages_verified++;
				continue;
			}
			/* attribute with a single-page read; copy whatever it returns,
			 * as UBI would (a lost page is copied as LOST) */
			verify_page(wl, b, p + i);
			if (sim_is_dead(wl->sim))
				return;
			memcpy(pg, wl->pg, wl->page_size);
		}
		wl->cur_kind = WOP_SCRUB;
		rc = mg_write(wl->dev, wl_off(wl, (u32)d, p), k * wl->page_size, wl->buf);
		wl->c.write_calls++;
		if (rc == 0) {
			for (i = 0; i < k; i++) {
				wl->tok[li(wl, (u32)d, p + i)] = wl->tok[li(wl, b, p + i)];
				wl->lst[li(wl, (u32)d, p + i)] = wl->lst[li(wl, b, p + i)];
			}
			wl->c.pages_acked += k;
			dk->next = p + k;
		}
		if (sim_is_dead(wl->sim))
			return;
		if (rc == -EROFS) {
			wl->readonly = 1;
			wl->c.readonly_hits++;
			wl->cur_kind = WOP_NONE;
			return;
		}
		if (rc) {
			wl->c.write_errors++;
			dk->recover = 1;
			dk->scrub = 1;
			wl->cur_kind = WOP_NONE;
			return;
		}
		p += k;
	}
	/* copy complete: the LEB now lives in d */
	if (bk->head >= 0 && !bk->recover) {
		int h = bk->head;

		wl->head_blk[h] = d;
		dk->head = h;
		dk->state = dk->next == wl->ppb ? WB_FULL : WB_OPEN;
		if (dk->state == WB_FULL) {
			wl->head_blk[h] = -1;
			dk->head = -1;
		}
		bk->head = -1;
	}
	dk->pinned = 0;
	wl->c.scrubs_done++;
	wl->cur_kind = WOP_NONE;
	wl_erase(wl, b);
}

void wl_run_scrubs(struct workload *wl)
{
	u32 b, guard = 0;

	for (b = 0; b < wl->nexp && guard < 4 * wl->nexp; b++) {
		struct wl_block *bk = &wl->blk[b];

		if (!bk->scrub || (bk->state != WB_OPEN && bk->state != WB_FULL))
			continue;
		if (wl->readonly)
			return;
		scrub_block(wl, b);
		if (sim_is_dead(wl->sim))
			return;
		if (bk->scrub) {      /* could not run (no free block): retry this one */
			guard++;
			b--;
		}
	}
}

/* ---------- steps ---------- */

static int read_step(struct workload *wl)
{
	u32 b = 0, p, n, tries, k;
	int rc, found = 0;

	for (tries = 0; tries < 16; tries++) {
		b = rng_below(&wl->rng, wl->nexp);
		if ((wl->blk[b].state == WB_OPEN || wl->blk[b].state == WB_FULL) && wl->blk[b].next) {
			found = 1;
			break;
		}
	}
	if (!found)
		return 1;
	p = rng_below(&wl->rng, wl->blk[b].next);
	n = 1 + rng_below(&wl->rng, 4);
	if (n > wl->blk[b].next - p)
		n = wl->blk[b].next - p;

	if (wl->cfg.unaligned_reads && rng_chance(&wl->rng, 0.3)) {
		uint64_t start = wl_off(wl, b, p) + rng_below(&wl->rng, wl->page_size);
		uint64_t end = wl_off(wl, b, p + n) - rng_below(&wl->rng, wl->page_size);
		uint64_t f0;
		int bad = 0, has_lost = 0;

		if (end <= start)
			end = start + 1;
		rc = mg_read(wl->dev, start, (u32)(end - start), wl->buf);
		wl->c.read_calls++;
		if (sim_is_dead(wl->sim))
			return 0;
		for (k = 0; k < n; k++) {
			size_t i = li(wl, b, p + k);
			uint64_t ps = wl_off(wl, b, p + k), pe = ps + wl->page_size;
			uint64_t s0 = start > ps ? start : ps, e0 = end < pe ? end : pe;

			if (s0 >= e0)
				continue;
			if (wl->lst[i] == LP_LOST)
				has_lost = 1;
			if (wl->lst[i] != LP_ACKED || bad || (rc != 0 && rc != -EUCLEAN))
				continue;
			wl_gen_page(wl, wl->tok[i], wl->exp);
			if (memcmp(wl->buf + (s0 - start), wl->exp + (s0 - ps), e0 - s0))
				bad = 1;
		}
		if (rc != 0 && rc != -EUCLEAN)
			bad = 1;
		if (!bad) {
			if (rc == -EUCLEAN)
				note_euclean(wl, b);
			return 0;
		}
		/* attribute with whole-page reads */
		f0 = wl->c.failures;
		for (k = 0; k < n && !sim_is_dead(wl->sim); k++)
			verify_page(wl, b, p + k);
		if (wl->c.failures == f0 && !has_lost && !sim_is_dead(wl->sim)) {
			wl->c.failures++;
			wl->c.fail_unaligned++;
			if (rc == 0 || rc == -EUCLEAN)
				wl->c.fail_wrong_data++;
			if (wl->c.failures <= wl->cfg.max_fail_print)
				fprintf(stderr,
					"FAIL: unaligned mg_read(off=%llu len=%u) in exposed blk %u "
					"returned %s / wrong bytes, though whole-page reads are correct "
					"[reboot #%llu, sim op %llu] %s\n",
					(unsigned long long)start, (u32)(end - start), b,
					errname(rc), (unsigned long long)wl->ctx_reboot,
					(unsigned long long)sim_op_index(wl->sim), wl->ctx);
		}
		return 0;
	}
	verify_range(wl, b, p, n);
	return 0;
}

static int write_step(struct workload *wl)
{
	u32 h = rng_below(&wl->rng, wl->cfg.heads);
	int b = wl->head_blk[h];

	if (b < 0) {
		b = take_free(wl);
		if (b < 0)
			return gc_one(wl, -1) > 0 ? 1 : 0;
		wl_open_block(wl, (u32)b);
		wl->blk[b].head = (int)h;
		wl->head_blk[h] = b;
	}
	wl_write_pages(wl, (u32)b, 1 + rng_below(&wl->rng, wl->cfg.max_write_pages));
	return 0;
}

int wl_step(struct workload *wl)
{
	double r;

	wl->c.steps++;
	if (wl->readonly)
		return read_step(wl);
	/* background work first, like UBI's thread (which may lag behind) */
	if (wl->cfg.p_scrub >= 1.0 || rng_chance(&wl->rng, wl->cfg.p_scrub)) {
		for (u32 b = 0; b < wl->nexp; b++)
			if (wl->blk[b].scrub &&
			    (wl->blk[b].state == WB_OPEN || wl->blk[b].state == WB_FULL)) {
				scrub_block(wl, b);
				return 0;
			}
	}
	if (wl_count_state(wl, WB_FREE) < wl->cfg.free_low) {
		int r2 = gc_one(wl, -1);

		if (r2 <= 0)
			return 0;
	}
	r = rng_unit(&wl->rng);
	if (r < wl->cfg.p_read)
		return read_step(wl);
	if (r < wl->cfg.p_read + wl->cfg.p_gc)
		return gc_one(wl, -1) > 0 ? write_step(wl) : 0;
	return write_step(wl);
}

/* ---------- reboot handling ---------- */

void wl_after_cut(struct workload *wl)
{
	switch (wl->cur_kind) {
	case WOP_WRITE:
		/* the interrupted block is never appended to again; UBIFS
		 * recovery moves the LEB (atomic LEB change) after reboot */
		release_head(wl, wl->cur_blk);
		if (wl->blk[wl->cur_blk].state == WB_OPEN)
			wl->blk[wl->cur_blk].state = WB_FULL;
		wl->blk[wl->cur_blk].moveout = 1;
		break;
	case WOP_SCRUB:
		release_head(wl, wl->cur_blk);
		wl->blk[wl->cur_blk].state = WB_FULL;    /* partial copy, closed */
		wl->blk[wl->cur_blk].moveout = 1;
		release_head(wl, wl->cur_blk2);
		if (wl->blk[wl->cur_blk2].state == WB_OPEN)
			wl->blk[wl->cur_blk2].state = WB_FULL;
		break;
	case WOP_ERASE:
		wl->blk[wl->cur_blk].state = WB_DIRTY;   /* content undefined, re-erase */
		break;
	default:
		break;
	}
	wl->cur_kind = WOP_NONE;
	wl_after_clean_reboot(wl);
}

void wl_after_clean_reboot(struct workload *wl)
{
	u32 b;

	/* UBI's RAM state (scrub queue, torture list) is gone; blocks that
	 * UBIFS recovery will move are queued again */
	for (b = 0; b < wl->nexp; b++) {
		wl->blk[b].scrub = wl->blk[b].moveout && !wl->cfg.lazy_recovery &&
				   (wl->blk[b].state == WB_OPEN || wl->blk[b].state == WB_FULL);
		wl->blk[b].recover = 0;
	}
	wl->readonly = 0;
}
