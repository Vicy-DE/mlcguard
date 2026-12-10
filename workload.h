/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * UBI-like workload on top of the mlcguard API, plus the ledger (oracle) of
 * acknowledged pages and the verification / scrub logic.
 */
#ifndef WORKLOAD_H
#define WORKLOAD_H

#include <stdint.h>
#include "mlcguard_core.h"
#include "simnand.h"
#include "prng.h"

#define WL_MAX_HEADS 8

enum { WB_FREE = 0, WB_OPEN, WB_FULL, WB_DIRTY, WB_BAD };
enum { LP_NONE = 0, LP_ACKED, LP_LOST };
enum { WOP_NONE = 0, WOP_WRITE, WOP_ERASE, WOP_SCRUB };

struct wl_cfg {
	u32 heads;            /* open blocks written interleaved (UBIFS journal heads) */
	u32 max_write_pages;  /* pages per mg_write call: 1..max */
	double p_read;        /* share of steps that are random reads */
	double p_gc;          /* share of steps that erase a random full block */
	u32 free_low;         /* garbage-collect while fewer free blocks than this */
	int scrub;            /* 1: copy+erase on -EUCLEAN (UBI); 0: pin the block instead */
	int unaligned_reads;  /* random reads may use byte offsets/lengths */
	int lazy_recovery;    /* 1: leave interrupted blocks to random GC instead of moving them */
	double p_scrub;       /* chance per step that pending scrubs run (1: at once; <1: UBI
	                       * background thread lags, heads keep appending meanwhile) */
	u32 max_fail_print;   /* detailed FAIL lines printed */
	uint64_t seed;
};

struct wl_block {
	u8 state;
	u8 pinned;    /* no-scrub mode: block returned -EUCLEAN, keep it */
	u8 scrub;     /* scrub pending (RAM state, lost on reboot) */
	u8 recover;   /* a write to it failed: move data, then erase or mark bad */
	u8 moveout;   /* interrupted by a cut: UBIFS recovery moves this LEB after reboot */
	u8 free_fail; /* already reported as 'erased but not erased' since its last erase */
	int head;     /* head index or -1 */
	u32 next;     /* ledger prefix length == next page the workload writes */
	u32 gen;      /* generation, bumped whenever the block is opened */
};

struct wl_counters {
	uint64_t steps, write_calls, pages_acked, read_calls, pages_verified;
	uint64_t eucleans, scrubs_started, scrubs_done, gc_erases, erases_ok;
	uint64_t write_errors, erase_errors, markbads, readonly_hits;
	uint64_t failures, fail_mismatch, fail_ebadmsg, fail_other, fail_free_dirty,
		 fail_unaligned;
	uint64_t fail_wrong_data;  /* subset: mg_read returned 0/-EUCLEAN with wrong content
				    * (ledger mismatch, stale content on an erased block,
				    * wrong bytes in an unaligned read) */
};

struct workload {
	struct wl_cfg cfg;
	struct mg_dev *dev;
	struct simnand *sim;
	u32 nexp, ppb, page_size;
	uint64_t blk_bytes;

	struct wl_block *blk;  /* [nexp] */
	uint64_t *tok;         /* [nexp * ppb] content token per ledger page */
	u8 *lst;               /* [nexp * ppb] LP_* */
	int head_blk[WL_MAX_HEADS];
	struct rng rng;

	/* operation in flight, for attributing a power cut */
	int cur_kind;
	u32 cur_blk, cur_blk2;

	int readonly;
	struct wl_counters c;

	/* context for FAIL lines, maintained by the driver */
	const char *ctx;
	uint64_t ctx_reboot;

	u8 *buf, *exp;         /* scratch: max_write_pages (>= 8) pages each */
	u8 *pg;                /* scratch: one page (single-page verify) */
	u32 bufpages;
};

int  wl_init(struct workload *wl, const struct wl_cfg *cfg, struct simnand *sim,
	     u32 nexp, u32 ppb, u32 page_size);
void wl_free(struct workload *wl);
void wl_cfg_defaults(struct wl_cfg *c);
/* deep copy of ledger and block states (dst must be wl_init'ed with same geometry) */
void wl_copy_state(struct workload *dst, const struct workload *src);

/* scan mg_isbad() after the first attach */
int  wl_scan_bad(struct workload *wl);
void wl_set_dev(struct workload *wl, struct mg_dev *dev);

/* one workload step; returns 1 if it did nothing (starved), 0 otherwise.
 * Check sim_is_dead() afterwards. */
int  wl_step(struct workload *wl);
/* run pending scrubs (UBI background work); may be cut */
void wl_run_scrubs(struct workload *wl);

/* full check of every acknowledged page; check_free also requires the lower
 * pages of free blocks to read erased. Returns new failures found. */
uint64_t wl_verify(struct workload *wl, int check_free);
uint64_t wl_verify_block(struct workload *wl, u32 b);

/* RAM state after a power cut / after a clean reboot */
void wl_after_cut(struct workload *wl);
void wl_after_clean_reboot(struct workload *wl);

/* helpers usable by directed tests */
uint64_t wl_token(const struct workload *wl, u32 b, u32 p, u32 gen);
void wl_gen_page(const struct workload *wl, uint64_t token, u8 *buf);
uint64_t wl_off(const struct workload *wl, u32 b, u32 p);
int  wl_write_pages(struct workload *wl, u32 b, u32 n);   /* append n pages to block b */
int  wl_erase(struct workload *wl, u32 b);
int  wl_open_block(struct workload *wl, u32 b);
u32  wl_count_state(const struct workload *wl, int state);
uint64_t wl_acked_pages(const struct workload *wl);

#endif
