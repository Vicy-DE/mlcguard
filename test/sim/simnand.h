/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * simnand: userspace MLC NAND model implementing struct mg_lower_ops.
 *
 * Physics modelled (see README.md "Fault model"):
 *  - per page: data, free OOB, state (erased / programmed / damaged)
 *  - programs strictly ascending inside a block; anything else is a
 *    NAND-rule VIOLATION by the code under test (harness failure)
 *  - dist3 pairing (reference implementation here, independent of the core)
 *  - power cut on a countdown over program/erase operations:
 *      upper-page program  -> partner lower page + target damaged
 *      lower-page program  -> target damaged (torn)
 *      erase               -> random mix of erased and damaged pages
 *    then every further flash op returns -EIO until sim_power_on()
 *  - optional: random -EUCLEAN on good reads, factory bad blocks,
 *    program/erase failure injection (block becomes "worn": all later
 *    program/erase on it fail), extra damage to an unpaired page,
 *    "torn-mixed" (a torn page may also read back erased or intact).
 */
#ifndef SIMNAND_H
#define SIMNAND_H

#include <stdio.h>
#include <stdint.h>
#include "mlcguard_core.h"

enum { PG_ERASED = 0, PG_PROG = 1, PG_DAMAGED = 2 };
enum { CUT_NONE = 0, CUT_PROG_LOWER, CUT_PROG_UPPER, CUT_ERASE };

struct sim_cfg {
	u32 nblocks, ppb, page_size, oob_avail;
	uint64_t seed;
	double euclean_rate;    /* chance of -EUCLEAN on a good programmed-page read */
	double prog_fail_rate;  /* chance per program of -EIO (block becomes worn) */
	double erase_fail_rate; /* chance per erase of -EIO (block becomes worn) */
	u32 factory_bad;        /* number of random factory-bad blocks */
	u32 factory_bad_from;   /* lowest block eligible for factory_bad */
	int extra_damage;       /* on a program cut also damage one other programmed page of the
	                         * block: 1 any block, 2 exposed (data) blocks only */
	int torn_mixed;         /* torn/partner pages may read erased or intact instead of damaged */
	u32 pool_blocks;        /* informational only: count upper-page programs below this block */
};

struct sim_cut_info {
	int kind;               /* CUT_* */
	u32 blk, page, partner; /* partner valid for CUT_PROG_UPPER */
	int partner_was_prog;   /* partner held programmed data before the cut */
	uint64_t op_index;      /* global program/erase index of the interrupted op */
	u32 extra_page;         /* page hit by --extra-damage, or (u32)-1 */
};

struct sim_stats {
	uint64_t programs, erases, reads, isbad, markbad;
	uint64_t read_calls;    /* lower read calls; reads counts pages */
	uint64_t cuts, cuts_upper, cuts_upper_partner_prog, cuts_lower, cuts_erase;
	uint64_t pages_damaged, extra_damaged, extra_damaged_pool;
	uint64_t prog_fail_injected, erase_fail_injected, euclean_injected;
	uint64_t pool_upper_programs, ops_after_death;
};

struct simnand;

void sim_cfg_defaults(struct sim_cfg *c);
struct simnand *sim_create(const struct sim_cfg *cfg);
void sim_destroy(struct simnand *s);
struct simnand *sim_clone(const struct simnand *s);
void sim_restore(struct simnand *dst, const struct simnand *src); /* same geometry */
const struct sim_cfg *sim_get_cfg(const struct simnand *s);

extern const struct mg_lower_ops sim_lower_ops;
extern const struct mg_lower_ops sim_lower_ops_paged; /* without read_pages */

/* power-cut control */
void sim_arm_countdown(struct simnand *s, uint64_t n); /* cut DURING the n-th program/erase from now; 0 disarms */
void sim_arm_at_page(struct simnand *s, u32 blk, u32 page); /* cut during the next program of blk/page */
void sim_disarm(struct simnand *s);
int  sim_armed(const struct simnand *s);
int  sim_is_dead(const struct simnand *s);
void sim_power_on(struct simnand *s);
const struct sim_cut_info *sim_last_cut(const struct simnand *s);

uint64_t sim_op_index(const struct simnand *s); /* program+erase ops so far */
uint64_t sim_io_count(const struct simnand *s); /* every lower-op call, incl. reads */

/* NAND-rule violations by the code under test */
int  sim_violations(const struct simnand *s);
const char *sim_violation_msg(const struct simnand *s);

/* backdoors for directed tests */
int  sim_page_state(const struct simnand *s, u32 blk, u32 page);
u8  *sim_page_data(struct simnand *s, u32 blk, u32 page);
u8  *sim_page_oob(struct simnand *s, u32 blk, u32 page);
void sim_damage_page(struct simnand *s, u32 blk, u32 page);
void sim_set_worn(struct simnand *s, u32 blk, int erase_fails, int prog_fails);
void sim_set_bad(struct simnand *s, u32 blk);
int  sim_block_bad(const struct simnand *s, u32 blk);
u32  sim_block_next_page(const struct simnand *s, u32 blk);
int  sim_last_program_below(const struct simnand *s, u32 blk_limit, u32 *blk, u32 *page);
void sim_get_stats(const struct simnand *s, struct sim_stats *st);
void sim_set_trace(struct simnand *s, FILE *f, uint64_t from_op);

/* reference dist3 pairing, independent of the core */
int sim_ref_is_lower(u32 page, u32 ppb);
int sim_ref_partner(u32 page, u32 ppb); /* -1 for lower pages */

/* called (if set) before abort() on fatal harness conditions */
extern void (*sim_fatal_hook)(const char *why);

#endif
