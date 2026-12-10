/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Force-included (-include simlog.h) into every harness compile. Routes the
 * core's MG_LOG() (documented hook in mlcguard_compat.h) into the harness so
 * thousands of attach messages can be counted instead of flooding stderr.
 */
#ifndef SIMLOG_H
#define SIMLOG_H

void mg_sim_log(const char *lvl, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

/* print at most this many core messages per level (-1: all) */
extern long mg_sim_log_limit;
/* per level: err, warn, notice, info, debug; lines logged while the flash is
 * dead after a power cut are counted in mg_sim_log_dead instead */
extern unsigned long long mg_sim_log_count[5];
extern unsigned long long mg_sim_log_dead;
void mg_sim_log_summary(void *file);

#define MG_LOG(lvl, fmt, ...) mg_sim_log(lvl, fmt, ##__VA_ARGS__)

/*
 * The core's allocations (documented hooks in mlcguard_compat.h) go through
 * a counting wrapper, so a run can report how much the core allocates, and
 * whether it allocates outside mg_attach().
 */
struct mg_sim_alloc_stats {
	unsigned long long calls;	/* allocations so far */
	unsigned long long live, peak_live;
	unsigned long long live_bytes, peak_bytes;
};
extern struct mg_sim_alloc_stats mg_sim_alloc;

void *mg_sim_malloc(__SIZE_TYPE__ size);
void mg_sim_free(void *p);

#define MG_MALLOC(sz) mg_sim_malloc(sz)
#define MG_FREE(p) mg_sim_free(p)

#endif
