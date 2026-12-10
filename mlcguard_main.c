// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * mlcguard_main.c - kernel glue for mlcguard.
 *
 * Binds to the raw MLC NAND partition named by "lower" (an MTD device of type
 * MTD_MLCNANDFLASH, which UBI refuses) and registers a stacked MTD device
 * named by "name" (type MTD_NANDFLASH) on top of it. Every page program of an
 * upper page is preceded by a backup of its paired lower page in a log kept
 * in the first pool_blocks blocks of the partition; see mlcguard_core.c and
 * README.md.
 *
 * This file holds no protocol logic: it translates between struct mtd_info
 * and the core's API, and provides the lock that serializes the core.
 *
 * Subsystem API used: linux/mtd/mtd.h only (no NAND, UBI or block layer).
 *
 * Copyright (C) 2026 Vicy-DE <maier_victor@web.de>
 */
#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/err.h>
#include <linux/mutex.h>
#include <linux/atomic.h>
#include <linux/workqueue.h>
#include <linux/debugfs.h>
#include <linux/seq_file.h>
#include <linux/mtd/mtd.h>

#include "mlcguard_core.h"

/* ---- Module parameters (read-only after load) ---- */

static char *mlcg_lower_name = "rootfs-raw";
module_param_named(lower, mlcg_lower_name, charp, 0444);
MODULE_PARM_DESC(lower, "name of the raw MLC NAND MTD partition to guard (default \"rootfs-raw\")");

static char *mlcg_name = "rootfs";
module_param_named(name, mlcg_name, charp, 0444);
MODULE_PARM_DESC(name, "name of the guarded MTD device to create (default \"rootfs\")");

static unsigned int mlcg_pool_blocks = 128;
module_param_named(pool_blocks, mlcg_pool_blocks, uint, 0444);
MODULE_PARM_DESC(pool_blocks, "erase blocks at the start of the partition used as backup pool; format-time constant (default 128)");

static unsigned int mlcg_max_patches = 16;
module_param_named(max_patches, mlcg_max_patches, uint, 0444);
MODULE_PARM_DESC(max_patches, "live patches allowed before writes are refused until erases drain them (default 16)");

static unsigned int mlcg_cache_pages = 16;
module_param_named(cache_pages, mlcg_cache_pages, uint, 0444);
MODULE_PARM_DESC(cache_pages, "recently written lower pages kept in RAM as backup source (default 16)");

static bool mlcg_passthrough;
module_param_named(passthrough, mlcg_passthrough, bool, 0444);
MODULE_PARM_DESC(passthrough, "1 = write no BACKUP/ERASE records: NO power-loss protection, for experiments only (default 0)");

static bool mlcg_allow_slc;
module_param_named(allow_slc, mlcg_allow_slc, bool, 0444);
MODULE_PARM_DESC(allow_slc, "1 = also bind to non-MLC NAND, e.g. nandsim (default 0)");

/* ---- Instance ---- */

struct mlcguard {
	struct mtd_info mtd;		/* the exposed device */
	struct mtd_info *lower;		/* raw partition, reference held */
	struct mg_dev *core;
	struct mutex lock;		/* serializes every core call */
	u32 pool_blocks;
	u32 exposed_blocks;
	char *name;
	struct dentry *dbg_dir;
};

static DEFINE_MUTEX(mlcg_bind_lock);	/* protects the two below */
static struct mlcguard *mlcg;		/* the bound instance, or NULL */
static bool mlcg_exiting;

/*
 * Read by the MTD remove notifier, which runs under mtd_table_mutex and so
 * must not take mlcg_bind_lock (bind holds that while it takes
 * mtd_table_mutex).
 */
static struct mtd_info *mlcg_lower_mtd;
static atomic_t mlcg_lower_gone = ATOMIC_INIT(0);

static struct dentry *mlcg_dbg_root;

static void mlcg_bind_work_fn(struct work_struct *work);
static DECLARE_WORK(mlcg_bind_work, mlcg_bind_work_fn);

static inline struct mlcguard *to_mlcg(struct mtd_info *mtd)
{
	return container_of(mtd, struct mlcguard, mtd);
}

/* ---- Lower operations for the core ---- */

static loff_t mlcg_lower_ofs(const struct mlcguard *g, u32 blk, u32 page)
{
	return (loff_t)blk * g->lower->erasesize +
	       (loff_t)page * g->lower->writesize;
}

/*
 * Read @len bytes of page data (whole pages of one block, starting at @page)
 * and/or the first @ooblen free OOB bytes of @page. Returns 0, -EUCLEAN,
 * -EBADMSG (the buffers are filled) or another error.
 */
static int mlcg_lower_read(struct mlcguard *g, u32 blk, u32 page, u8 *data,
			   size_t len, u8 *oob, u32 ooblen)
{
	struct mtd_req_stats stats = { };
	struct mtd_oob_ops ops = { };
	unsigned int thr;
	int ret;

	if (atomic_read(&mlcg_lower_gone))
		return -ENODEV;
	if (!data && !oob)
		return 0;

	ops.mode = oob ? MTD_OPS_AUTO_OOB : MTD_OPS_PLACE_OOB;
	ops.len = data ? len : 0;
	ops.datbuf = data;
	ops.ooblen = oob ? ooblen : 0;
	ops.oobbuf = oob;
	ops.stats = &stats;

	ret = mtd_read_oob(g->lower, mlcg_lower_ofs(g, blk, page), &ops);
	if (ret == -EBADMSG)
		return -EBADMSG;
	if (ret && ret != -EUCLEAN)
		return ret;
	if (ops.retlen != ops.len || ops.oobretlen != ops.ooblen)
		return -EIO;
	/*
	 * Honour the exposed device's bitflip_threshold as well as the lower
	 * one's, so that tuning it on the guard device takes effect.
	 */
	thr = READ_ONCE(g->mtd.bitflip_threshold);
	if (ret == -EUCLEAN || (thr && stats.max_bitflips >= thr))
		return -EUCLEAN;
	return 0;
}

static int mlcg_lo_read(void *ctx, u32 blk, u32 page, u8 *data, u8 *oob,
			u32 ooblen)
{
	struct mlcguard *g = ctx;

	return mlcg_lower_read(g, blk, page, data, g->lower->writesize, oob,
			       ooblen);
}

/*
 * One request for a run of pages: the NAND layer then takes its lock and
 * selects the chip once, and can use sequential reads where the chip has
 * them.
 */
static int mlcg_lo_read_pages(void *ctx, u32 blk, u32 page, u32 npages,
			      u8 *data)
{
	struct mlcguard *g = ctx;

	return mlcg_lower_read(g, blk, page, data,
			       (size_t)npages * g->lower->writesize, NULL, 0);
}

static int mlcg_lo_write(void *ctx, u32 blk, u32 page, const u8 *data,
			 const u8 *oob, u32 ooblen)
{
	struct mlcguard *g = ctx;
	struct mtd_oob_ops ops = { };
	int ret;

	if (atomic_read(&mlcg_lower_gone))
		return -ENODEV;

	ops.mode = oob ? MTD_OPS_AUTO_OOB : MTD_OPS_PLACE_OOB;
	ops.len = g->lower->writesize;
	ops.datbuf = (u8 *)data;
	ops.ooblen = oob ? ooblen : 0;
	ops.oobbuf = (u8 *)oob;

	ret = mtd_write_oob(g->lower, mlcg_lower_ofs(g, blk, page), &ops);
	if (!ret && (ops.retlen != ops.len || ops.oobretlen != ops.ooblen))
		ret = -EIO;
	return ret;
}

static int mlcg_lo_erase(void *ctx, u32 blk)
{
	struct mlcguard *g = ctx;
	struct erase_info ei = { };

	if (atomic_read(&mlcg_lower_gone))
		return -ENODEV;
	ei.addr = (u64)blk * g->lower->erasesize;
	ei.len = g->lower->erasesize;
	return mtd_erase(g->lower, &ei);
}

static int mlcg_lo_isbad(void *ctx, u32 blk)
{
	struct mlcguard *g = ctx;

	if (atomic_read(&mlcg_lower_gone))
		return -ENODEV;
	return mtd_block_isbad(g->lower, (loff_t)blk * g->lower->erasesize);
}

static int mlcg_lo_markbad(void *ctx, u32 blk)
{
	struct mlcguard *g = ctx;

	if (atomic_read(&mlcg_lower_gone))
		return -ENODEV;
	return mtd_block_markbad(g->lower, (loff_t)blk * g->lower->erasesize);
}

static const struct mg_lower_ops mlcg_lower_ops = {
	.read_page	= mlcg_lo_read,
	.write_page	= mlcg_lo_write,
	.erase_block	= mlcg_lo_erase,
	.block_isbad	= mlcg_lo_isbad,
	.block_markbad	= mlcg_lo_markbad,
	.read_pages	= mlcg_lo_read_pages,
};

/* ---- Exposed MTD device ---- */

/*
 * _read returns max bitflips; mtd_read() turns a value >= bitflip_threshold
 * into -EUCLEAN. For a patched page (or a lower -EUCLEAN) return a value
 * that always crosses the threshold, so UBI scrubs the block.
 */
static int mlcg_euclean_bitflips(struct mtd_info *mtd)
{
	unsigned int v = max(mtd->ecc_strength, READ_ONCE(mtd->bitflip_threshold));

	if (v > INT_MAX)
		return INT_MAX;
	return v ? (int)v : 1;
}

static int mlcg_read(struct mtd_info *mtd, loff_t from, size_t len,
		     size_t *retlen, u_char *buf)
{
	struct mlcguard *g = to_mlcg(mtd);
	size_t done = 0;
	int worst = 0, err = 0;
	u32 chunk;

	mutex_lock(&g->lock);
	while (done < len) {
		chunk = (u32)min_t(size_t, len - done, mtd->erasesize);
		err = mg_read(g->core, from + done, chunk, buf + done);
		if (err == -EBADMSG || err == -EUCLEAN) {
			if (worst != -EBADMSG)
				worst = err;	/* EBADMSG beats EUCLEAN */
			err = 0;
		} else if (err) {
			break;
		}
		done += chunk;
	}
	if (worst == -EBADMSG)
		mtd->ecc_stats.failed++;
	else if (worst == -EUCLEAN)
		mtd->ecc_stats.corrected++;
	mutex_unlock(&g->lock);

	*retlen = done;
	if (err)
		return err;
	if (worst == -EBADMSG)
		return -EBADMSG;	/* buffer is filled anyway */
	if (worst == -EUCLEAN)
		return mlcg_euclean_bitflips(mtd);
	return 0;
}

static int mlcg_write(struct mtd_info *mtd, loff_t to, size_t len,
		      size_t *retlen, const u_char *buf)
{
	struct mlcguard *g = to_mlcg(mtd);
	size_t done = 0;
	u32 chunk, written;
	int err = 0;

	*retlen = 0;
	if (mtd_mod_by_ws(to, mtd) || mtd_mod_by_ws(len, mtd))
		return -EINVAL;

	mutex_lock(&g->lock);
	while (done < len) {
		chunk = (u32)min_t(size_t, len - done, mtd->erasesize);
		err = mg_write_ex(g->core, to + done, chunk, buf + done,
				  &written);
		done += written;
		if (err)
			break;
	}
	mutex_unlock(&g->lock);

	*retlen = done;
	return err;
}

static int mlcg_erase(struct mtd_info *mtd, struct erase_info *instr)
{
	struct mlcguard *g = to_mlcg(mtd);
	u64 addr = instr->addr, end = instr->addr + instr->len;
	int err = 0;

	if (mtd_mod_by_eb(instr->addr, mtd) || mtd_mod_by_eb(instr->len, mtd))
		return -EINVAL;

	mutex_lock(&g->lock);
	for (; addr < end; addr += mtd->erasesize) {
		err = mg_erase(g->core, mtd_div_by_eb(addr, mtd));
		if (err) {
			instr->fail_addr = addr;
			break;
		}
	}
	mutex_unlock(&g->lock);
	return err;
}

static int mlcg_block_isbad(struct mtd_info *mtd, loff_t ofs)
{
	struct mlcguard *g = to_mlcg(mtd);
	int ret;

	mutex_lock(&g->lock);
	ret = mg_isbad(g->core, mtd_div_by_eb(ofs, mtd));
	mutex_unlock(&g->lock);
	return ret;
}

static int mlcg_block_markbad(struct mtd_info *mtd, loff_t ofs)
{
	struct mlcguard *g = to_mlcg(mtd);
	int ret;

	mutex_lock(&g->lock);
	ret = mg_markbad(g->core, mtd_div_by_eb(ofs, mtd));
	if (!ret)
		mtd->ecc_stats.badblocks++;
	mutex_unlock(&g->lock);
	return ret;
}

/*
 * No write is in flight while g->lock is held: close the newest backup
 * record with a CLEAN record, so that the next attach does not promote it
 * (mg_sync() writes nothing if there is nothing to close).
 */
static void mlcg_mark_clean(struct mlcguard *g)
{
	int err = mg_sync(g->core);

	if (err && err != -EROFS)
		pr_warn_ratelimited("cannot mark the backup log clean (%d); the next attach promotes the newest backup\n",
				    err);
}

/* UBI calls this on sync(2), syncfs and unmount (ubi_sync()). */
static void mlcg_sync(struct mtd_info *mtd)
{
	struct mlcguard *g = to_mlcg(mtd);

	/* Every write is synchronous; then wait for the lower device. */
	mutex_lock(&g->lock);
	mlcg_mark_clean(g);
	if (!atomic_read(&mlcg_lower_gone))
		mtd_sync(g->lower);
	mutex_unlock(&g->lock);
}

/* Orderly reboot, halt or power-off: the MTD core registers the notifier. */
static void mlcg_reboot(struct mtd_info *mtd)
{
	struct mlcguard *g = to_mlcg(mtd);

	mutex_lock(&g->lock);
	mlcg_mark_clean(g);
	mutex_unlock(&g->lock);
}

static int mlcg_max_bad_blocks(struct mtd_info *mtd, loff_t ofs, size_t len)
{
	struct mlcguard *g = to_mlcg(mtd);

	if (atomic_read(&mlcg_lower_gone))
		return -ENODEV;
	return mtd_max_bad_blocks(g->lower,
				  (loff_t)g->pool_blocks * mtd->erasesize + ofs,
				  len);
}

static void mlcg_setup_mtd(struct mlcguard *g)
{
	struct mtd_info *mtd = &g->mtd, *lo = g->lower;

	mtd->name = g->name;
	mtd->type = MTD_NANDFLASH;	/* what makes UBI accept it */
	mtd->flags = MTD_CAP_NANDFLASH;
	mtd->owner = THIS_MODULE;
	mtd->dev.parent = lo->dev.parent;
	mtd->priv = g;

	mtd->size = (u64)g->exposed_blocks * lo->erasesize;
	mtd->erasesize = lo->erasesize;
	mtd->writesize = lo->writesize;
	mtd->writebufsize = lo->writesize;
	mtd->oobsize = 0;
	mtd->oobavail = 0;
	mtd->subpage_sft = 0;
	mtd->ecc_step_size = lo->ecc_step_size;
	mtd->ecc_strength = max(lo->ecc_strength, 1U);
	mtd->bitflip_threshold = lo->bitflip_threshold ?
				 lo->bitflip_threshold : mtd->ecc_strength;

	mtd->_read = mlcg_read;
	mtd->_write = mlcg_write;
	mtd->_erase = mlcg_erase;
	mtd->_block_isbad = mlcg_block_isbad;
	mtd->_block_markbad = mlcg_block_markbad;
	mtd->_sync = mlcg_sync;
	mtd->_reboot = mlcg_reboot;
	if (mtd_get_master(lo)->_max_bad_blocks)
		mtd->_max_bad_blocks = mlcg_max_bad_blocks;
}

/* ---- debugfs: mlcguard/<name>/stats ---- */

static int mlcg_stats_show(struct seq_file *m, void *unused)
{
	struct mlcguard *g = m->private;
	struct mg_stats st;

	mutex_lock(&g->lock);
	mg_get_stats(g->core, &st);
	mutex_unlock(&g->lock);

	seq_printf(m, "lower %s\n", g->lower->name);
	seq_printf(m, "pool_blocks %u\n", g->pool_blocks);
	seq_printf(m, "exposed_blocks %u\n", g->exposed_blocks);
	seq_printf(m, "passthrough %d\n", mlcg_passthrough ? 1 : 0);
	seq_printf(m, "seq %llu\n", (unsigned long long)st.seq);
	seq_printf(m, "backups %llu\n", (unsigned long long)st.backups);
	seq_printf(m, "patches_created %llu\n",
		   (unsigned long long)st.patches_created);
	seq_printf(m, "patch_reads %llu\n", (unsigned long long)st.patch_reads);
	seq_printf(m, "erase_records %llu\n",
		   (unsigned long long)st.erase_records);
	seq_printf(m, "pool_erases %llu\n", (unsigned long long)st.pool_erases);
	seq_printf(m, "patches_live %u\n", st.patches_live);
	if (st.pool_head == MG_NO_BLOCK)
		seq_puts(m, "pool_head none\n");
	else
		seq_printf(m, "pool_head %u\n", st.pool_head);
	seq_printf(m, "pool_bad %u\n", st.pool_bad);
	seq_printf(m, "readonly %u\n", st.readonly);
	seq_printf(m, "backup_reads %llu\n",
		   (unsigned long long)st.backup_reads);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mlcg_stats);

/* ---- Binding ---- */

static int mlcg_validate(struct mtd_info *lo, u32 *nblocks)
{
	u32 ppb, rem;
	u64 nb;

	if (!mtd_type_is_nand(lo)) {
		pr_err("\"%s\" is not NAND flash (type %u); refusing\n",
		       lo->name, lo->type);
		return -EINVAL;
	}
	if (!mlcg_allow_slc && (lo->type != MTD_MLCNANDFLASH ||
				(lo->flags & MTD_SLC_ON_MLC_EMULATION))) {
		pr_err("\"%s\" is not full-MLC NAND; refusing (allow_slc=1 overrides, e.g. for nandsim)\n",
		       lo->name);
		return -EINVAL;
	}
	if (!(lo->flags & MTD_WRITEABLE)) {
		pr_err("\"%s\" is read-only; refusing\n", lo->name);
		return -EROFS;
	}
	if (!mtd_has_oob(lo) || lo->numeraseregions) {
		pr_err("\"%s\": no OOB access or several erase regions; refusing\n",
		       lo->name);
		return -EINVAL;
	}
	if (!lo->writesize || !lo->erasesize || lo->erasesize % lo->writesize) {
		pr_err("\"%s\": bad geometry (erasesize %u, writesize %u)\n",
		       lo->name, lo->erasesize, lo->writesize);
		return -EINVAL;
	}
	ppb = lo->erasesize / lo->writesize;
	if (ppb < 8 || (ppb & 1) || ppb > MG_MAX_PPB) {
		pr_err("\"%s\": %u pages per block, need an even number >= 8\n",
		       lo->name, ppb);
		return -EINVAL;
	}
	if (lo->oobavail < MG_REC_HDR_SIZE) {
		pr_err("\"%s\": %u free OOB bytes per page, need %u\n",
		       lo->name, lo->oobavail, MG_REC_HDR_SIZE);
		return -EINVAL;
	}
	nb = div_u64_rem(lo->size, lo->erasesize, &rem);
	if (rem || nb > U32_MAX) {
		pr_err("\"%s\": size is not a whole number of blocks\n",
		       lo->name);
		return -EINVAL;
	}
	if (nb <= mlcg_pool_blocks) {
		pr_err("\"%s\": %llu blocks, not enough for a %u-block pool plus data\n",
		       lo->name, (unsigned long long)nb, mlcg_pool_blocks);
		return -EINVAL;
	}
	*nblocks = (u32)nb;
	return 0;
}

/* Called with mlcg_bind_lock held, never from the MTD notifier. */
static int mlcg_bind(void)
{
	struct mtd_info *lo, *other;
	struct mg_geometry geo;
	struct mg_params par;
	struct mlcguard *g;
	u32 nblocks, b;
	int err;

	lo = get_mtd_device_nm(mlcg_lower_name);
	if (IS_ERR(lo)) {
		pr_err("cannot get MTD device \"%s\" (%ld)\n",
		       mlcg_lower_name, PTR_ERR(lo));
		return PTR_ERR(lo);
	}
	err = mlcg_validate(lo, &nblocks);
	if (err)
		goto put_lower;

	/* UBI opens devices by name: a second "rootfs" would be ambiguous. */
	other = get_mtd_device_nm(mlcg_name);
	if (!IS_ERR(other)) {
		put_mtd_device(other);
		pr_err("an MTD device named \"%s\" already exists; refusing\n",
		       mlcg_name);
		err = -EEXIST;
		goto put_lower;
	}

	err = -ENOMEM;
	g = kzalloc(sizeof(*g), GFP_KERNEL);
	if (!g)
		goto put_lower;
	g->name = kstrdup(mlcg_name, GFP_KERNEL);
	if (!g->name)
		goto free_g;
	mutex_init(&g->lock);
	g->lower = lo;
	g->pool_blocks = mlcg_pool_blocks;
	g->exposed_blocks = nblocks - mlcg_pool_blocks;
	mlcg_setup_mtd(g);	/* before attach: lower reads use its threshold */

	geo.nblocks = nblocks;
	geo.pages_per_block = lo->erasesize / lo->writesize;
	geo.page_size = lo->writesize;
	geo.oob_avail = lo->oobavail;
	par.pool_blocks = mlcg_pool_blocks;
	par.max_patches = mlcg_max_patches;
	par.cache_pages = mlcg_cache_pages;
	par.passthrough = mlcg_passthrough ? 1 : 0;

	atomic_set(&mlcg_lower_gone, 0);
	WRITE_ONCE(mlcg_lower_mtd, lo);

	mutex_lock(&g->lock);
	err = mg_attach(&g->core, &geo, &par, &mlcg_lower_ops, g);
	if (!err) {
		for (b = 0; b < g->exposed_blocks; b++)
			if (mg_isbad(g->core, b) > 0)
				g->mtd.ecc_stats.badblocks++;
	}
	mutex_unlock(&g->lock);
	if (err) {
		pr_err("attach to \"%s\" failed (%d)\n", lo->name, err);
		goto unpublish;
	}

	err = mtd_device_register(&g->mtd, NULL, 0);
	if (err) {
		pr_err("registering \"%s\" failed (%d)\n", g->name, err);
		goto detach;
	}

	g->dbg_dir = debugfs_create_dir(g->name, mlcg_dbg_root);
	debugfs_create_file("stats", 0444, g->dbg_dir, g, &mlcg_stats_fops);

	mlcg = g;
	pr_info("guarding \"%s\" (mtd%d): %u blocks, pool %u, exposed %u blocks as \"%s\" (mtd%d)%s\n",
		lo->name, lo->index, nblocks, g->pool_blocks,
		g->exposed_blocks, g->name, g->mtd.index,
		mlcg_passthrough ? " in PASSTHROUGH mode (no power-loss protection)" : "");
	return 0;

detach:
	mutex_lock(&g->lock);
	mg_detach(g->core);
	g->core = NULL;
	mutex_unlock(&g->lock);
unpublish:
	WRITE_ONCE(mlcg_lower_mtd, NULL);
	mutex_destroy(&g->lock);
free_g:
	kfree(g->name);
	kfree(g);
put_lower:
	put_mtd_device(lo);
	return err;
}

static void mlcg_teardown(struct mlcguard *g)
{
	int err;

	debugfs_remove_recursive(g->dbg_dir);
	g->dbg_dir = NULL;

	err = mtd_device_unregister(&g->mtd);
	if (err) {
		/*
		 * Still in use. Keep everything: the device, the core state
		 * and the lower reference. A user holding the device also
		 * holds a reference on this module, so we only get here if
		 * the MTD core refuses for another reason.
		 */
		pr_err("cannot unregister \"%s\" (%d); keeping it\n",
		       g->name, err);
		return;
	}

	mutex_lock(&g->lock);
	mlcg_mark_clean(g);	/* no user left */
	mg_detach(g->core);
	g->core = NULL;
	mutex_unlock(&g->lock);
	put_mtd_device(g->lower);
	mutex_destroy(&g->lock);
	kfree(g->name);
	kfree(g);
}

static void mlcg_bind_work_fn(struct work_struct *work)
{
	mutex_lock(&mlcg_bind_lock);
	if (!mlcg_exiting && !mlcg)
		mlcg_bind();
	mutex_unlock(&mlcg_bind_lock);
}

/*
 * MTD notifier callbacks run with mtd_table_mutex held: no MTD device may
 * be registered or opened from here. Only match the name and defer.
 */
static void mlcg_notify_add(struct mtd_info *mtd)
{
	if (mtd->name && !strcmp(mtd->name, mlcg_lower_name))
		queue_work(system_long_wq, &mlcg_bind_work);
}

static void mlcg_notify_remove(struct mtd_info *mtd)
{
	if (mtd != READ_ONCE(mlcg_lower_mtd))
		return;
	/* Only possible if the NAND driver is forcibly unbound. */
	atomic_set(&mlcg_lower_gone, 1);
	pr_crit("lower device \"%s\" removed while in use; I/O now fails with -ENODEV\n",
		mtd->name);
}

static struct mtd_notifier mlcg_notifier = {
	.add	= mlcg_notify_add,
	.remove	= mlcg_notify_remove,
};

/* ---- Module init / exit ---- */

static int __init mlcguard_init(void)
{
	if (!mlcg_lower_name || !*mlcg_lower_name || !mlcg_name ||
	    !*mlcg_name || !strcmp(mlcg_lower_name, mlcg_name)) {
		pr_err("lower and name must be set and differ\n");
		return -EINVAL;
	}
	if (mlcg_pool_blocks < 2) {
		pr_err("pool_blocks must be at least 2\n");
		return -EINVAL;
	}

	mlcg_dbg_root = debugfs_create_dir(KBUILD_MODNAME, NULL);
	register_mtd_user(&mlcg_notifier);
	/*
	 * If the lower device exists already, the notifier has queued the
	 * bind: finish it so the guarded device exists when modprobe returns.
	 */
	flush_work(&mlcg_bind_work);
	return 0;
}

static void __exit mlcguard_exit(void)
{
	struct mlcguard *g;

	mutex_lock(&mlcg_bind_lock);
	mlcg_exiting = true;
	mutex_unlock(&mlcg_bind_lock);

	/* unregister_mtd_user() calls ->remove for every device: not a loss */
	WRITE_ONCE(mlcg_lower_mtd, NULL);
	unregister_mtd_user(&mlcg_notifier);
	cancel_work_sync(&mlcg_bind_work);

	mutex_lock(&mlcg_bind_lock);
	g = mlcg;
	mlcg = NULL;
	mutex_unlock(&mlcg_bind_lock);

	if (g)
		mlcg_teardown(g);
	debugfs_remove_recursive(mlcg_dbg_root);
}

module_init(mlcguard_init);
module_exit(mlcguard_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Paired-page power-loss protection for MLC NAND below UBI");
MODULE_AUTHOR("Vicy-DE <maier_victor@web.de>");
MODULE_VERSION("0.1");
