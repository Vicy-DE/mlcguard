// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * null_guard: a trivial pass-through implementation of the mlcguard core API
 * with NO paired-page protection. It exists to prove the harness: under power
 * cuts the harness must report lost acknowledged pages against it, and with
 * cuts disabled it must report none.
 */
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include "mlcguard_core.h"

struct mg_dev {
	struct mg_geometry g;
	struct mg_params p;
	struct mg_lower_ops ops;
	void *ctx;
	u8 *bounce;
	u64 size;
};

int mg_page_is_lower(u32 page, u32 ppb)
{
	if (page == 0)
		return 1;
	if (page == ppb - 1)
		return 0;
	return page & 1;
}

int mg_partner_lower(u32 page, u32 ppb)
{
	if (mg_page_is_lower(page, ppb))
		return -1;
	if (page == 2)
		return 0;
	if (page == ppb - 1)
		return (int)ppb - 3;
	return (int)page - 3;
}

int mg_attach(struct mg_dev **out, const struct mg_geometry *geo,
	      const struct mg_params *par, const struct mg_lower_ops *ops, void *ctx)
{
	struct mg_dev *d;

	if (!out || !geo || !par || !ops || par->pool_blocks >= geo->nblocks ||
	    !geo->page_size || geo->pages_per_block < 4)
		return -EINVAL;
	d = calloc(1, sizeof(*d));
	if (!d)
		return -ENOMEM;
	d->g = *geo;
	d->p = *par;
	d->ops = *ops;
	d->ctx = ctx;
	d->bounce = malloc(geo->page_size);
	if (!d->bounce) {
		free(d);
		return -ENOMEM;
	}
	d->size = (u64)(geo->nblocks - par->pool_blocks) * geo->pages_per_block * geo->page_size;
	*out = d;
	return 0;
}

void mg_detach(struct mg_dev *d)
{
	if (!d)
		return;
	free(d->bounce);
	free(d);
}

u32 mg_exposed_blocks(const struct mg_dev *d)
{
	return d->g.nblocks - d->p.pool_blocks;
}

static void split(const struct mg_dev *d, u64 off, u32 *blk, u32 *page, u32 *in)
{
	u64 pg = off / d->g.page_size;

	*in = (u32)(off % d->g.page_size);
	*page = (u32)(pg % d->g.pages_per_block);
	*blk = (u32)(pg / d->g.pages_per_block) + d->p.pool_blocks;
}

int mg_read(struct mg_dev *d, u64 off, u32 len, u8 *buf)
{
	int worst = 0;

	if (off > d->size || len > d->size - off)
		return -EINVAL;
	while (len) {
		u32 blk, page, in, n;
		int rc;

		split(d, off, &blk, &page, &in);
		n = d->g.page_size - in;
		if (n > len)
			n = len;
		if (in == 0 && n == d->g.page_size) {
			rc = d->ops.read_page(d->ctx, blk, page, buf, NULL, 0);
		} else {
			rc = d->ops.read_page(d->ctx, blk, page, d->bounce, NULL, 0);
			memcpy(buf, d->bounce + in, n);
		}
		if (rc == -EBADMSG)
			worst = -EBADMSG;
		else if (rc == -EUCLEAN && worst == 0)
			worst = -EUCLEAN;
		else if (rc < 0 && rc != -EUCLEAN)
			return rc;
		off += n;
		buf += n;
		len -= n;
	}
	return worst;
}

int mg_write(struct mg_dev *d, u64 off, u32 len, const u8 *buf)
{
	if (off % d->g.page_size || len % d->g.page_size)
		return -EINVAL;
	if (off > d->size || len > d->size - off)
		return -EINVAL;
	while (len) {
		u32 blk, page, in;
		int rc;

		split(d, off, &blk, &page, &in);
		rc = d->ops.write_page(d->ctx, blk, page, buf, NULL, 0);
		if (rc)
			return rc;
		off += d->g.page_size;
		buf += d->g.page_size;
		len -= d->g.page_size;
	}
	return 0;
}

int mg_erase(struct mg_dev *d, u32 block)
{
	if (block >= mg_exposed_blocks(d))
		return -EINVAL;
	return d->ops.erase_block(d->ctx, block + d->p.pool_blocks);
}

int mg_isbad(struct mg_dev *d, u32 block)
{
	if (block >= mg_exposed_blocks(d))
		return -EINVAL;
	return d->ops.block_isbad(d->ctx, block + d->p.pool_blocks);
}

int mg_markbad(struct mg_dev *d, u32 block)
{
	if (block >= mg_exposed_blocks(d))
		return -EINVAL;
	return d->ops.block_markbad(d->ctx, block + d->p.pool_blocks);
}

int mg_sync(struct mg_dev *d)
{
	return d ? 0 : -EINVAL;
}

void mg_get_stats(const struct mg_dev *d, struct mg_stats *s)
{
	(void)d;
	memset(s, 0, sizeof(*s));
}
