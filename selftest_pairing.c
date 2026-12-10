// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * selftest_pairing.c - checks the dist3 pairing rule, the pool slot mapping,
 * the userspace CRC and the on-flash record header of the mlcguard core.
 *
 *   gcc -std=gnu11 -Wall -Wextra -Werror -DMG_USERSPACE \
 *       selftest_pairing.c mlcguard_core.c -o selftest_pairing
 */
#include "mlcguard_core.h"

static int failures;

#define CHECK(cond, ...)						\
	do {								\
		if (!(cond)) {						\
			failures++;					\
			fprintf(stderr, "FAIL %s:%d: ", __FILE__, __LINE__); \
			fprintf(stderr, __VA_ARGS__);			\
			fputc('\n', stderr);				\
		}							\
	} while (0)

static void check_ppb(u32 ppb)
{
	u32 n, nlower = 0, nupper = 0, slot;
	u8 *partner_of = calloc(ppb, 1);	/* times a lower page is used */

	for (n = 0; n < ppb; n++) {
		int lower = mg_page_is_lower(n, ppb);
		int q = mg_partner_lower(n, ppb);
		int expect_lower = (n == 0) || ((n & 1) && n != ppb - 1);

		CHECK(lower == expect_lower, "ppb %u page %u: is_lower %d", ppb, n, lower);
		if (lower) {
			nlower++;
			CHECK(q == -1, "ppb %u lower page %u: partner %d", ppb, n, q);
			continue;
		}
		nupper++;
		if (n == 2)
			CHECK(q == 0, "ppb %u: partner(2) = %d", ppb, q);
		else if (n == ppb - 1)
			CHECK(q == (int)ppb - 3, "ppb %u: partner(last) = %d", ppb, q);
		else
			CHECK(q == (int)n - 3, "ppb %u: partner(%u) = %d", ppb, n, q);
		CHECK(q >= 0 && (u32)q < n, "ppb %u: partner(%u) = %d not before it", ppb, n, q);
		if (q >= 0 && (u32)q < ppb) {
			CHECK(mg_page_is_lower((u32)q, ppb) == 1,
			      "ppb %u: partner(%u) = %d is not a lower page", ppb, n, q);
			partner_of[q]++;
		}
	}
	CHECK(nlower == ppb / 2 && nupper == ppb / 2,
	      "ppb %u: %u lower / %u upper pages", ppb, nlower, nupper);
	/* bijection: every lower page is the partner of exactly one upper page */
	for (n = 0; n < ppb; n++)
		if (mg_page_is_lower(n, ppb) == 1)
			CHECK(partner_of[n] == 1, "ppb %u: lower page %u is partner %u times",
			      ppb, n, partner_of[n]);

	/* pool slots: exactly the lower pages, ascending */
	CHECK(mg_pool_slots(ppb) == ppb / 2, "ppb %u: %u slots", ppb, mg_pool_slots(ppb));
	for (slot = 0; slot < mg_pool_slots(ppb); slot++) {
		u32 pg = mg_slot_page(slot);

		CHECK(pg < ppb && mg_page_is_lower(pg, ppb) == 1,
		      "ppb %u: slot %u -> page %u is not lower", ppb, slot, pg);
		if (slot)
			CHECK(pg > mg_slot_page(slot - 1), "ppb %u: slots not ascending", ppb);
	}
	free(partner_of);
	printf("ppb %3u: %u lower, %u upper, bijection and slot map %s\n",
	       ppb, nlower, nupper, failures ? "FAILED" : "ok");
}

/* The definition of crc32_le(): one bit at a time. */
static u32 crc_bitwise(u32 crc, const u8 *p, size_t len)
{
	int k;

	while (len--) {
		crc ^= *p++;
		for (k = 0; k < 8; k++)
			crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1)));
	}
	return crc;
}

/* mg_crc32_le() against the definition: every length and start alignment. */
static void check_crc(void)
{
	u8 buf[300];
	u32 seed = 0x12345678, off, len;

	for (off = 0; off < sizeof(buf); off++) {
		seed = seed * 1664525u + 1013904223u;
		buf[off] = (u8)(seed >> 24);
	}
	for (off = 0; off < 9; off++)
		for (len = 0; len + off <= sizeof(buf); len++)
			CHECK(mg_crc32_le(seed ^ len, buf + off, len) ==
			      crc_bitwise(seed ^ len, buf + off, len),
			      "crc of %u bytes at offset %u", len, off);
}

/*
 * The header of the record below as version 0.1 wrote it.
 * The on-flash format is frozen: if this changes, existing pools no longer
 * attach.
 */
static const u8 golden_hdr[MG_REC_HDR_SIZE] = {
	0x4D, 0x47, 0x01, 0x02, 0x04, 0x03, 0x02, 0x01,
	0x0D, 0x0C, 0x0B, 0x0A, 0xFD, 0x00, 0x07, 0x00,
	0x3A, 0xA3, 0xB9, 0x8B, 0x9C, 0xDF, 0xBA, 0x3D,
};

int main(void)
{
	static const u8 vec[] = "123456789";
	u8 oob[MG_REC_HDR_SIZE], page[64];
	struct mg_rec_hdr h, d;

	check_ppb(8);
	check_ppb(64);
	check_ppb(256);

	/* invalid input */
	CHECK(mg_page_is_lower(0, 7) == -EINVAL, "odd ppb accepted");
	CHECK(mg_page_is_lower(0, 6) == -EINVAL, "ppb < 8 accepted");
	CHECK(mg_page_is_lower(8, 8) == -EINVAL, "page >= ppb accepted");
	CHECK(mg_partner_lower(256, 256) == -EINVAL, "partner of page >= ppb");

	/* CRC convention: kernel crc32_le(~0, ...), no final inversion */
	CHECK(mg_crc32_le(~0u, vec, 9) == 0x340BC6D9u, "crc32_le(~0, \"123456789\") = %08x",
	      mg_crc32_le(~0u, vec, 9));
	check_crc();

	/* record round trip */
	memset(page, 0xA5, sizeof(page));
	h.magic = MG_REC_MAGIC;
	h.version = MG_REC_VERSION;
	h.type = MG_REC_BACKUP;
	h.seq = 0x01020304;
	h.tblock = 0x0A0B0C0D;
	h.tpage = 253;
	h.count = 7;
	h.dcrc = mg_crc32_le(~0u, page, sizeof(page));
	mg_rec_encode(oob, &h);
	CHECK(oob[0] == 'M' && oob[1] == 'G', "magic bytes %02x %02x", oob[0], oob[1]);
	CHECK(!memcmp(oob, golden_hdr, sizeof(oob)), "record header differs from the golden one");
	CHECK(mg_rec_decode(oob, page, sizeof(page), &d) == 0, "decode failed");
	CHECK(d.seq == h.seq && d.tblock == h.tblock && d.tpage == h.tpage &&
	      d.count == h.count && d.type == h.type, "decode mismatch");
	page[5] ^= 1;
	CHECK(mg_rec_decode(oob, page, sizeof(page), &d) == -EBADMSG, "dcrc not checked");
	page[5] ^= 1;
	oob[9] ^= 0x10;
	CHECK(mg_rec_decode(oob, page, sizeof(page), &d) == -EBADMSG, "hcrc not checked");
	memset(oob, 0xFF, sizeof(oob));
	CHECK(mg_rec_decode(oob, NULL, 0, &d) == -ENOENT, "erased OOB is a record");

	if (failures) {
		printf("selftest_pairing: %d FAILURE(S)\n", failures);
		return 1;
	}
	printf("selftest_pairing: all checks passed\n");
	return 0;
}
