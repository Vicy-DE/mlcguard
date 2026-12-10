# mlcguard

A Linux kernel module that protects MLC NAND flash against paired-page
corruption on power loss. It is a stacked MTD device: it sits between a raw
MLC NAND partition and UBI, and it keeps a small log of page copies, so that
a page damaged by a power cut can be served from its copy until UBI has moved
the data away.

```
  UBIFS
  UBI                       unmodified
  mlcguard   "rootfs"       MTD_NANDFLASH, exposed blocks        <- this module
  raw NAND   "rootfs-raw"   MTD_MLCNANDFLASH partition: [ pool | data blocks ]
```

Status: experimental. The protocol core passes the userspace power-cut
simulator in `../test/sim` (see "Testing"), and the module builds without
warnings against Linux 6.12 (Debian) and 6.18 (Armbian) for 32-bit ARM.
`../test/qemu` runs it below the stock Debian UBI and UBIFS on a simulated
MLC device. It has not been validated on hardware, and the pairing scheme of
the target chip is an assumption (see "Limitations").

## Why

An MLC NAND cell stores two bits, and the two bits belong to two different
pages: a *lower* page, programmed first, and an *upper* page, programmed
later. Programming the upper page moves the charge of cells that already hold
the lower page's data. If power fails during that program, the lower page can
become unreadable, although it was written and acknowledged long before.

UBI and UBIFS assume that a power cut damages only the page being written.
Mainline UBI therefore refuses MLC NAND (`MTD_MLCNANDFLASH`). mlcguard
restores that assumption: before it programs an upper page, it writes a copy
of the paired lower page to a backup pool. After a power cut, the newest copy
replaces the lower page until the block is erased. The device it exposes has
type `MTD_NANDFLASH`, and UBI accepts it.

## Architecture

| File | Purpose |
|---|---|
| `mlcguard_core.c`, `mlcguard_core.h` | The protocol: pairing, backup pool, patches, attach and recovery. Plain C with no kernel dependency. |
| `mlcguard_compat.h` | The only file that knows whether the core is built for the kernel or for userspace: integer types, allocation, CRC-32, 64-bit division, logging. |
| `mlcguard_main.c` | Kernel glue: module parameters, MTD notifier and binding, the exposed `mtd_info`, the lock, debugfs. No protocol logic. |
| `selftest_pairing.c`, `selftest_core.c` | Userspace tests of the core (`make check`). |
| `Kbuild`, `Makefile`, `dkms.conf` | Build files. |

The core talks to the flash through five callbacks (`struct mg_lower_ops`:
read page, write page, erase, isbad, markbad) plus an optional multi-page
read. The kernel glue implements them with `mtd_read_oob()`,
`mtd_write_oob()`, `mtd_erase()`, `mtd_block_isbad()` and
`mtd_block_markbad()`; the simulator implements them with a RAM model of the
flash. The code that runs in the kernel is therefore the code that is put
through the power-cut tests.

The core is not thread-safe. The glue serializes every call with one mutex.
That is also what the protocol needs: at most one upper-page program is in
flight, so only the newest backup can belong to an interrupted program.

The only subsystem header used is `linux/mtd/mtd.h`. There is no dependency
on NAND, UBI or block layer internals.

## Pairing

mlcguard assumes distance-3 pairing. For ppb pages per block (even, ≥ 8):

- **Lower pages:** page 0, and every odd page except the last one.
- **Upper pages:** every even page ≥ 2, and the last page (ppb − 1).
- **Partners:** partner(2) = 0, partner(ppb − 1) = ppb − 3, and
  partner(n) = n − 3 for even n ≥ 4.

For 256 pages per block the lower pages are 0, 1, 3, …, 253 and the upper
pages are 2, 4, …, 254, 255: a bijection.

Linux's `nand_pairing_dist3_get_info()` reports page ppb − 1 as a lower page,
which contradicts its own `get_wunit()`. mlcguard follows `get_wunit()`.

## On-flash protocol

### Pool

- Lower blocks `0 … pool_blocks − 1` of the partition are the backup pool, a
  circular log. Exposed block `b` is lower block `pool_blocks + b`.
- Records are written to the lower pages of pool blocks only: slot 0 is page
  0, and slot *s* is page 2s − 1. A 256-page block has 128 slots. Upper pages
  of the pool are never programmed, so writing the pool cannot damage the
  pool.
- The *head* is the pool block that records are appended to. All live state
  is in the head.

### Record

A record is one page of data plus a 24-byte header in the first free OOB
bytes (`MTD_OPS_AUTO_OOB`, so the header is ECC-protected with the page):

| Offset | Field | |
|---|---|---|
| 0 | le16 magic | `0x474D` (bytes `M`, `G`) |
| 2 | u8 version | 1 |
| 3 | u8 type | 1 START, 2 BACKUP, 3 PATCH, 4 ERASE, 5 CLEAN |
| 4 | le32 seq | strictly increasing over all records; 0 is invalid |
| 8 | le32 tblock | lower block number |
| 12 | le16 tpage | |
| 14 | le16 count | START: number of PATCH records that follow |
| 16 | le32 dcrc | `crc32_le(~0, data, page_size)` |
| 20 | le32 hcrc | `crc32_le(~0, header[0..19], 20)` |

The CRC is the kernel's `crc32_le()` with seed `~0` and no final inversion
(`"123456789"` gives `0x340BC6D9`).

| Type | Meaning | Data page |
|---|---|---|
| START | Slot 0 of every pool block. `count` PATCH records follow. | descriptor |
| BACKUP | Copy of lower page `tpage` of block `tblock`, made before its upper partner is programmed. | the page |
| PATCH | Live replacement for a damaged lower page. | the page |
| ERASE | Data block `tblock` is about to be erased. | descriptor |
| CLEAN | The upper page program after the newest BACKUP (`tblock`, `tpage`) completed. | descriptor |

The descriptor is 32 bytes at the start of an otherwise zero page:
`"MLCGUARD"`, descriptor version, pool_blocks, pages per block, page size,
number of blocks, record type. Attach refuses a pool whose START descriptor
names a different pool size or geometry, because a changed `pool_blocks`
would shift every exposed block.

### Write

`mg_write()` takes page-aligned requests and handles each page in turn.

- **Lower page:** program it. Keep its content as the backup source for its
  upper partner (see below).
- **Upper page n** with lower partner q:
  1. Take the content of q from the first of these that has it: the live
     patch of q; the request buffer, if q was programmed earlier in the same
     request; the cache of recently written lower pages; the flash. If the
     flash read is uncorrectable, there is nothing to back up: log it and
     go on.
  2. Append BACKUP(q) to the pool.
  3. Program page n. On success the BACKUP is marked done (in RAM).

A request that covers a lower page and its partner needs neither the cache
nor a read: the lower page is cached only if its partner is not part of the
request. The cache (`cache_pages` entries, LRU) covers the pages at the end
of a request.

If the program of an upper page fails with an I/O error, its partner may be
disturbed too. The backup just written becomes a live patch and is persisted
with a PATCH record.

### Sync and clean shutdown

`mg_sync()` appends CLEAN if the newest record is a BACKUP marked done.
Otherwise it does nothing, so it can be called often. The glue calls it from
the MTD `_sync` hook (UBI's `ubi_sync()`: `sync(2)`, `syncfs`, unmount), from
the `_reboot` hook (orderly reboot, halt, power-off) and on unbind. After a
clean shutdown, attach promotes nothing.

### Read

- A page with a live patch is served from RAM, and the read returns
  `-EUCLEAN`. UBI then scrubs the block: it copies the data elsewhere and
  erases the block, which drops the patch.
- Other pages are read from flash. Consecutive whole pages up to the next
  patch or the end of the block go to the lower device as one request.
- `-EBADMSG` beats `-EUCLEAN`, which beats 0. The buffer is always filled.

### Erase and markbad

If the block has a live patch, or the newest record is a BACKUP of it:
append ERASE(block) first, then erase. The record stops a stale copy from
being promoted onto the block's next contents. The patches and cache entries
of the block are dropped. `mg_markbad()` retires a block's patches in the
same way; they would occupy patch slots forever otherwise.

### Pool advance

When the head is full, the next record starts a new head:

1. Take the next good pool block after the head and erase it.
2. Write START(count = live patches) and one PATCH record per live patch.

The old head is not touched, so a power cut at any point leaves either the
old head or the complete new one. A pool block holds START, the live patches
and `slots − 1 − patches` further records: 127 backups per block when there
are no patches.

### Attach

1. Check every pool block with `block_isbad` and read slot 0 of each good
   one. If slot 0 holds no valid record, read on to the first valid record;
   a block ranks by the seq of its first record. Any read error other than
   an ECC failure aborts the attach.
2. Replay the block with the highest seq, slot by slot. START resets the
   patch set, PATCH adds a patch, ERASE drops the patches of its block,
   BACKUP is remembered, CLEAN only becomes the newest record. A slot
   without a valid record is skipped: a damaged record loses its own
   information and never hides the records behind it.
3. If the advance that filled this block did not finish (START or one of its
   PATCH records is missing and nothing was appended after them), the power
   was cut during the advance. The block then holds copies only: fall back
   to the block with the next-highest seq.
4. If the newest record is a BACKUP, promote it to a live patch,
   unconditionally: its lower page may read correctly now and still be weak.
5. Drop patches that the flash proves stale (below).
6. Start a new head. Attach never resumes writing inside a block.

If no pool block holds a valid record, attach formats the pool: it starts a
head in the first good pool block with seq 1.

**Stale-patch check.** The patch of lower page q is dropped if

- q reads correctly and holds data that is neither all-0xFF nor equal to the
  patch. An interrupted program cannot turn a page into a different valid
  ECC codeword, so the block was erased and rewritten; or
- q and its upper partner both read correctly as all-0xFF: the block was
  erased. (q alone proves nothing: a wrecked page can pass the NAND layer's
  erased-page check.)

This check uses the flash only, so it also catches a patch whose ERASE
record was lost. During operation, programming a page that still has a live
patch has the same effect: the block's patches are dropped first.

### Read-only states

| `readonly` | State | Write | Erase, markbad | Cleared |
|---|---|---|---|---|
| 0 | read-write | yes | yes | |
| 1 | Hard: fewer than 2 good pool blocks, sequence numbers exhausted, or more live patches than a pool block can hold | `-EROFS` | `-EROFS` | on the next attach, if the cause is gone |
| 2 | Patch limit: more than `max_patches` live patches | `-EROFS`, no flash I/O | yes | as soon as erases have drained the patches |

Reads always work. UBI reaches the patch limit only if patched blocks are
never scrubbed, i.e. never read.

### Pool errors

- A pool block whose erase or program fails with `-EIO` is marked bad and
  retired. Other errors are returned and retire nothing.
- A program failure in the head first moves the live state to a new head,
  and only then retires the old one.
- Every write attempt consumes its slot and a sequence number.

### Passthrough

With `passthrough=1` no BACKUP and no ERASE records are written, so there is
no protection. Attach, promotion and patches work as usual. It exists as the
control group for power-cut tests.

### Format compatibility

The format has version 1 in both the record header and the descriptor. Pools
written by any earlier build of this module attach unchanged;
`selftest_pairing` pins the header bytes. Builds from before the CLEAN
record existed stop their replay at the first CLEAN, so going back to one of
those needs a re-format (erase the pool blocks, then `ubiformat` the guarded
device).

## Module parameters

All parameters are read-only after load (`/sys/module/mlcguard/parameters/`).

| Parameter | Default | Meaning |
|---|---|---|
| `lower` | `rootfs-raw` | Name of the raw MTD partition to guard. |
| `name` | `rootfs` | Name of the exposed device. Binding is refused if a device with this name exists. |
| `pool_blocks` | 128 | Blocks at the start of `lower` used as the backup pool. **Format-time constant.** To change it, erase the pool blocks and re-format UBI. |
| `max_patches` | 16 | More live patches than this make the device refuse writes until erases have drained them. Clamped to slots − 2. |
| `cache_pages` | 16 | RAM cache of recently written lower pages, the backup source for their partners. 0 disables it. |
| `passthrough` | 0 | 1 = no protection (see above). |
| `allow_slc` | 0 | 1 = also bind to SLC NAND, e.g. `nandsim` or a simulator. By default only full-MLC NAND is accepted. |

Memory: `2 + cache_pages + max_patches` page buffers, allocated at attach
(272 KiB with the defaults and 8 KiB pages). The I/O path does not allocate.

## Use

```sh
modprobe mlcguard            # binds as soon as "rootfs-raw" exists
ubiattach -p /dev/mtdN       # N: the "rootfs" device
```

- The MTD notifier only matches the name and queues a work item, which
  validates the lower device (NAND, MLC unless `allow_slc`, writeable, even
  pages per block ≥ 8, ≥ 24 free OOB bytes, more than `pool_blocks` blocks),
  attaches the core and registers the exposed device. If `lower` exists when
  the module is loaded, the device exists when `modprobe` returns.
- An initramfs must wait for the exposed device before it attaches UBI.
  `ubi.mtd=rootfs` on the kernel command line races the binding if UBI is
  built in.
- Never write, erase or `ubiformat` the raw partition while mlcguard is
  bound to it. Run `ubiformat` on the guarded device.
- `rmmod` is refused while UBI or `/dev/mtdN` holds the device. On unload
  the backup log is marked clean.

### The exposed MTD device

- `type MTD_NANDFLASH`, `flags MTD_CAP_NANDFLASH`, the erase and write sizes
  of the lower device, no OOB (`oobsize 0`), no subpages.
- A read that hits a patched page, or that the lower device reports as
  `-EUCLEAN`, returns `max(ecc_strength, bitflip_threshold)` bitflips, so
  that `mtd_read()` reports `-EUCLEAN` whatever the threshold is.
- `bitflip_threshold` can be tuned on either device; the smaller value
  takes effect.
- `ecc_stats.corrected` and `failed` count reads that returned `-EUCLEAN`
  and `-EBADMSG`. `badblocks` is counted at bind time and on markbad.
- `_max_bad_blocks` is forwarded if the lower device has it.

### debugfs

`/sys/kernel/debug/mlcguard/<name>/stats`, one `key value` pair per line:

| Key | Meaning |
|---|---|
| `lower`, `pool_blocks`, `exposed_blocks`, `passthrough` | configuration |
| `seq` | sequence number of the newest record |
| `backups`, `erase_records`, `pool_erases` | records written and pool blocks erased since attach |
| `patches_created`, `patch_reads` | patches created and pages served from a patch since attach |
| `patches_live` | live patches now |
| `pool_head` | current head block, or `none` |
| `pool_bad` | bad or retired pool blocks |
| `readonly` | 0, 1 or 2 (see "Read-only states") |
| `backup_reads` | backups whose source had to be read from flash since attach; if it grows as fast as `backups`, raise `cache_pages` |

For monitoring: `readonly 1`, or `pool_bad` close to `pool_blocks − 2`, is
fatal. `readonly 2` or a `patches_live` that stays above 0 means UBI has not
scrubbed the patched blocks: read the device once (a patrol read).

### Kernel log

| Level | Events |
|---|---|
| err | The device turned read-only; a pool block failed and could not be marked bad; a patch could not be created or persisted; attach found no complete pool block or could not write the pool. |
| warning | A pool block was retired; an upper-page program failed and its partner is now patched; a lower page was uncorrectable before its backup; the patch limit is reached; a pool is formatted over unreadable pages. |
| notice | Recovery after a power cut: the newest backup was promoted, an interrupted pool advance was skipped, a damaged START was skipped, a stale patch was dropped, the patch limit cleared; first-use format. |
| info | One line per attach and per live patch at attach. |

Messages that an I/O request can trigger are rate-limited.

## Build and install

```sh
# Cross-build on a PC (defaults: ARCH=arm CROSS_COMPILE=arm-linux-gnueabihf-)
make KDIR=/path/to/kernel-build-or-headers

# On the target, with DKMS (builds natively through Kbuild)
dkms add .
dkms install mlcguard/0.1
```

`make W=1` is warning-free against Debian's 6.12 and Armbian's 6.18 headers
(armhf).

## Testing

```sh
make check        # userspace self tests of the core
make check-san    # the same under ASan and UBSan
```

- `selftest_pairing` checks the pairing bijection, the slot map, the CRC
  against a bit-by-bit reference, and the record header against a fixed
  byte sequence.
- `selftest_core` runs the core on a RAM model of MLC NAND that enforces the
  NAND rules (ascending programs, no reprogramming, lower pages only in the
  pool) and destroys the partner of a torn upper page. A UBI-like client
  writes, erases and scrubs through thousands of random power cuts, also
  during attach. After every cut each acknowledged page must read back
  correctly, an erased block must never serve a patch, and scrubbing must
  leave no patch. Further runs cover `mg_sync()`, damaged pool records,
  clean reboots, the patch limit, and the read and write fast paths. With
  `passthrough=1` the same test detects the losses.

`../test/sim` is the larger power-cut simulator: an independent NAND model
with torn writes, bad blocks, program and erase failures and bitflips, a
ledger that checks every acknowledged page after every reboot, directed
tests, and a pass-through guard that proves the harness detects loss.
`../test/qemu` boots the module in QEMU below Debian's UBI and UBIFS.

### Cost

Measured in the simulator (20000 power cuts, 13.2 million pages written,
256 pages per block, 3 open blocks, `cache_pages` 8):

| Per page written | |
|---|---|
| page programs | 1.51 (1.0 for the data, 0.5 for the backup of every upper page) |
| pool erases | 0.0048 (one per 127 backups: about one pool block per data block written) |
| backups read back from flash | 0.003, i.e. 0.6 % of the backups (cold cache after an attach) |

The pool blocks wear much faster than the data blocks: every data block
written costs about one pool erase, spread over `pool_blocks` blocks.
`pool_erases` and `pool_bad` track it.

## Limitations

- **The pairing scheme is assumed.** If the chip pairs pages differently,
  there is no protection. It must be confirmed on the bench for each chip.
- **Only the paired lower page is protected.** Other damage from a power cut
  (to neighbouring cells, for example) is not covered.
- **Pool wear** bounds the write life of the device (see "Cost").
- **One scrub per unclean boot.** After a power cut, panic or watchdog
  reset, the newest backup is promoted even if its program had completed,
  and UBI scrubs that block when it reads it.
- **A patch lives until UBI erases the block**, and UBI scrubs a block only
  when it reads it. Without reads, patches accumulate up to the patch
  limit. UBI turns itself read-only on the first refused write and must be
  re-attached once the patches have drained.
- **Damaged pool records** are outside the fault model (the pool is written
  in lower pages only). A lost PATCH record loses that patch: the page then
  reads `-EBADMSG`, or, if the wrecked page passes the erased-page check, as
  0xFF without an error. A lost ERASE record is caught by the stale-patch
  check, unless the page was rewritten with all-0xFF data or its new program
  was itself interrupted.
- **Formatting** restarts at seq 1. A record that was unreadable at format
  time and becomes readable again before its block is reused would outrank
  the new pool.
- **The boot loader does not apply patches.** A boot loader that reads the
  raw partition right after a power cut may hit the damaged page.
- **One instance** per module load. If the lower device is removed by force
  (driver unbind), I/O fails with `-ENODEV` until the module is reloaded.
- **nandsim** needs `allow_slc=1` and a chip with at least 24 free OOB bytes
  per page.

## License

GPL-2.0-or-later. Every source file carries an SPDX identifier.
