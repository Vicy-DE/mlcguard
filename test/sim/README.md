# mlcguard power-cut simulator (userspace)

This harness puts the `mlcguard` core under thousands of simulated power cuts
and checks that acknowledged data survives. Everything runs in userspace and
nothing touches hardware. The simulated flash is a RAM model of an MLC NAND
with paired pages.

```
sim/
  simnand.{h,c}   MLC NAND model implementing struct mg_lower_ops, with cut injection
  workload.{h,c}  UBI-like workload, ledger (oracle), verification, scrubbing
  cutloop.c       crash loop CLI (run, cut, detach, attach, verify, continue)
  tests.c         directed tests
  null_guard.c    pass-through implementation of the API with NO protection (harness self-test)
  contract/       copy of the API contract headers, used only by the null build
  simlog.h        force-included; routes the core's log and allocation hooks into counters
  prng.h          splitmix64
```

## Running

```
make null          # self-test of the harness against null_guard (no protection):
                   #   2000 clean reboots -> must report 0 failures
                   #   2000 power cuts    -> must REPORT failures (--expect-fail)
make real          # harness + ../../mlcguard/mlcguard_core.c, 300-cut smoke run
make test          # directed tests + 2000-cut run against the real core
make test-faults   # torn-mixed, program/erase failure injection, tiny pool,
                   #   small geometry, async scrub, lazy recovery, page-by-page
                   #   lower reads;
                   #   passthrough and extra-damage (these two expect failures)
make test-gaps     # damaged pool records (no wrong data; -EBADMSG losses allowed),
                   #   mg_sync() under cuts, clean reboots without scrubbing
make soak          # 50000 cuts, non-sanitizer build
make SEED=7 CUTS=5000 test     # other seeds / lengths
```

The `cutloop-*`, `tests-*` and `make null|real|test` builds use
`-O2 -g -Wall -Wextra -fsanitize=address,undefined`. The `*-fast` binaries
skip the sanitizers; `make soak` uses them. Against the real core the build
uses `-DMG_USERSPACE -I../../mlcguard`. The null build uses `contract/`, so it
also works without the core.

Useful `cutloop` options (see `cutloop --help`):

| option | meaning |
|---|---|
| `--cuts N --seed S` | number of cuts and the PRNG seed; everything is deterministic |
| `--clean` | control run: reboot cleanly at the same points instead of cutting power |
| `--passthrough` | `mg_params.passthrough = 1` |
| `--extra-damage` | a cut also damages one *unpaired* page of the same block, data or pool (outside the design's coverage) |
| `--extra-damage-exposed` | the same, but only in exposed (data) blocks, never in the pool |
| `--torn-mixed` | the torn page may read erased or intact; the partner may survive |
| `--pool-blocks P --max-patches M --cache-pages C` | core parameters (8 / 32 / 8) |
| `--euclean p --prog-fail p --erase-fail p --bad-blocks N` | extra fault injection |
| `--short-gap-prob p` | chance that the next cut is 1..16 ops away, so it hits attach or recovery (0.2) |
| `--no-scrub` | do not scrub on -EUCLEAN (patches stay live) |
| `--async-scrub` | scrubs lag, like UBI's background thread; the head blocks keep receiving appends while a scrub is pending |
| `--lazy-recovery` | do not move the interrupted block after reboot; random GC erases it later, so patches live longer |
| `--allow-readonly` | the guard going read-only (pool exhausted) ends the run instead of making it INCOMPLETE |
| `--allow-loss` | `-EBADMSG` losses do not fail the run; wrong data (0/-EUCLEAN with wrong content), other return codes and NAND violations still do. For `--extra-damage` |
| `--sync-prob p` | chance per workload step of calling `mg_sync()`, as UBI's sync does (0) |
| `--no-sync` | `--clean` reboots skip `mg_sync()` (a panic or watchdog reboot); by default they call it before `mg_detach`, as the kernel's reboot notifier does |
| `--max-live-patches N` | FAIL if `patches_live` after any attach exceeds N |
| `--page-reads` | the lower device has no multi-page read op (`read_pages`), so the core reads page by page |
| `--trace-from OP` | trace every flash op from global op index OP |
| `-v`, `--core-log` | one line per cut / every core log line (by default: first 3 per level) |

`tests-real NAME` runs the matching directed tests; `tests-real -l` lists them.

## What PASS means

`cutloop` prints `RESULT: PASS` and exits 0 only if all of these hold:

* after every reboot, every page in the ledger reads back **byte-identical**
  through `mg_read` with return 0 or -EUCLEAN. A page is in the ledger when
  `mg_write` returned 0 for it, and it stays there until its block is next
  erased. The workload's own random reads (aligned and unaligned) are checked
  the same way;
* the lower pages of every block whose `mg_erase` returned 0 read as 0xFF.
  A stale patch shows up here;
* the core never broke a NAND rule. Programs must be ascending within a block,
  with no reprogramming. Damaged, torn or half-erased pages count as
  programmed. A bad block must not be programmed or erased. OOB use must stay
  within `oob_avail`;
* `mg_attach` never failed without a power cut, and `mg_detach` did no flash
  I/O;
* the core did not go read-only and the workload did not starve (otherwise
  exit 3, `INCOMPLETE`).

The summary also prints `WRONG DATA`: the reads that returned 0 or -EUCLEAN
with wrong content (ledger mismatch, a non-erased page on an erased block,
wrong bytes in an unaligned read). It must be 0 in every mode, including
`--extra-damage`; with `--allow-loss` it is what decides PASS. The `live
patches` line shows the most live patches after any attach and how many
attaches were at the patch limit (`readonly 2`).

Cost figures in the summary:

* `cost per acked page`: programs, erases, page reads and read calls of the
  whole run (attach, verification and scrubbing included) per page that
  `mg_write` acknowledged. A read call is one `read_page` or `read_pages`
  request to the lower device;
* `guard stats`: `source read from flash` counts the backups whose lower page
  had to be read back, because it was neither in the write request nor in
  the cache;
* `wall time` per 1000 reboots;
* `core allocations`: calls of the core's allocator in total and outside
  `mg_attach` (must be 0: the I/O path does not allocate), and the peak of
  live blocks and bytes;
* `core log lines` per level. After a cut every flash op fails until the
  reboot, and the core's error paths run to completion. On a real device
  that code does not run (the power is off), so those lines are counted
  apart ("while the flash was dead") and only printed with `--core-log`.
  A PASS run without fault injection logs no `err` and no `warn` line.

On a failure the run prints each lost page: exposed block, page, lower or
upper, the return code, and what the page actually holds (erased, garbage, or
the intact content of some other block/page/generation, which points at a
stale patch). It ends with a line to reproduce the failure:
`reproduce: ./cutloop-real ... --seed S --cuts C --trace-from OP`. Exit codes:
0 PASS, 1 FAIL, 2 setup error, 3 incomplete.

Pages written by the call that was interrupted are never checked. This
applies even if the core returned 0 for that call: whatever `mg_write`
acknowledges must survive.

`tests` prints `[ OK ]` / `[ FAIL ]` per test and `RESULT: PASS` if all checks
held. `WARN` lines are observations that do not fail the run.

## Fault model

**Geometry.** The default is 96 blocks x 256 pages x 2048 bytes with 30 free
OOB bytes. The directed tests use 40 x 64 x 512. The logic does not depend on
page size.

**Pairing (dist3).** Lower pages are 0 and every odd page except the last.
Upper pages are every even page from 2 up, plus the last page. The partners
are: partner(2) = 0, partner(n even, n >= 4) = n - 3, partner(ppb - 1) =
ppb - 3. The simulator has its own copy of this table and does not use the
core's `mg_partner_lower`.

**Power cut.** A countdown runs over program and erase operations; reads do
not count. The operation that reaches zero is interrupted:

| interrupted op | result |
|---|---|
| upper-page program | target page **and** its partner lower page become damaged |
| lower-page program | target page damaged (torn) |
| erase | each page that held charge becomes erased or damaged at random (block-wide bias random per event) |

A damaged page reads as -EBADMSG with random data and OOB. After the cut,
every lower op (read, program, erase, isbad, markbad) returns -EIO and
changes nothing, until the harness "reboots". The core's error paths
therefore run to completion. The harness then calls `mg_detach`, powers on,
and calls `mg_attach` on the same simulated flash.

The next countdown is drawn on power-on. With probability 0.2 it is 1..16 ops
long, so cuts land in `mg_attach` (double faults) and in the recovery scrub
that follows. Otherwise it is 1..2500 ops long.

**Options.**

* `--torn-mixed`: the torn target is damaged (1/2), reads erased but cannot
  be programmed again (1/4), or completed (1/4). On an upper-page cut the
  partner survives with probability 1/2.
* `--extra-damage`: one more programmed page of the same block is damaged.
  This is the "damage outside the paired page" of design §8 item 2. It is not
  covered by the design, so failures are expected and show what is lost.
  It also applies to pool blocks: a cut during a record write can then
  destroy an older record, including the START record in slot 0.
  `--extra-damage-exposed` limits it to data blocks.
* Random -EUCLEAN on good reads (default rate 2e-5 per read). The data is
  correct.
* Program/erase failure injection returns -EIO. The block becomes "worn":
  every later program or erase on it fails. A failed program damages only its
  target page. A failed erase leaves a random erased/damaged mix.
* Factory-bad blocks are chosen at random and may fall in the pool.

**Workload (what UBI does).** Three blocks are open at once (journal heads).
Each `mg_write` writes 1..8 pages, always appending in ascending order. Full
blocks are erased by GC when free blocks run low, and at random. 15 % of
steps are random reads, aligned or byte-granular. A read that returns
-EUCLEAN queues a scrub. A scrub reads the ledger pages through `mg_read`,
writes what it read to a free block, and then erases the old block. A write
error makes the harness move the block's data away, then erase it or mark it
bad. After a cut, the block whose write was interrupted is closed and moved
right after reboot (copy, then erase), as UBIFS recovery does with an atomic
LEB change. The other open blocks keep being appended to. The RAM-only scrub
queue is dropped at reboot, so the core must report -EUCLEAN again after
re-attach. Ledger content depends only
on (origin block, page, generation) and survives copies, so a misdirected
patch is recognisable.

**Assumptions and limits (what PASS does not prove).**

* An interrupted upper-page program harms only its own partner. Design §8
  item 2 is out of scope unless you run `--extra-damage`.
* Damage is all or nothing: there is no "weak but readable" lower page that
  degrades later. `--torn-mixed` covers "readable after the cut".
* Pages are never read-disturbed, and bits never flip silently. Data
  corruption that ECC does not detect is only tried in the record-corruption
  test, and reported there as WARN.
* A failed program (program status fail, power present) does not damage the
  partner.
* A failing block fails deterministically from the first injected failure
  onwards.
* The core's state after a cut is discarded through `mg_detach` (memory
  only), as a real reboot would. The core is assumed to be deterministic for
  the same flash content; the directed sweeps rely on that.
* The ledger is checked with whole-page compares. OOB of exposed pages is not
  part of the API and is not checked.

## Directed tests (`tests.c`)

| test | what it checks |
|---|---|
| pairing | `mg_page_is_lower` / `mg_partner_lower` against the reference for ppb 8, 64, 256; bijection upper -> lower, partner below its upper page |
| cut-every-upper-page | cut during each upper page of a block (alone, and in the middle of a 3-page call): the partner reads back correct **with -EUCLEAN**; an unaligned read across it works; after scrub + erase + reboot nothing stale remains |
| cut-sweep-write | restore a snapshot, then cut at every flash op of "attach + write" (backup record, data program, pool advance), nested cuts in the following attach |
| record-corruption | 400 trials: flip header bytes in the OOB of a random pool record or of the newest one, or make it uncorrectable. Attach must succeed with no loss, no NAND violation, and no crash. Data-only flips (OOB intact) are reported as WARN |
| pool-wrap-live-patches | pool_blocks = 4, 12 cuts without scrubbing (patches stay live), 6000 more steps (many pool wraps), verify; then scrub and check that the patches drain |
| max-patches-readonly | max_patches = 3: patches pile up until read-only; `mg_write` returns -EROFS and does no flash I/O; reads stay correct, also after re-attach |
| pool-erase-fail / -program-fail / -factory-bad | a failing pool block is retired (pool_bad = 1 without cuts, kept across attach); then cuts on top |
| cut-attach-advance | cut at every op of an attach that has a pending patch (with nested cuts); cut at every op around four pool advances with two live patches |
| no-stale-patch-after-erase | backup, then erase, then reboot: the block reads 0xFF. Also: an old backup must not be served after erase + rewrite; the cache must not back up pre-erase content; cut during the erase itself |
| alignment-and-args | misaligned writes give -EINVAL with no flash I/O; out-of-range calls fail; unaligned and 1-byte reads; markbad/isbad forwarding |
| passthrough | `passthrough = 1` makes no backups and loses exactly the partner |
| pool-damage-sweep | head = START, PATCH(b), backups, ERASE(b), backups: damage each record in turn, then START and ERASE together; no wrong data, b reads erased, the guard keeps working |
| clean-reboot-no-promotion | 200 clean reboots with `mg_sync()` and no scrubbing: no live patch; one CLEAN per BACKUP at most; a cut after a CLEAN is still protected |
| patch-limit-recovers | `max_patches` = 3, reboots without `mg_sync()`: patch limit (`readonly 2`), `mg_write` -EROFS without flash I/O, kept across re-attach; erases drain it, then writes work |

## Known limitation shown by `--extra-damage`

With damage limited to data blocks (`--extra-damage-exposed`), the guard
loses the extra page, and every loss is a detectable -EBADMSG. With damage
that can hit the pool (`--extra-damage`), earlier cores had a second
effect: losing a pool block's START record (slot 0) made attach ignore that
block's later records, ERASE records included, and an older patch for an
erased data block came back, served with -EUCLEAN and old content (about 12
per 1000 cuts; `./cutloop-real --seed 1 --extra-damage --cuts 147 -v`). The
core now skips damaged records and checks patches against the flash, so
`WRONG DATA` is 0; run `--extra-damage` with `--allow-loss`. The -EBADMSG
losses remain (the extra page itself, or a lost PATCH record).

## Self-test result against null_guard

`make null` is the proof that the harness catches paired-page loss. With
`--clean` the null guard shows 0 failures. With cuts, about a quarter of cuts
lose one acknowledged lower page. Each loss is reported as -EBADMSG on the
partner of the interrupted upper page.
