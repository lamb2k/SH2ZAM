# Loan store: copies in somebody else's free memory (loan-store-1, experimental)

`sh2zam/loan_store_experimental.h` keeps copies of blocks that were slow to get, for example disc sectors, in the pages
of a memory pool that are free just now. The pool's owner needs no change: it takes pages when it wants, without a call,
and the copies there are lost.

**Evidence tier: HOST only.** No instruction-model, emulator or console run was done in this repository.

## Use

```c
/* a pool of 4 KB pages with an ownership byte each; 48 copies of 2 KB sectors, two to a page */
static sh2z_loan_entry_t entries[48];
sh2z_loan_t loan = { .pages = pool, .taken = pool_owner, .entries = entries,
    .page_count = POOL_PAGES, .blocks_per_page = 2, .block_bytes = 2048, .entry_count = 48 };
if (!sh2z_loan_init(&loan)) fail();

/* tag: anything nonzero that names the block, here the sector number plus 1 */
if (!sh2z_loan_load(&loan, sector + 1, buffer)) {
    if (!read_sector(sector, buffer)) return false;
    sh2z_loan_store(&loan, sector + 1, buffer);       /* may find no place: nothing is lost */
}
```

## Contract

The header holds the full rules.

- **A copy is served only when its page is free now and its bytes are unchanged.** The first test sees a page in use. The
  second sees a page that was used and freed again since the copy was made.
- **The destination is written while the bytes are checked.** After a miss it may hold other bytes, so load into a buffer
  that nobody reads yet.
- **The owner sets a page's byte before it writes to the page**, and clears it when it no longer needs the contents.
- **One CPU and level.** Call the store where the pages are allocated, so that no page is taken in the middle of a call.
- **The checksum** (two words, one `SWAP.W` and one `MUL.L` a word on the SH-2) always notices a change within one word or
  two neighbouring words: each step is a bijection of the running sum, so a change shows in `sum` until a later word
  cancels it, and `check` keeps the difference of the step in between. Any other change passes only by chance.

A load reads each word once and writes it once. A store adds a scan of the entries for each page it looks at.

## Tests

`tests/test_loan_store.c` compares the library with an independent reference that remembers whole blocks and compares
bytes: 1,200,000 steps in 400 settings, while an owner takes pages, changes single bits in them and frees them. Every
answer, counter and entry must be equal. Every single changed bit and all 130,816 pairs of changed bits of a 64-byte
block are noticed.

Controls: the reference with one rule broken must differ, and does for each of the seven. A checksum that only rotates
and adds misses 1,786 of the pairs, which is why this one multiplies.
