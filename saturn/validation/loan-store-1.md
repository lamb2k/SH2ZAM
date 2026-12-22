# Validation record — 2026-12-22 (copies in borrowed free pages, loan-store-1)

`sh2zam/loan_store_experimental.h` ([guide](../LOAN_STORE.md)) keeps copies of slow blocks in pages that another
allocator has free. **No console run was done in this repository.** Evidence by tier:

- **HOST:** `loan_store_exact` makes 4,225,420 checks under GCC 13 and Clang 18 with strict warnings and under Clang
  ASan/UBSan:
  - 1,200,000 steps in 400 settings (1 to 20 pages, 1 to 4 blocks a page, blocks of 4 to 64 bytes, 1 to 24 entries)
    against an owner that takes, changes and frees pages: 141,849 hits, 27,950 copies on taken pages and 4,980 changed
    copies refused, 447,976 stores without a place, all equal to an independent reference that compares bytes;
  - every single changed bit and every pair of changed bits of a 64-byte block is noticed.

  Controls: the reference with one rule broken must differ from the library, and does for each of the seven (taken
  pages served, changed bytes served, no move to the front, places from the lowest page, a lost copy not forgotten, a
  place given twice, a replaced copy's place not kept). A rotate-and-add checksum misses 1,786 of the 130,816 pairs.
- **SH-2 build:** compiles with `-m2 -mb -O2 -ffreestanding -Wall -Wextra -Werror` and per-symbol sections (GCC 9.3).
- **Consumer (not this repository):** a Saturn port keeps disc sectors this way in the free pages of its tile pool. That
  code is not the code here: this one takes its sizes as settings and has a stronger checksum.
- **Not done:** an instruction-model capture, a console execution and a measurement of what the copies save.
