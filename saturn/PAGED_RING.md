# Ring cache for paged read-only data (paged-ring-1, experimental)

`sh2zam/paged_ring_experimental.h` serves small reads of a large read-only image that lives on a slow device, for
example a disc, from a small store in RAM, and hands out pointers in place. One index serves the units a caller
preloaded and a first-in first-out ring that is filled on demand.

**Evidence tier: HOST only.** No instruction-model, emulator or console run was done in this repository.

## Use

```c
static uint8_t store[(LOADED + 24 * 16) * 64] __attribute__((aligned(4)));   /* LOADED units, then 24 slots of 1 KB */
static uint16_t index[1024], tables[320 * 64], owner[24];
sh2z_pring_t ring = { .store = store, .index = index, .tables = tables, .owner = owner,
    .pages = 1024, .table_count = 320, .slots = 24, .ring_unit = LOADED, .block_runs = 2, .read = read_disc };
if (!sh2z_pring_init(&ring)) fail();

/* a scene starts: load its known units in one read, then name them */
sh2z_pring_reset(&ring);
load_scene_units(store);                          /* the bytes, and the cache purge, come first */
sh2z_pring_add(&ring, scene_units, count, 0);

/* everywhere the image is read */
const uint8_t *p = sh2z_pring_find(&ring, offset, 4);            /* inline hit path */
if (!p) p = sh2z_pring_get(&ring, offset, 4);                    /* may read the device */
if (!p) p = read_whole_page(offset);                             /* a page end, no table left, a failed read */
```

`read_disc` gets an image offset, a destination and a size of 1 to 4 KB, all multiples of 1 KB. A read never crosses
a 4 KB page of the image. With `block_runs = 2` (2 KB sectors) a miss reads whole sectors while free slots follow.

## Contract

The header holds the full rules. Sizes are fixed: pages of 4 KB, units of 64 bytes, runs and slots of 1 KB, at most
1,024 pages.

- **A slot never takes the entry of a preloaded unit that nobody missed.** A plain ring points all 16 entries of a run
  at the slot. When the slot is taken again those entries go, and preloaded units have to be read from the device
  although they never left the store.
- **A run that is still in a slot is not read again.** Entries can be lost while the bytes are still there. The miss
  then only writes the entries.
- **Two units asked for together end up side by side.** Both entries then name the slots, also when one of them
  named a preloaded unit before. That unit is read again after the slots are taken.
- **Free slots are used for the rest of the device block**, without an eviction.
- **Pointers** are good until the next `sh2z_pring_get` that fills, a reset, or a write to the store.
- **Interrupts and tasks.** There is no lock. An interrupt handler that fills can take the slot under a pointer the
  interrupted code has just been given. Mask interrupts around the fill and give the handler a buffer of its own.
- **Data before entries.** `sh2z_pring_add` may only be called when the units are in the store and this CPU's cache
  holds no older bytes of them.

A miss costs a scan of the slots, a scan of 16 entries for each run it takes and each run it enters, and the device read.
A hit is one index load and one or two table loads.

## Tests

`tests/test_paged_ring.c` compares the library with an independent reference that keeps one location per unit and no
tables: 1,600,000 generated reads in 400 configurations, with resets, failing reads and refused arguments. Every
pointer, device read, counter and byte handed out must be equal, and all entries are checked against the image now and
then. Ten controls, each the reference with one rule broken, must differ, and do.

On one generated pattern of 200,000 reads the ring makes 143,953 device reads. It makes 159,472 when a fill replaces
every entry of its run. This is a count for that pattern, not a speed.
