# Validation record — 2026-12-22 (sprite slot cache, remembered slots and a lookup that never claims, sprite-cache-2)

`sh2zam/sprite_cache_experimental.h` ([guide](../SPRITE_CACHE.md#remembered-slots-sprite-cache-2)) gains
`sh2z_scache_get_at`, `sh2z_scache_get_indexed` and `sh2z_scache_find`. The claim half of `sh2z_scache_get` moved into a
function the new calls share; no `sprite-cache-1` result changes. **No console run was done.** Evidence by tier:

- **HOST:** `sprite_cache_exact` (sprite-cache-1, unchanged) and `sprite_cache2_exact` pass under GCC and Clang Release
  with `SH2Z_STRICT=ON` and under ASan/UBSan (3,371,372 checks in the new test). 180 random scenes (30 objects with
  drifting cells, a 40-slot pool, live 1 to 3, fills that finish late or are abandoned, whole-pool clears) run on two
  pools, one through `sh2z_scache_get` and one through the call under test. After each of 1,727,712 requests the result,
  slot, every slot record and all counters agree. `find` is compared with a plain scan written in the test; when it returns
  false nothing has changed.
- **Controls (4 of 4 caught):** trusting the remembered slot without checking its key; not stamping it; requesting a key
  past its index word; and a key whose size grows, which is the documented limit of the contract.
- **MODELLED:** the SH-2 instruction model ([README](../benchmarks/sprite-cache-model/README.md)) agrees with the host build
  after every one of 34,189 calls. A repeated request on a 96-slot pool costs 71 cycles against 631 for
  `sh2z_scache_get`. The numbers are the committed [results](../benchmarks/sprite-cache-model/results.json), captured by
  [CI run 51175973480](https://github.com/lamb2k/SH2ZAM/actions/runs/51175973480) (push run on bdd890a), equal value for
  value to the local run (same ELF SHA-256).
- **Cost of the split:** measured in the same model against the previous body of `sh2z_scache_get`, a hit costs 16 cycles
  less and a claim about 2% more (5,728 against 5,624 cycles at 96 slots).
- **Not done:** console execution, cache-through access costs, and a run with the fill job on the other CPU.
