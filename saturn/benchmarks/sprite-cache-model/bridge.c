/* SH-2 bridge for the executed-instruction model of sprite-cache-2
 * (sprite_cache_experimental.h, sections B and E). MIT; Copyright (c) 2026
 * SH2ZAM Contributors. The harness writes the pool and calls these entry points
 * with the SH-2 calling convention; nothing here uses libc.
 *
 *   get           sh2z_scache_get (the control)
 *   get_at        sh2z_scache_get_at
 *   get_indexed   sh2z_scache_get_indexed
 *   find          sh2z_scache_find */
#include "sh2zam/sprite_cache_experimental.h"

#define NOINLINE __attribute__((noinline))

sh2z_scache_slot_t slots[128];
sh2z_scache_t cache;
uint32_t slot;
uint16_t where;

NOINLINE uint32_t get(uint32_t key, uint32_t bytes) { return (uint32_t)sh2z_scache_get(&cache, key, bytes, false, &slot); }
NOINLINE uint32_t get_at(uint32_t key, uint32_t bytes) { return (uint32_t)sh2z_scache_get_at(&cache, key, bytes, false, &slot, &where); }
NOINLINE uint32_t get_indexed(uint32_t key, uint32_t bytes) { return (uint32_t)sh2z_scache_get_indexed(&cache, key, bytes, false, &slot, &where); }
NOINLINE uint32_t find(uint32_t key) { return sh2z_scache_find(&cache, key, &slot, &where) ? 0u : 9u; }
