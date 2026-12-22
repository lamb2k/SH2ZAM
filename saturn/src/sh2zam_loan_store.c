/* Loan store (loan_store_experimental.h, contract tag loan-store-1). Portable C
 * over volatile pages, no libc, no hardware access.
 *
 * Copyright (c) 2026 SH2ZAM Contributors. MIT License.
 * Inspired by SH4ZAM by Falco Girgis and SH4ZAM Contributors.
 */
#include "sh2zam/loan_store_experimental.h"

#define NO_PLACE UINT32_MAX

/* Copies n words; the checksum of what was read. */
static uint32_t copy_sum(volatile uint32_t *dst, const volatile uint32_t *src, uint32_t n, uint32_t *check) {
    uint32_t sum = 0u, total = 0u;
    do {
        const uint32_t w = *src++;
        *dst++ = w;
        sum ^= w;
        sum = (sum << 16 | sum >> 16) * UINT32_C(0x9e3779b1); /* SWAP.W, MUL.L */
        total += sum;
    } while (--n != 0u);
    *check = total;
    return sum;
}

static volatile uint32_t *address(const sh2z_loan_t *s, uint32_t place) {
    return s->pages + place * (s->block_bytes >> 2);
}

/* Entry i goes to the front; the newer ones move back by one. */
static void to_front(sh2z_loan_t *s, uint32_t i) {
    sh2z_loan_entry_t *const e = s->entries;
    const uint32_t tag = e[i].tag, sum = e[i].sum, check = e[i].check, place = e[i].place;
    for (; i != 0u; --i) {
        e[i].tag = e[i - 1u].tag; e[i].sum = e[i - 1u].sum; e[i].check = e[i - 1u].check; e[i].place = e[i - 1u].place;
    }
    e[0].tag = tag; e[0].sum = sum; e[0].check = check; e[0].place = place;
}

/* The highest free page with a block that no entry has, and its lowest such block. */
static uint32_t free_place(const sh2z_loan_t *s) {
    for (uint32_t page = s->page_count; page-- != 0u;) {
        const uint32_t base = page * s->blocks_per_page;
        uint32_t used = 0u;
        if (s->taken[page] != 0u) continue;
        for (uint32_t i = 0u; i < s->entry_count; ++i)
            if (s->entries[i].tag != 0u && s->entries[i].place - base < s->blocks_per_page)
                used |= UINT32_C(1) << (s->entries[i].place - base);
        for (uint32_t b = 0u; b < s->blocks_per_page; ++b, used >>= 1)
            if ((used & 1u) == 0u) return base + b;
    }
    return NO_PLACE;
}

bool sh2z_loan_init(sh2z_loan_t *s) {
    if (s->pages == 0 || s->taken == 0 || s->entries == 0 || s->entry_count == 0u) return false;
    if (s->page_count == 0u || s->page_count > 65535u) return false;
    if (s->blocks_per_page == 0u || s->blocks_per_page > 32u) return false;
    if (s->block_bytes == 0u || (s->block_bytes & 3u) != 0u) return false;
    s->hits = 0u; s->misses = 0u; s->lost_page = 0u; s->lost_sum = 0u; s->stores = 0u; s->no_place = 0u;
    sh2z_loan_clear(s);
    return true;
}

void sh2z_loan_clear(sh2z_loan_t *s) {
    for (uint32_t i = 0u; i < s->entry_count; ++i) s->entries[i].tag = 0u;
}

/* The tag's entry, or entry_count. */
static uint32_t find(const sh2z_loan_t *s, uint32_t tag) {
    uint32_t i = 0u;
    while (i < s->entry_count && s->entries[i].tag != tag) ++i;
    return i;
}

bool sh2z_loan_load(sh2z_loan_t *s, uint32_t tag, uint32_t *dst) {
    const uint32_t i = tag == 0u ? s->entry_count : find(s, tag);
    if (i == s->entry_count) { ++s->misses; return false; }
    if (s->taken[s->entries[i].place / s->blocks_per_page] != 0u) {
        ++s->lost_page;
    } else {
        uint32_t check;
        const uint32_t sum = copy_sum(dst, address(s, s->entries[i].place), s->block_bytes >> 2, &check);
        if (sum == s->entries[i].sum && check == s->entries[i].check) {
            to_front(s, i);
            ++s->hits;
            return true;
        }
        ++s->lost_sum;
    }
    s->entries[i].tag = 0u;
    return false;
}

bool sh2z_loan_store(sh2z_loan_t *s, uint32_t tag, const uint32_t *src) {
    uint32_t i, place = NO_PLACE;
    if (tag == 0u) return false;
    i = find(s, tag);
    if (i == s->entry_count) i = find(s, 0u);
    if (i == s->entry_count) i = s->entry_count - 1u;
    if (s->entries[i].tag != 0u && s->taken[s->entries[i].place / s->blocks_per_page] == 0u) place = s->entries[i].place;
    s->entries[i].tag = 0u;
    if (place == NO_PLACE) place = free_place(s);
    if (place == NO_PLACE) { ++s->no_place; return false; }
    s->entries[i].place = place;
    s->entries[i].sum = copy_sum(address(s, place), src, s->block_bytes >> 2, &s->entries[i].check);
    s->entries[i].tag = tag;
    to_front(s, i);
    ++s->stores;
    return true;
}
