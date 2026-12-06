#pragma once
// FreeInk: the bookkeeping of a frame prepared ahead (epd_hl_prepare_begin() in
// epd_highlevel.h). A consumer that knows its next frame works out, while it
// idles, what epd_hl_update_screen_full() otherwise works out when the frame is
// asked for: the difference image against the frame on the glass, which
// target/old pairs it holds, and the page packed for the compact wipe
// (spatial_wipe.h). When the frame is then shown, the few pixels that differ
// from what was prepared are redone here one by one.
//
// Plain C without ESP-IDF calls, so it can be checked on a PC.
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "spatial_wipe.h"

typedef struct {
    // How many pixels of the difference image hold each (target << 4) | old
    // pair. Counts, not flags, so a pair can also leave when pixels are redone.
    uint32_t count[256];
    // The codes the page was packed with (epd_compact_codes), the pairs that
    // have one, and how many there are; -1 when the page is not packed.
    uint8_t code_of[256];
    uint8_t coded[256];
    uint8_t pair_of[EPD_COMPACT_PAIRS];
    int pairs;
} EpdPreparedPairs;

static inline void epd_prepared_reset(EpdPreparedPairs* p) {
    memset(p->count, 0, sizeof(p->count));
    p->pairs = -1;
}

// Counts the pairs of `pixels` bytes of a difference image.
static inline void epd_prepared_count(EpdPreparedPairs* p, const uint8_t* interlaced, size_t pixels) {
    for (size_t i = 0; i < pixels; i++) p->count[interlaced[i]]++;
}

// The pair flags epd_draw_base() works with: 1 for every pair that occurs.
static inline void epd_prepared_present(const EpdPreparedPairs* p, uint8_t* present) {
    for (int i = 0; i < 256; i++) present[i] = p->count[i] != 0;
}

// Numbers the pairs that occur, for packing. Returns their count, or -1 when
// there are more than the compact wipe takes.
static inline int epd_prepared_codes(EpdPreparedPairs* p) {
    epd_prepared_present(p, p->coded);
    p->pairs = epd_compact_codes(p->coded, p->code_of, p->pair_of);
    return p->pairs;
}

// Packs `pixels` bytes of a difference image as render.c's compact_pack() does.
static inline __attribute__((always_inline)) void epd_prepared_pack(
    const EpdPreparedPairs* p, const uint8_t* interlaced, uint8_t* packed, size_t pixels
) {
    for (size_t i = 0; i < pixels / 2; i++) {
        packed[i] = (uint8_t)(p->code_of[interlaced[2 * i]] | p->code_of[interlaced[2 * i + 1]] << 4);
    }
}

// Redoes `bytes` bytes (two pixels each) from byte `first` of the frame, after
// the caller changed them in `to`: the difference image against `from`, the
// pair counts and, while the page is packed, its codes. `packed` may be NULL.
//
// The codes stay those of epd_prepared_codes(). A pair that no longer occurs
// keeps its code, which costs nothing; a pair that has none ends the packing
// (pairs = -1), and the caller draws without the packed page.
static inline void epd_prepared_touch(
    EpdPreparedPairs* p, const uint8_t* to, const uint8_t* from, uint8_t* interlaced, uint8_t* packed,
    size_t first, size_t bytes
) {
    for (size_t i = first; i < first + bytes; i++) {
        const uint8_t t = to[i];
        const uint8_t f = from[i];
        // As _epd_interlace_line(): the even pixel is the low nibble.
        const uint8_t d0 = (uint8_t)(((t & 0x0F) << 4) | (f & 0x0F));
        const uint8_t d1 = (uint8_t)((t & 0xF0) | (f >> 4));
        uint8_t* d = interlaced + 2 * i;
        if (d[0] != d0) {
            p->count[d[0]]--;
            p->count[d0]++;
            d[0] = d0;
        }
        if (d[1] != d1) {
            p->count[d[1]]--;
            p->count[d1]++;
            d[1] = d1;
        }
        if (p->pairs < 0 || packed == NULL) continue;
        if (!p->coded[d0] || !p->coded[d1]) {
            p->pairs = -1;
            continue;
        }
        packed[i] = (uint8_t)(p->code_of[d0] | p->code_of[d1] << 4);
    }
}
