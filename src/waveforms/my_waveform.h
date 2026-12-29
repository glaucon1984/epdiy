#pragma once
#include "epd_internals.h"
#ifdef __cplusplus
extern "C" {
#endif
// Clear: complete GC/GL (48 phases) and DU (20 phases).
extern const EpdWaveform MY_WAVEFORM;
// Initialize both immutable profiles before epd_hl_init().
void my_waveform_init(void);
// Balanced: trimmed GC/GL (36/37 phases), unchanged DU; NULL if unavailable.
const EpdWaveform* my_waveform_fast(void);
// FreeInk: the trimmed GC with every transition starting at the table's first
// phase instead of ending at its last, so the changes that take fewest phases
// (white to black, black to white) are seen first instead of waiting for the
// longest. Each pair has the sequence the trimmed table gives it; unchanged
// black and white get their top-up after the black/white changes. DU and GL
// are the trimmed table's. NULL if unavailable.
const EpdWaveform* my_waveform_fast_start(void);

// FreeInk: the trimmed table and its start-aligned copy for a black page
// (white text on black, as with inverted output). The trimmed table favours
// white: a pixel going to black loses 5 of its 17 black phases and one more,
// a pixel going to white keeps its 17 and gains one, 11 against 18. On a white
// page that draws text quickly and erases it thoroughly. On a black page it is
// the wrong way round, and erased text stays lighter than the black around
// it. These two are the mirror image: 18 phases to black, 11 to white. Their
// top-up of pixels that stay is the same two phases. NULL when they could not
// be built: use the white page's.
const EpdWaveform* my_waveform_fast_dark(void);
const EpdWaveform* my_waveform_fast_start_dark(void);
// Tunable 16-level GC, for calibrating gray levels on the glass. Every pixel
// that changes is first cleared to white and then driven to its level from
// white, so each level is defined by its own three numbers. levels[] is
// indexed by gray level, 0 = black .. 15 = white:
//   black: frames pushed toward black from white
//   pull:  frames pushed back toward white after that
//   clear: frames pushed toward white to clear a pixel at this level
// Unchanged gray pixels are not driven. levels[15] is white and holds the
// top-up for unchanged pixels instead: `pull` white frames for one that stays
// white, `black` black frames for one that stays black, so that untouched
// white and black keep up with freshly driven white and black. Its `clear`
// chooses the timing: 0 draws every level only after the clearing has ended;
// nonzero draws a pixel that was white while the others clear, the two ending
// together, so the old screen fades as the new one appears.
#define MY_WAVEFORM_HAS_TUNED 1
typedef struct {
    uint8_t black;
    uint8_t pull;
    uint8_t clear;
} my_tuned_level_t;
// Builds the table; returns its phase count, or 0 (table unchanged) when it
// would exceed MY_TUNED_MAX_PHASES or cannot be allocated. Never call while a
// frame is being drawn.
#define MY_TUNED_MAX_PHASES 64
int my_waveform_tuned_set(const my_tuned_level_t levels[16]);
// The balanced GC's own numbers: its pushes from white to each level, and the
// white pushes of its transition from each level to white (it also pushes
// toward black before those, which this table has no number for).
void my_waveform_tuned_defaults(my_tuned_level_t levels[16]);
// NULL until my_waveform_tuned_set() has succeeded.
const EpdWaveform* my_waveform_tuned(void);
// The table of my_waveform_tuned() without the top-up of unchanged white and
// black, for a frame that follows another within seconds. NULL until
// my_waveform_tuned_set() has succeeded, or when there was no memory for it.
const EpdWaveform* my_waveform_tuned_plain(void);
// Sleep settling: two black-only phases and a hold; white/gray targets are untouched.
const EpdWaveform* my_waveform_black_settle(void);
// Extreme: 30-phase, 8-gray GL only; GC uses the 16-gray profiles.
const EpdWaveform* my_waveform_gray8(void);
const EpdWaveform* my_waveform_short_du(void);
/**
 * @brief 获取快速档普通局刷使用的十四相 DU 波形
 */
const EpdWaveform* my_waveform_fast_du(void);
// Binary wipe + reveal: band in target index, old/new binary flags in source.
const EpdWaveform* my_waveform_wipe_reveal(void);
const EpdWaveform* my_waveform_wipe_reveal_short(void);
// Profile DU white conditioning (20/8 phases) + profile GL from white.
// The renderer adds spatial band delays without consuming gray indices.
const EpdWaveform* my_waveform_wipe_gl(int profile);
#ifdef __cplusplus
}
#endif
