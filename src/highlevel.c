/**
 * High-level API implementation for epdiy.
 */

#include <assert.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <esp_types.h>
#include <string.h>

#include "epd_highlevel.h"
#include "epdiy.h"
#include "output_common/prepared_frame.h"

/* S31 LCD 走 AXI-GDMA，PSRAM 传输对齐 64B；16B 会对齐失败并 abort */
#if defined(CONFIG_IDF_TARGET_ESP32S31) || defined(CONFIG_IDF_TARGET_ESP32P4)
#define EPD_HL_FB_ALIGN 64
#else
#define EPD_HL_FB_ALIGN 16
#endif

// render.c
bool _epd_interlace_line(
    const uint8_t* to, const uint8_t* from, uint8_t* interlaced, uint8_t* col_dirtyness, int fb_width
);

#ifndef _swap_int
#define _swap_int(a, b) \
    {                   \
        int t = a;      \
        a = b;          \
        b = t;          \
    }
#endif

static bool already_initialized = 0;

// FreeInk: where the last update's time went, in microseconds.
static int s_last_diff_us, s_last_draw_us, s_last_copy_us;
void epd_hl_last_timing(int* diff_us, int* draw_us, int* copy_us) {
    *diff_us = s_last_diff_us;
    *draw_us = s_last_draw_us;
    *copy_us = s_last_copy_us;
}

EpdiyHighlevelState epd_hl_init(const EpdWaveform* waveform) {
    assert(!already_initialized);
    if (waveform == NULL) {
        waveform = epd_get_display()->default_waveform;
    }

    int fb_size = epd_width() / 2 * epd_height();

#if !(defined(CONFIG_ESP32_SPIRAM_SUPPORT) || defined(CONFIG_ESP32S3_SPIRAM_SUPPORT) || \
      defined(CONFIG_SPIRAM))
    ESP_LOGW(
        "EPDiy", "Please enable PSRAM (menuconfig → Component config → ESP PSRAM)"
    );
#endif
    const size_t fb_align = EPD_HL_FB_ALIGN;
    EpdiyHighlevelState state;
    state.back_fb = heap_caps_aligned_alloc(fb_align, fb_size, MALLOC_CAP_SPIRAM);
    assert(state.back_fb != NULL);
    state.front_fb = heap_caps_aligned_alloc(fb_align, fb_size, MALLOC_CAP_SPIRAM);
    assert(state.front_fb != NULL);
    state.difference_fb = heap_caps_aligned_alloc(fb_align, 2 * fb_size, MALLOC_CAP_SPIRAM);
    assert(state.difference_fb != NULL);
    state.dirty_lines = malloc(epd_height() * sizeof(bool));
    assert(state.dirty_lines != NULL);
    state.dirty_columns
        = heap_caps_aligned_alloc(16, epd_width() / 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    assert(state.dirty_columns != NULL);
    state.waveform = waveform;

    ESP_LOGW("epd_dram",
             "hl FB in PSRAM: front+back+diff=%u KB; dirty_cols INTERNAL=%u B",
             (unsigned)((fb_size * 4) / 1024), (unsigned)(epd_width() / 2));

    memset(state.front_fb, 0xFF, fb_size);
    memset(state.back_fb, 0xFF, fb_size);

    already_initialized = true;
    return state;
}

uint8_t* epd_hl_get_framebuffer(EpdiyHighlevelState* state) {
    assert(state != NULL);
    return state->front_fb;
}

uint8_t* epd_hl_get_back_framebuffer(EpdiyHighlevelState* state) {
    assert(state != NULL);
    return state->back_fb;
}

enum EpdDrawError epd_hl_update_screen(EpdiyHighlevelState* state, enum EpdDrawMode mode, int temperature) {
    return epd_hl_update_area(state, mode, temperature, epd_full_screen());
}

// FreeInk: a frame prepared ahead (see epd_highlevel.h). Spare buffers the
// size of front_fb and difference_fb, and the packed page of the compact wipe,
// allocated at the first use and kept: four frame buffers of PSRAM in all.
static struct {
    uint8_t* front_fb;
    uint8_t* difference_fb;
    uint8_t* packed;
    EpdPreparedPairs pairs;
    // The buffers hold a whole frame against the back buffer as it is now.
    bool ready;
    // epd_hl_prepared_adopt() made them the state's own and nothing was drawn
    // since: difference_fb is the front buffer against the back buffer.
    bool adopted;
} s_ahead;
static int s_ahead_diff_us, s_ahead_pack_us;

uint8_t* epd_hl_prepare_begin(EpdiyHighlevelState* state) {
    assert(state != NULL);
    s_ahead.ready = false;
    const int fb_size = epd_width() / 2 * epd_height();
    if (s_ahead.front_fb == NULL) {
        s_ahead.front_fb = heap_caps_aligned_alloc(EPD_HL_FB_ALIGN, fb_size, MALLOC_CAP_SPIRAM);
    }
    if (s_ahead.difference_fb == NULL) {
        s_ahead.difference_fb
            = heap_caps_aligned_alloc(EPD_HL_FB_ALIGN, 2 * fb_size, MALLOC_CAP_SPIRAM);
    }
    if (s_ahead.front_fb == NULL || s_ahead.difference_fb == NULL) {
        return NULL;
    }
    return s_ahead.front_fb;
}

bool epd_hl_prepare_finish(
    EpdiyHighlevelState* state, bool pack, bool (*stop)(void* context), void* context
) {
    assert(state != NULL);
    s_ahead.ready = false;
    if (s_ahead.front_fb == NULL || s_ahead.difference_fb == NULL) {
        return false;
    }
    const int width = epd_width();
    const int height = epd_height();
    const size_t row_bytes = width / 2;
    const int64_t us0 = esp_timer_get_time();

    // The difference image as epd_difference_image_base() builds it, with the
    // pairs counted. dirty_columns is scratch here: every update fills it.
    epd_prepared_reset(&s_ahead.pairs);
    for (int y = 0; y < height; y++) {
        if ((y & 15) == 0 && stop != NULL && stop(context)) {
            return false;
        }
        const size_t offset = (size_t)y * row_bytes;
        uint8_t* line = s_ahead.difference_fb + offset * 2;
        _epd_interlace_line(
            s_ahead.front_fb + offset, state->back_fb + offset, line, state->dirty_columns, width
        );
        epd_prepared_count(&s_ahead.pairs, line, width);
    }
    const int64_t us1 = esp_timer_get_time();

    if (pack && epd_prepared_codes(&s_ahead.pairs) >= 0) {
        if (s_ahead.packed == NULL) {
            s_ahead.packed
                = heap_caps_malloc(row_bytes * height, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        }
        if (s_ahead.packed == NULL) {
            s_ahead.pairs.pairs = -1;
        }
        for (int y = 0; s_ahead.pairs.pairs >= 0 && y < height; y++) {
            if ((y & 15) == 0 && stop != NULL && stop(context)) {
                return false;
            }
            const size_t offset = (size_t)y * row_bytes;
            epd_prepared_pack(
                &s_ahead.pairs, s_ahead.difference_fb + offset * 2, s_ahead.packed + offset, width
            );
        }
    } else {
        s_ahead.pairs.pairs = -1;
    }
    s_ahead_diff_us = (int)(us1 - us0);
    s_ahead_pack_us = (int)(esp_timer_get_time() - us1);
    s_ahead.ready = true;
    return true;
}

void epd_hl_prepare_timing(int* diff_us, int* pack_us) {
    *diff_us = s_ahead_diff_us;
    *pack_us = s_ahead_pack_us;
}

bool epd_hl_prepared_ready(void) {
    return s_ahead.ready;
}

void epd_hl_prepared_discard(void) {
    s_ahead.ready = false;
}

void epd_hl_prepared_touch(EpdiyHighlevelState* state, size_t first, size_t bytes) {
    assert(state != NULL);
    if (!s_ahead.ready) {
        return;
    }
    epd_prepared_touch(
        &s_ahead.pairs,
        s_ahead.front_fb,
        state->back_fb,
        s_ahead.difference_fb,
        s_ahead.packed,
        first,
        bytes
    );
}

bool epd_hl_prepared_adopt(EpdiyHighlevelState* state) {
    assert(state != NULL);
    if (!s_ahead.ready) {
        return false;
    }
    uint8_t* front = state->front_fb;
    uint8_t* difference = state->difference_fb;
    state->front_fb = s_ahead.front_fb;
    state->difference_fb = s_ahead.difference_fb;
    s_ahead.front_fb = front;
    s_ahead.difference_fb = difference;
    s_ahead.ready = false;
    s_ahead.adopted = true;
    return true;
}

static enum EpdDrawError update_screen_full(
    EpdiyHighlevelState* state, enum EpdDrawMode mode, int temperature, bool difference_known
) {
    assert(state != NULL);
    // Full/recovery draws intentionally retain same-color conditioning pulses.
    mode &= ~MODE_SKIP_UNCHANGED;
    // A draw changes the back buffer a frame prepared ahead was compared with.
    s_ahead.ready = false;
    s_ahead.adopted = false;

    EpdRect area = epd_full_screen();
    uint32_t ts = esp_timer_get_time() / 1000;
    const int64_t us0 = esp_timer_get_time();

    if (difference_known) {
        // FreeInk: the difference image was built ahead; hand the draw the
        // pairs it holds and its packed page.
        uint8_t present[256];
        epd_prepared_present(&s_ahead.pairs, present);
        epd_draw_base_known(
            state->difference_fb,
            present,
            s_ahead.pairs.pairs >= 0 ? s_ahead.packed : NULL,
            s_ahead.pairs.pair_of,
            s_ahead.pairs.pairs
        );
    } else {
        epd_difference_image_cropped(
            state->front_fb,
            state->back_fb,
            area,
            state->difference_fb,
            state->dirty_lines,
            state->dirty_columns
        );
    }

    int fb_height = epd_height();
    int col_bytes = epd_width() / 2;
    for (int y = 0; y < fb_height; y++) {
        state->dirty_lines[y] = true;
    }
    memset(state->dirty_columns, 0xFF, col_bytes);

    uint32_t t1 = esp_timer_get_time() / 1000;
    const int64_t us1 = esp_timer_get_time();

    EpdRect full = epd_full_screen();
    ESP_LOGI(
        "epd_path",
        "[upd] full draw_base packing=1PPB|mode=0x%X area=%dx%d diff_fb=%p",
        (unsigned)mode,
        full.width,
        full.height,
        (void*)state->difference_fb
    );
    enum EpdDrawError err = epd_draw_base(
        full,
        state->difference_fb,
        full,
        MODE_PACKING_1PPB_DIFFERENCE | mode,
        temperature,
        state->dirty_lines,
        state->dirty_columns,
        state->waveform,
        NULL
    );

    uint32_t t2 = esp_timer_get_time() / 1000;
    const int64_t us2 = esp_timer_get_time();

    // FreeInk: a draw refused before anything was driven (a wipe the compact
    // lookup cannot take) leaves an adopted difference image standing for the
    // caller's plain attempt.
    if (difference_known && err == EPD_DRAW_LOOKUP_NOT_IMPLEMENTED) s_ahead.adopted = true;

    int fb_size = col_bytes * fb_height;
    if (err == EPD_DRAW_SUCCESS) memcpy(state->back_fb, state->front_fb, fb_size);

    uint32_t t3 = esp_timer_get_time() / 1000;
    s_last_diff_us = (int)(us1 - us0);
    s_last_draw_us = (int)(us2 - us1);
    s_last_copy_us = (int)(esp_timer_get_time() - us2);

    ESP_LOGI(
        "epdiy",
        "full diff: %dms, draw: %dms, buffer update: %dms, total: %dms",
        t1 - ts,
        t2 - t1,
        t3 - t2,
        t3 - ts
    );
    return err;
}

enum EpdDrawError epd_hl_update_screen_full(
    EpdiyHighlevelState* state, enum EpdDrawMode mode, int temperature
) {
    return update_screen_full(state, mode, temperature, false);
}

enum EpdDrawError epd_hl_update_screen_adopted(
    EpdiyHighlevelState* state, enum EpdDrawMode mode, int temperature
) {
    return update_screen_full(state, mode, temperature, s_ahead.adopted);
}

enum EpdDrawError epd_hl_update_screen_from_white(
    EpdiyHighlevelState* state, enum EpdDrawMode mode, int temperature
) {
    assert(state != NULL);
    int fb_size = epd_width() / 2 * epd_height();
    ESP_LOGI(
        "epd_path",
        "[upd] from_white mode=0x%X temp=%d fb=%dx%d/%2 wf=%p front=%p back=%p",
        (unsigned)mode,
        temperature,
        epd_width(),
        epd_height(),
        (void*)state->waveform,
        (void*)state->front_fb,
        (void*)state->back_fb
    );
    memset(state->back_fb, 0xFF, fb_size);
    return epd_hl_update_screen_full(state, mode, temperature);
}

EpdRect _inverse_rotated_area(uint16_t x, uint16_t y, uint16_t w, uint16_t h) {
    // If partial update uses full screen do not rotate anything
    if (!(x == 0 && y == 0 && epd_width() == w && epd_height() == h)) {
        // invert the current display rotation
        switch (epd_get_rotation()) {
            // 0 landscape: Leave it as is
            case EPD_ROT_LANDSCAPE:
                break;
            // 1 90 ° clockwise
            case EPD_ROT_PORTRAIT:
                _swap_int(x, y);
                _swap_int(w, h);
                x = epd_width() - x - w;
                break;

            case EPD_ROT_INVERTED_LANDSCAPE:
                // 3 180°
                x = epd_width() - x - w;
                y = epd_height() - y - h;
                break;

            case EPD_ROT_INVERTED_PORTRAIT:
                // 3 270 °
                _swap_int(x, y);
                _swap_int(w, h);
                y = epd_height() - y - h;
                break;
        }
    }

    EpdRect rotated = { x, y, w, h };
    return rotated;
}

// Copy the changed spans of dirty rows from the front buffer to the back
// buffer so the back buffer keeps mirroring what the glass shows. A row is
// taken whole (the diff drove every changed pixel on it); odd leading and
// trailing nibbles merge instead of overwriting their neighbor.
static void sync_back_fb(EpdiyHighlevelState* state, EpdRect area) {
    const int buf_width = epd_width();
    for (int l = area.y; l < area.y + area.height; l++) {
        if (state->dirty_lines[l] <= 0) continue;
        uint8_t* lfb = state->front_fb + buf_width / 2 * l;
        uint8_t* lbb = state->back_fb + buf_width / 2 * l;

        int x = area.x;
        int x_last = area.x + area.width - 1;

        if (x % 2) {
            *(lbb + x / 2) = (*(lfb + x / 2) & 0xF0) | (*(lbb + x / 2) & 0x0F);
            x += 1;
        }

        if (!(x_last % 2)) {
            *(lbb + x_last / 2) = (*(lfb + x_last / 2) & 0x0F) | (*(lbb + x_last / 2) & 0xF0);
            x_last -= 1;
        }

        memcpy(lbb + (x / 2), lfb + (x / 2), (x_last - x + 1) / 2);
    }
}

enum EpdDrawError epd_hl_update_area(EpdiyHighlevelState* state, enum EpdDrawMode mode, int temperature, EpdRect area) {
    assert(state != NULL);
    // A draw changes the back buffer a frame prepared ahead was compared with.
    s_ahead.ready = false;
    s_ahead.adopted = false;
    // Not right to rotate here since this copies part of buffer directly

    // Check rotation FIX
    EpdRect rotated_area = _inverse_rotated_area(area.x, area.y, area.width, area.height);
    area.x = rotated_area.x;
    area.y = rotated_area.y;
    area.width = rotated_area.width;
    area.height = rotated_area.height;

    uint32_t ts = esp_timer_get_time() / 1000;

    // FIXME: use crop information here, if available
    EpdRect diff_area = epd_difference_image_cropped(
        state->front_fb,
        state->back_fb,
        area,
        state->difference_fb,
        state->dirty_lines,
        state->dirty_columns
    );

    if (diff_area.height == 0 || diff_area.width == 0) {
        epd_leading_skip_discard();
        return EPD_DRAW_SUCCESS;
    }

    uint32_t t1 = esp_timer_get_time() / 1000;

    diff_area.x = 0;
    diff_area.y = 0;
    diff_area.width = epd_width();
    diff_area.height = epd_height();

    enum EpdDrawError err = EPD_DRAW_SUCCESS;
    err = epd_draw_base(
        epd_full_screen(),
        state->difference_fb,
        diff_area,
        // 行列掩码较粗，LUT 继续屏蔽未变化像素；DU 仅放行黑→黑补黑。
        MODE_PACKING_1PPB_DIFFERENCE | MODE_SKIP_UNCHANGED | mode,
        temperature,
        state->dirty_lines,
        state->dirty_columns,
        state->waveform,
        NULL
    );

    uint32_t t2 = esp_timer_get_time() / 1000;

    diff_area.x = 0;
    diff_area.y = 0;
    diff_area.width = epd_width();
    diff_area.height = epd_height();

    if (err == EPD_DRAW_SUCCESS) sync_back_fb(state, diff_area);

    uint32_t t3 = esp_timer_get_time() / 1000;

    ESP_LOGI(
        "epdiy",
        "diff: %dms, draw: %dms, buffer update: %dms, total: %dms",
        t1 - ts,
        t2 - t1,
        t3 - t2,
        t3 - ts
    );
    return err;
}

// Fast path for interactive edits: diff and scan only this window's rows.
// The glass keeps whatever it already shows outside the window; a later
// whole-panel pass redraws any DU-snapped grays exactly, as with any DU pass.
enum EpdDrawError epd_hl_update_window(
    EpdiyHighlevelState* state, enum EpdDrawMode mode, int temperature, EpdRect window
) {
    assert(state != NULL);

    EpdRect area = window;
    if (area.x < 0) area.x = 0;
    if (area.y < 0) area.y = 0;
    if (area.x + area.width > epd_width()) area.width = epd_width() - area.x;
    if (area.y + area.height > epd_height()) area.height = epd_height() - area.y;
    if (area.width <= 0 || area.height <= 0) return EPD_DRAW_INVALID_CROP;

    uint32_t ts = esp_timer_get_time() / 1000;

    EpdRect diff_area = epd_difference_image_cropped(
        state->front_fb,
        state->back_fb,
        area,
        state->difference_fb,
        state->dirty_lines,
        state->dirty_columns
    );

    if (diff_area.height == 0 || diff_area.width == 0) {
        epd_leading_skip_discard();
        return EPD_DRAW_SUCCESS;
    }

    uint32_t t1 = esp_timer_get_time() / 1000;

    // The difference image and masks stay full-panel (absolute row indexing);
    // the scan window narrows only what is streamed and scanned.
    EpdRect full = epd_full_screen();
    enum EpdDrawError err = epd_draw_base(
        full,
        state->difference_fb,
        full,
        MODE_PACKING_1PPB_DIFFERENCE | MODE_SKIP_UNCHANGED | mode,
        temperature,
        state->dirty_lines,
        state->dirty_columns,
        state->waveform,
        &area
    );

    uint32_t t2 = esp_timer_get_time() / 1000;

    if (err == EPD_DRAW_SUCCESS) sync_back_fb(state, full);

    uint32_t t3 = esp_timer_get_time() / 1000;

    ESP_LOGD(
        "epdiy",
        "window diff: %dms, draw: %dms, buffer update: %dms, total: %dms",
        t1 - ts,
        t2 - t1,
        t3 - t2,
        t3 - ts
    );
    return err;
}

void epd_hl_set_all_white(EpdiyHighlevelState* state) {
    assert(state != NULL);
    int fb_size = epd_width() / 2 * epd_height();
    memset(state->front_fb, 0xFF, fb_size);
}

void epd_fullclear(EpdiyHighlevelState* state, int temperature) {
    assert(state != NULL);
    epd_hl_set_all_white(state);
    enum EpdDrawError err = epd_hl_update_screen(state, MODE_GC16, temperature);
    assert(err == EPD_DRAW_SUCCESS);
    epd_clear();
}

void epd_hl_waveform(EpdiyHighlevelState* state, const EpdWaveform* waveform) {
    if (waveform == NULL) {
        waveform = epd_get_display()->default_waveform;
    }
    state->waveform = waveform;
}
