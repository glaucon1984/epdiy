#include "render.h"

#include "epd_board.h"
#include "epd_internals.h"
#include "epdiy.h"

#include <assert.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <esp_types.h>
#include <freertos/FreeRTOS.h>
#include <freertos/idf_additions.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <stdalign.h>

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "output_common/line_queue.h"
#include "output_common/lut.h"
#include "output_common/render_context.h"
#include "output_common/spatial_wipe.h"
#include "output_common/render_method.h"
#ifdef RENDER_METHOD_I2S
#include "output_i2s/render_i2s.h"
#endif
#include "output_lcd/render_lcd.h"

static inline int min(int x, int y) {
    return x < y ? x : y;
}
static inline int max(int x, int y) {
    return x > y ? x : y;
}

const int clear_cycle_time = 15;

#define RTOS_ERROR_CHECK(x)       \
    do {                          \
        esp_err_t __err_rc = (x); \
        if (__err_rc != pdPASS) { \
            abort();              \
        }                         \
    } while (0)

static RenderContext_t render_context;

// ESP-IDF task stack sizes and high-water marks are both measured in bytes.
enum {
    EPD_PREP_STACK_BYTES = 4096,
    EPD_PREP_STACK_RESERVE_PERCENT = 20,
    EPD_PREP_STACK_RESERVE_BYTES =
        (EPD_PREP_STACK_BYTES * EPD_PREP_STACK_RESERVE_PERCENT + 99) / 100,
};
static unsigned prep_stack_minimum[NUM_RENDER_THREADS];
static unsigned prep_stack_reported[NUM_RENDER_THREADS];
static bool prep_stack_warned[NUM_RENDER_THREADS];
static int64_t prep_stack_report_us;

// Only the renderer caller samples/logs, after a waveform has finished. Never
// scan stack fill bytes or print from the high-priority feeder/ISR hot path.
static void report_prep_stack_watermarks(void) {
    const int64_t now = esp_timer_get_time();
    const bool periodic = now - prep_stack_report_us >= 60000000;
    for (int i = 0; i < NUM_RENDER_THREADS; ++i) {
        if (render_context.feed_tasks[i] == NULL) continue;
        const unsigned free_bytes = uxTaskGetStackHighWaterMark(render_context.feed_tasks[i]);
        if (free_bytes < prep_stack_minimum[i]) prep_stack_minimum[i] = free_bytes;
        const unsigned minimum = prep_stack_minimum[i];
        const bool below_reserve = minimum < EPD_PREP_STACK_RESERVE_BYTES;
        const bool first = prep_stack_reported[i] == UINT32_MAX;
        const bool dropped = !first && prep_stack_reported[i] >= minimum + 64;
        if (first || periodic || dropped || (below_reserve && !prep_stack_warned[i])) {
            const unsigned percent = minimum * 100 / EPD_PREP_STACK_BYTES;
            if (below_reserve) {
                ESP_LOGE("EpdStack", "epd_prep core=%d min_free=%u/%uB (%u%%) used_peak=%uB reserve=%uB BELOW-20%%; check stack depth/corruption",
                         i, minimum, EPD_PREP_STACK_BYTES, percent,
                         EPD_PREP_STACK_BYTES - minimum, EPD_PREP_STACK_RESERVE_BYTES);
            } else {
                ESP_LOGI("EpdStack", "epd_prep core=%d min_free=%u/%uB (%u%%) used_peak=%uB reserve=%uB OK",
                         i, minimum, EPD_PREP_STACK_BYTES, percent,
                         EPD_PREP_STACK_BYTES - minimum, EPD_PREP_STACK_RESERVE_BYTES);
            }
            prep_stack_reported[i] = minimum;
        }
        prep_stack_warned[i] = below_reserve;
    }
    if (periodic) prep_stack_report_us = now;
}

void epd_push_pixels(EpdRect area, short time, int color) {
    render_context.area = area;
#ifdef RENDER_METHOD_LCD
    epd_push_pixels_lcd(&render_context, time, color);
#else
    epd_push_pixels_i2s(&render_context, area, time, color);
#endif
}

///////////////////////////// Coordination ///////////////////////////////

/**
 * Find the waveform temperature range index for a given temperature in °C.
 * If no range in the waveform data fits the given temperature, return the
 * closest one.
 * Returns -1 if the waveform does not contain any temperature range.
 */
int waveform_temp_range_index(const EpdWaveform* waveform, int temperature) {
    int idx = 0;
    if (waveform->num_temp_ranges == 0) {
        return -1;
    }
    while (idx < waveform->num_temp_ranges - 1 && waveform->temp_intervals[idx].min < temperature) {
        idx++;
    }
    return idx;
}

static int get_waveform_index(const EpdWaveform* waveform, enum EpdDrawMode mode) {
    for (int i = 0; i < waveform->num_modes; i++) {
        if (waveform->mode_data[i]->type == (mode & 0x3F)) {
            return i;
        }
    }
    return -1;
}

/////////////////////////////  API Procedures //////////////////////////////////

// Leading-phase skip, from crossmux's ReadPico port (0x1abin/freeink-sdk 2d40f2b):
// GC16 sequences end on the same phase and are padded with hold phases in front.
// A difference draw starts at the first phase any (to, from) pair on screen
// actually drives; the pixels get the same sequence, so it is lossless. Off until
// epd_set_leading_skip(true).
static bool s_leading_skip_enabled;
static int s_last_leading_skip;
static int s_last_trailing_skip;
static uint8_t s_present[256];
static const uint8_t* s_present_for;
static uint8_t s_first_active[256];
static uint8_t s_last_active[256];

void epd_set_leading_skip(bool enable) {
    s_leading_skip_enabled = enable;
}

// FreeInk: a difference image whose pairs, and whose page packed for the
// compact wipe, the caller worked out ahead (epd_draw_base_known).
static const uint8_t* s_known_packed;
static const uint8_t* s_known_packed_for;
static uint8_t s_known_pair_of[EPD_COMPACT_PAIRS];
static int s_known_pairs;

void epd_leading_skip_discard(void) {
    s_present_for = NULL;
    s_known_packed_for = NULL;
}

int epd_last_leading_skip(void) {
    return s_last_leading_skip;
}

int epd_last_trailing_skip(void) {
    return s_last_trailing_skip;
}

void epd_draw_base_known(
    const uint8_t* data, const uint8_t* present, const uint8_t* packed, const uint8_t* pair_of, int pairs
) {
    memcpy(s_present, present, sizeof(s_present));
    s_present_for = data;
    s_known_packed_for = NULL;
    if (packed != NULL && pair_of != NULL && pairs >= 0 && pairs <= EPD_COMPACT_PAIRS) {
        s_known_packed = packed;
        s_known_packed_for = data;
        s_known_pairs = pairs;
        memcpy(s_known_pair_of, pair_of, sizeof(s_known_pair_of));
    }
}

static void build_first_active(const EpdWaveformPhases* phases) {
    for (int to = 0; to < 16; to++) {
        for (int from = 0; from < 16; from++) {
            int first = phases->phases;
            int last = -1;
            for (int f = 0; f < phases->phases; f++) {
                const uint8_t b = phases->luts[(f * 16 + to) * 4 + from / 4];
                if ((b >> (6 - 2 * (from % 4))) & 3) {
                    if (first == phases->phases) first = f;
                    last = f;
                }
            }
            s_first_active[(to << 4) | from] = (uint8_t)first;
            s_last_active[(to << 4) | from] = (uint8_t)(last < 0 ? 0xFF : last);
        }
    }
}

// Marks the (to << 4) | from pairs of one 4bpp source line. Read while the
// difference is computed, when the line is still in cache.
__attribute__((optimize("O3"))) static void mark_present_line(
    const uint8_t* to, const uint8_t* from, int fb_width
) {
    const uint32_t* tw = (const uint32_t*)to;
    const uint32_t* fw = (const uint32_t*)from;
    uint32_t prev_t = ~tw[0];
    uint32_t prev_f = 0;
    for (int i = 0; i < fb_width / 8; i++) {
        const uint32_t t = tw[i];
        const uint32_t f = fw[i];
        if (t == prev_t && f == prev_f) continue;
        prev_t = t;
        prev_f = f;
        const uint32_t hi = (t & 0xF0F0F0F0u) | ((f & 0xF0F0F0F0u) >> 4);
        const uint32_t lo = ((t & 0x0F0F0F0Fu) << 4) | (f & 0x0F0F0F0Fu);
        s_present[hi & 0xFF] = 1;
        s_present[(hi >> 8) & 0xFF] = 1;
        s_present[(hi >> 16) & 0xFF] = 1;
        s_present[hi >> 24] = 1;
        s_present[lo & 0xFF] = 1;
        s_present[(lo >> 8) & 0xFF] = 1;
        s_present[(lo >> 16) & 0xFF] = 1;
        s_present[lo >> 24] = 1;
    }
}

// Earliest phase any present pair drives. MODE_SKIP_UNCHANGED zeroes to == from
// in every phase (DU keeps black -> black), so those pairs do not count.
static int leading_skip_frames(
    const EpdWaveformPhases* phases, const uint8_t* data, EpdRect area, enum EpdDrawMode mode
) {
    // Rebuilt every draw (cheap): a waveform table may be rewritten in place.
    build_first_active(phases);
    if (s_present_for != data) {
        memset(s_present, 0, sizeof(s_present));
        const size_t n = (size_t)area.width * (size_t)area.height;
        for (size_t i = 0; i < n; i++) s_present[data[i]] = 1;
    }
    const bool skip_unchanged = mode & MODE_SKIP_UNCHANGED;
    const bool keep_black = (mode & MODE_UNKNOWN_WAVEFORM) == MODE_DU;
    int skip = phases->phases;
    for (int i = 0; i < 256; i++) {
        if (!s_present[i]) continue;
        if (skip_unchanged && (i >> 4) == (i & 15) && !(keep_black && i == 0)) continue;
        if (s_first_active[i] < skip) skip = s_first_active[i];
    }
    // All hold: still scan one phase to write zero over the last phase's drive.
    if (skip >= phases->phases) skip = phases->phases - 1;
    return skip < 0 ? 0 : skip;
}

// Trailing counterpart, run after leading_skip_frames (same s_present): phases
// after the last one any present pair drives are dropped, except the table's
// own closing hold phases, which still follow the last drive. A table that
// pads gray-to-gray transitions at the end then costs a black/white change
// only its own length.
static int trailing_skip_frames(const EpdWaveformPhases* phases, enum EpdDrawMode mode) {
    const bool skip_unchanged = mode & MODE_SKIP_UNCHANGED;
    const bool keep_black = (mode & MODE_UNKNOWN_WAVEFORM) == MODE_DU;
    int last_present = -1;
    int last_any = -1;
    for (int i = 0; i < 256; i++) {
        const int last = s_last_active[i] == 0xFF ? -1 : s_last_active[i];
        if (last > last_any) last_any = last;
        if (!s_present[i]) continue;
        if (skip_unchanged && (i >> 4) == (i & 15) && !(keep_black && i == 0)) continue;
        if (last > last_present) last_present = last;
    }
    if (last_present < 0 || last_any < 0) return 0;  // nothing drives: leading skip already left one phase
    const int hold = phases->phases - 1 - last_any;
    const int end = last_present + 1 + hold;
    return end < phases->phases ? phases->phases - end : 0;
}

// FreeInk: the page for the compact wipe (spatial_wipe.h): two pair codes a
// byte, the first pixel's in the low nibble.
__attribute__((optimize("O3"))) static void compact_pack(
    const uint8_t* data, uint8_t* packed, size_t pixels, const uint8_t* code_of
) {
    for (size_t i = 0; i < pixels / 2; i++) {
        packed[i] = (uint8_t)(code_of[data[2 * i]] | code_of[data[2 * i + 1]] << 4);
    }
}

/// Rounded up display height for even division into multi-line buffers.
static inline int rounded_display_height() {
    return (((epd_height() + 7) / 8) * 8);
}

// FIXME: fix misleading naming:
//  area -> buffer dimensions
//  crop -> area taken out of buffer
enum EpdDrawError IRAM_ATTR epd_draw_base(
    EpdRect area,
    const uint8_t* data,
    EpdRect crop_to,
    enum EpdDrawMode mode,
    int temperature,
    const bool* drawn_lines,
    const uint8_t* drawn_columns,
    const EpdWaveform* waveform,
    const EpdRect* scan_window
) {
    if (waveform == NULL) {
        return EPD_DRAW_NO_PHASES_AVAILABLE;
    }
    int waveform_range = waveform_temp_range_index(waveform, temperature);
    if (waveform_range < 0) {
        return EPD_DRAW_NO_PHASES_AVAILABLE;
    }
    int waveform_index = 0;
    uint8_t frame_count = 0;
    const EpdWaveformPhases* waveform_phases = NULL;

    // no waveform required for monochrome mode
    if (!(mode & MODE_EPDIY_MONOCHROME)) {
        waveform_index = get_waveform_index(waveform, mode);
        if (waveform_index < 0) {
            return EPD_DRAW_MODE_NOT_FOUND;
        }

        waveform_phases = waveform->mode_data[waveform_index]->range_data[waveform_range];
        // FIXME: error if not present
        frame_count = waveform_phases->phases;
        ESP_LOGI(
            "epd_path",
            "[upd] waveform_idx=%d type=%u phases=%u temp_range=%d mode=0x%X",
            waveform_index,
            (unsigned)waveform->mode_data[waveform_index]->type,
            (unsigned)frame_count,
            waveform_range,
            (unsigned)mode
        );
    } else {
        frame_count = 1;
    }

    if (crop_to.width < 0 || crop_to.height < 0) {
        return EPD_DRAW_INVALID_CROP;
    }
    // A scan window narrows what the LCD streams, while every mask and the
    // producer's row indexing stay absolute and full-panel: the window
    // machinery below only works over a full-frame `area` (see
    // get_buffer_params, whose max_y formula assumes it).
    assert(scan_window == NULL || (area.x == 0 && area.y == 0 && area.width >= epd_width() &&
                                   area.height >= epd_height()));

    const bool crop = (crop_to.width > 0 && crop_to.height > 0);
    if (crop
        && (crop_to.width > area.width || crop_to.height > area.height || crop_to.x > area.width
            || crop_to.y > area.height)) {
        return EPD_DRAW_INVALID_CROP;
    }

#ifdef RENDER_METHOD_LCD
    if (mode & MODE_PACKING_1PPB_DIFFERENCE && render_context.conversion_lut_size > 1 << 10) {
        ESP_LOGI(
            "epdiy",
            "Using optimized vector implementation on the ESP32-S3, only 1k of %d LUT in use!",
            render_context.conversion_lut_size
        );
    }
#endif

    LutFunctionPair lut_functions = find_lut_functions(mode, render_context.conversion_lut_size);
    if (lut_functions.build_func == NULL || lut_functions.lookup_func == NULL) {
        ESP_LOGE("epdiy", "no output lookup method found for your mode and LUT size!");
        return EPD_DRAW_LOOKUP_NOT_IMPLEMENTED;
    }
    render_context.spatial_luts=NULL;
    render_context.spatial_bands=NULL;
    render_context.spatial_packed=NULL;
    if(mode & MODE_SPATIAL_WIPE_GL) {
#if defined(CONFIG_IDF_TARGET_ESP32S31) && defined(RENDER_METHOD_LCD)
        if(!(mode & MODE_PACKING_1PPB_DIFFERENCE) || !waveform_phases ||
           area.x || area.y || area.width!=epd_width() || area.height!=epd_height() ||
           crop_to.x || crop_to.y || crop_to.width!=area.width || crop_to.height!=area.height)
            return EPD_DRAW_INVALID_CROP;
        const int orient=(mode>>13)&3;
        render_context.spatial_by_y=orient==0 || orient==3;
        const int axis=render_context.spatial_by_y ? epd_height() : epd_width();
        render_context.spatial_luts=heap_caps_malloc(10*256,MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT);
        render_context.spatial_bands=heap_caps_malloc(axis,MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT);
        if(!render_context.spatial_luts || !render_context.spatial_bands) {
            free(render_context.spatial_luts);free(render_context.spatial_bands);
            render_context.spatial_luts=render_context.spatial_bands=NULL;
            return EPD_DRAW_FAILED_ALLOC;
        }
        epd_spatial_bands(render_context.spatial_bands,axis,orient==0 || orient==2);
        frame_count+=9;
        render_context.spatial_reverse=orient==0 || orient==2;
        render_context.spatial_phases=waveform_phases->phases;
#else
        return EPD_DRAW_LOOKUP_NOT_IMPLEMENTED;
#endif
    }

    render_context.area = area;
    render_context.crop_to = crop_to;
    render_context.waveform_range = waveform_range;
    render_context.waveform_index = waveform_index;
    render_context.mode = mode;
    render_context.waveform = waveform;
    render_context.error = EPD_DRAW_SUCCESS;
    render_context.drawn_lines = drawn_lines;
    render_context.data_ptr = data;
    render_context.lut_build_func = lut_functions.build_func;
    render_context.lut_lookup_func = lut_functions.lookup_func;

    render_context.lines_prepared = 0;
    render_context.lines_consumed = 0;
    render_context.scan_offset = scan_window != NULL ? scan_window->y : 0;
    // A window streams exactly its own rows; arbitrary counts run fine (the
    // measured key windows are not multiples of eight).
    render_context.lines_total = scan_window != NULL
                                      ? min(scan_window->height,
                                            rounded_display_height() - render_context.scan_offset)
                                      : rounded_display_height();
    int skip = 0;
    int tail = 0;
    bool present_known = false;
    // FreeInk: a spatial wipe skips the same phases. Band b runs phase
    // frame - b, so it idles until frame skip + b and the nine frames added
    // above still carry the last band to its final phase.
    if (s_leading_skip_enabled && waveform_phases != NULL && waveform_phases->phases > 1
        && (mode & MODE_PACKING_1PPB_DIFFERENCE)) {
        present_known = true;
        skip = leading_skip_frames(waveform_phases, data, area, mode);
        tail = trailing_skip_frames(waveform_phases, mode);
        if (skip + tail >= frame_count) tail = frame_count - skip - 1;
        if (tail < 0) tail = 0;
    }
    s_last_leading_skip = skip;
    s_present_for = NULL;
    // FreeInk: a page packed ahead serves this draw of its difference image
    // and no other.
    const bool packed_known = s_known_packed_for == data;
    s_known_packed_for = NULL;
    render_context.spatial_first_frame = skip;
    if (render_context.spatial_luts) {
        // FreeInk: the compact wipe, when the page has few enough pairs
        // (s_present is as leading_skip_frames left it). The packed page is
        // half a frame buffer of PSRAM, allocated at the first wipe and kept.
        if (present_known && packed_known) {
            // Packed by the caller, with its own numbering of the pairs.
            memcpy(render_context.spatial_pair_of, s_known_pair_of, sizeof(s_known_pair_of));
            render_context.spatial_packed = s_known_packed;
            render_context.spatial_pairs = s_known_pairs;
        } else if (present_known) {
            static uint8_t* packed;
            uint8_t code_of[256];
            const int pairs = epd_compact_codes(s_present, code_of, render_context.spatial_pair_of);
            const size_t pixels = (size_t)area.width * (size_t)area.height;
            if (pairs >= 0 && !packed) {
                packed = heap_caps_malloc(pixels / 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            }
            if (pairs >= 0 && packed) {
                compact_pack(data, packed, pixels, code_of);
                render_context.spatial_packed = packed;
                render_context.spatial_pairs = pairs;
            }
        }
        // A caller that set MODE_SPATIAL_DRIVE_WHITE wants the compact wipe or
        // none: the band lookup would start the frame and fail in it.
        if (!render_context.spatial_packed && (mode & MODE_SPATIAL_DRIVE_WHITE)) {
            free(render_context.spatial_luts);free(render_context.spatial_bands);
            render_context.spatial_luts=render_context.spatial_bands=NULL;
            return EPD_DRAW_LOOKUP_NOT_IMPLEMENTED;
        }
    }

    render_context.current_frame = skip;
    s_last_trailing_skip = tail;
    render_context.cycle_frames = frame_count - skip - tail;
    render_context.phase_times = NULL;
    if (waveform_phases != NULL && waveform_phases->phase_times != NULL) {
        render_context.phase_times = waveform_phases->phase_times;
    }
    if(render_context.spatial_luts) render_context.phase_times=NULL;

    epd_populate_line_mask(
        render_context.line_mask, drawn_columns, render_context.display_width / 4
    );

#ifdef RENDER_METHOD_I2S
    i2s_do_update(&render_context);
#elif defined(RENDER_METHOD_LCD)
    lcd_do_update(&render_context);
#endif

    report_prep_stack_watermarks();

    free(render_context.spatial_luts);free(render_context.spatial_bands);
    render_context.spatial_luts=render_context.spatial_bands=NULL;
    render_context.spatial_packed=NULL;
    if (render_context.error & EPD_DRAW_EMPTY_LINE_QUEUE) {
        ESP_LOGE("epdiy", "line buffer underrun occurred!");
    }

    if (render_context.error != EPD_DRAW_SUCCESS) {
        return render_context.error;
    }
    return EPD_DRAW_SUCCESS;
}

static void IRAM_ATTR render_thread(void* arg) {
    int thread_id = (int)arg;

    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

#ifdef RENDER_METHOD_LCD
        lcd_calculate_frame(&render_context, thread_id);
#elif defined(RENDER_METHOD_I2S)
        if (thread_id == 0) {
            i2s_fetch_frame_data(&render_context, thread_id);
        } else {
            i2s_output_frame(&render_context, thread_id);
        }
#endif

        xSemaphoreGive(render_context.feed_done_smphr[thread_id]);
    }
}

void epd_clear_area(EpdRect area) {
    epd_clear_area_cycles(area, 3, clear_cycle_time);     //  3 --->   1  20251124 test
}

enum EpdDrawError epd_clear_checked(void) {
    render_context.error = EPD_DRAW_SUCCESS;
    epd_clear_area_cycles(epd_full_screen(), 3, clear_cycle_time);
    return render_context.error;
}

enum EpdDrawError epd_clear_once_checked(void) {
    render_context.error = EPD_DRAW_SUCCESS;
    epd_clear_area_cycles(epd_full_screen(), 1, clear_cycle_time);
    return render_context.error;
}

void epd_clear_area_cycles(EpdRect area, int cycles, int cycle_time) {
    const short white_time = cycle_time;
    const short dark_time = cycle_time;

    for (int c = 0; c < cycles; c++) {
        for (int i = 0; i < 10; i++) {                       //  10 --->   3  20251124 test
            epd_push_pixels(area, dark_time, 0);
            if (render_context.error) return;
        }
        for (int i = 0; i < 10; i++) {                       //  10 --->   3  20251124 test
            epd_push_pixels(area, white_time, 1);
            if (render_context.error) return;
        }
        for (int i = 0; i < 3; i++) {                       //  3 --->   1  20251124 test
            epd_push_pixels(area, white_time, 2);
            if (render_context.error) return;
        }
    }
}

void epd_renderer_init(enum EpdInitOptions options) {
    // Either the board should be set in menuconfig or the epd_set_board() must
    // be called before epd_init()
    assert((epd_current_board() != NULL));

    epd_current_board()->init(epd_width());
    epd_control_reg_init();

    render_context.display_width = epd_width();
    render_context.display_height = epd_height();

    size_t lut_size = 0;
    if (options & EPD_LUT_1K) {
        lut_size = 1 << 10;
    } else if (options & EPD_LUT_64K) {
        lut_size = 1 << 16;
    } else if (options == EPD_OPTIONS_DEFAULT) {
#ifdef RENDER_METHOD_LCD
        lut_size = 1 << 10;
#else
        lut_size = 1 << 16;
#endif
    } else {
        ESP_LOGE("epd", "invalid init options: %d", options);
        return;
    }

    ESP_LOGI("epd", "Space used for waveform LUT: %dK", lut_size / 1024);
#if defined(CONFIG_IDF_TARGET_ESP32S31)
    // FreeInk: the S31's PSRAM is cached, and the 64K pixel-pair LUT stays hot while a phase
    // streams. In PSRAM it leaves ~70 KB more internal RAM for Wi-Fi, the JPEG decoder and the
    // BLE controller; a GC16 page took ~940 ms instead of ~920 ms, with no line underruns
    // (Metalio Plus, 02/11/2026).
    render_context.conversion_lut
        = (uint8_t*)heap_caps_malloc(lut_size, MALLOC_CAP_8BIT | MALLOC_CAP_SPIRAM);
#else
    render_context.conversion_lut
        = (uint8_t*)heap_caps_malloc(lut_size, MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL);
#endif
    if (render_context.conversion_lut == NULL) {
        ESP_LOGE("epd", "could not allocate LUT!");
        abort();
    }
    render_context.conversion_lut_size = lut_size;
    render_context.static_line_buffer = NULL;

    render_context.frame_done = xSemaphoreCreateBinary();

    for (int i = 0; i < NUM_RENDER_THREADS; i++) {
        render_context.feed_done_smphr[i] = xSemaphoreCreateBinary();
    }

    // When using the LCD peripheral, we may need padding lines to
    // satisfy the bounce buffer size requirements
    render_context.line_threads = (uint8_t*)heap_caps_malloc(
        rounded_display_height(), MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL
    );
    assert(render_context.line_threads != NULL);
    render_context.line_ready=heap_caps_calloc(rounded_display_height(),1,MALLOC_CAP_INTERNAL);
    assert(render_context.line_ready!=NULL);

    int queue_len = 32;
    if (options & EPD_FEED_QUEUE_32) {
        queue_len = 32;
    } else if (options & EPD_FEED_QUEUE_8) {
        queue_len = 8;
    }
    const EpdDisplay_t* display = epd_get_display();
    if (display != NULL && display->bus_width == 16) {
        queue_len = max(queue_len, 64);
    }
    // 流式预填约 127 行、两线程均分；128 行缓冲约 2～3ms，吃短毛刺（仍靠 panel busy 挡 WiFi）
    // FreeInk: 104, not the vendor's 128. The 192-row prefill needs 96 slots per
    // producer; the 24 rows saved per queue (~14.6 KB of internal RAM for both)
    // pay for the light-sleep code the Metalio Plus standby needs.
    queue_len = max(queue_len, 104);
    ESP_LOGD("epd", "line queue len=%d threads=%d (stream prefill)", queue_len, NUM_RENDER_THREADS);

    if (render_context.conversion_lut == NULL) {
        ESP_LOGE("epd", "could not allocate line mask!");
        abort();
    }

    render_context.line_mask
        = heap_caps_aligned_alloc(16, epd_width() / 4, MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL);
    assert(render_context.line_mask != NULL);

#ifdef RENDER_METHOD_LCD
    size_t queue_elem_size = render_context.display_width / 4;
#elif defined(RENDER_METHOD_I2S)
    size_t queue_elem_size = render_context.display_width;
#endif

    for (int i = 0; i < NUM_RENDER_THREADS; i++) {
        render_context.line_queues[i] = lq_init(queue_len, queue_elem_size);
        prep_stack_minimum[i] = EPD_PREP_STACK_BYTES;
        prep_stack_reported[i] = UINT32_MAX;
        prep_stack_warned[i] = false;
        RTOS_ERROR_CHECK(xTaskCreatePinnedToCoreWithCaps(
            render_thread,
            "epd_prep",
            EPD_PREP_STACK_BYTES,
            (void*)i,
            configMAX_PRIORITIES - 1, // 流式短队列：feed 必须压过 WiFi 等，否则易欠载
            &render_context.feed_tasks[i],
            i,
            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
        ));
    }
    ESP_LOGI("EpdStack", "epd_prep x%d stack=%uB in SPIRAM",
             NUM_RENDER_THREADS, (unsigned)EPD_PREP_STACK_BYTES);
    prep_stack_report_us = esp_timer_get_time();
    report_prep_stack_watermarks();

    const size_t elem_aligned = ((queue_elem_size + 15) / 16) * 16;
    const size_t line_q_bytes =
        (size_t)NUM_RENDER_THREADS * (size_t)queue_len * elem_aligned;
    const size_t line_threads_bytes = (size_t)rounded_display_height();
    const size_t line_mask_bytes = (size_t)epd_width() / 4;
    ESP_LOGD("epd_dram",
#if defined(CONFIG_IDF_TARGET_ESP32S31)
             "render: lut=%u PSRAM; line_q≈%u B; mask/thr INTERNAL=%u B",
#else
             "render: lut=%u INTERNAL; line_q≈%u B; mask/thr INTERNAL=%u B",
#endif
             (unsigned)lut_size, (unsigned)line_q_bytes,
             (unsigned)(line_threads_bytes + line_mask_bytes));
}

void epd_renderer_deinit() {
    const EpdBoardDefinition* epd_board = epd_current_board();

    epd_board->poweroff(epd_ctrl_state());

    for (int i = 0; i < NUM_RENDER_THREADS; i++) {
        if (render_context.feed_tasks[i] != NULL) {
            vTaskDeleteWithCaps(render_context.feed_tasks[i]);
            render_context.feed_tasks[i] = NULL;
        }
        lq_free(&render_context.line_queues[i]);
        vSemaphoreDelete(render_context.feed_done_smphr[i]);
    }

#ifdef RENDER_METHOD_I2S
    i2s_deinit();
#endif

    epd_control_reg_deinit();

    if (epd_board->deinit) {
        epd_board->deinit();
    }

    heap_caps_free(render_context.conversion_lut);
    heap_caps_free(render_context.line_threads);
    heap_caps_free(render_context.line_ready);
    heap_caps_free(render_context.line_mask);
    vSemaphoreDelete(render_context.frame_done);
}

#ifdef RENDER_METHOD_LCD
uint32_t epd_interlace_4bpp_line_VE(
    const uint8_t* to,
    const uint8_t* from,
    uint8_t* interlaced,
    uint8_t* col_dirtyness,
    int fb_width
);
#endif

/**
 * Interlaces `len` nibbles from the buffers `to` and `from` into `interlaced`.
 * In the process, tracks which nibbles differ in `col_dirtyness`.
 * Returns `1` if there are differences, `0` otherwise.
 * Does not require special alignment of the buffers beyond 32 bit alignment.
 */
__attribute__((optimize("O3"))) static inline int _interlace_line_unaligned(
    const uint8_t* to, const uint8_t* from, uint8_t* interlaced, uint8_t* col_dirtyness, int len
) {
    int dirty = 0;
    for (int x = 0; x < len; x++) {
        uint8_t t = *(to + x / 2);
        uint8_t f = *(from + x / 2);
        t = (x % 2) ? (t >> 4) : (t & 0x0f);
        f = (x % 2) ? (f >> 4) : (f & 0x0f);
        col_dirtyness[x / 2] |= (t ^ f) << (4 * (x % 2));
        dirty |= (t ^ f);
        interlaced[x] = (t << 4) | f;
    }
    return dirty;
}

/**
 * Interlaces the lines at `to`, `from` into `interlaced`.
 * returns `1` if there are differences, `0` otherwise.
 */
__attribute__((optimize("O3"))) bool _epd_interlace_line(
    const uint8_t* to,
    const uint8_t* from,
    uint8_t* interlaced,
    uint8_t* col_dirtyness,
    int fb_width
) {
#ifdef RENDER_METHOD_I2S
    return _interlace_line_unaligned(to, from, interlaced, col_dirtyness, fb_width) > 0;
#elif defined(RENDER_METHOD_LCD)
    // Use Vector Extensions with the ESP32-S3.
    // Both input buffers should have the same alignment w.r.t. 16 bytes,
    // as asserted in epd_difference_image_base.
    uint32_t dirty = 0;

    // alignment boundaries in pixels
    int unaligned_len_front_px = ((16 - (uint32_t)to % 16) * 2) % 32;
    int unaligned_len_back_px = (((uint32_t)to + fb_width / 2) % 16) * 2;
    int unaligned_back_start_px = fb_width - unaligned_len_back_px;
    int aligned_len_px = fb_width - unaligned_len_front_px - unaligned_len_back_px;

    dirty |= _interlace_line_unaligned(to, from, interlaced, col_dirtyness, unaligned_len_front_px);
    dirty |= epd_interlace_4bpp_line_VE(
        to + unaligned_len_front_px / 2,
        from + unaligned_len_front_px / 2,
        interlaced + unaligned_len_front_px,
        col_dirtyness + unaligned_len_front_px / 2,
        aligned_len_px
    );
    dirty |= _interlace_line_unaligned(
        to + unaligned_back_start_px / 2,
        from + unaligned_back_start_px / 2,
        interlaced + unaligned_back_start_px,
        col_dirtyness + unaligned_back_start_px / 2,
        unaligned_len_back_px
    );
    return dirty;
#endif
}

EpdRect epd_difference_image_base(
    const uint8_t* to,
    const uint8_t* from,
    EpdRect crop_to,
    int fb_width,
    int fb_height,
    uint8_t* interlaced,
    bool* dirty_lines,
    uint8_t* col_dirtyness
) {
    assert(fb_width % 8 == 0);
    assert(col_dirtyness != NULL);

    // these buffers should be allocated 16 byte aligned
    assert((uint32_t)to % 16 == 0);
    assert((uint32_t)from % 16 == 0);
    assert((uint32_t)col_dirtyness % 16 == 0);
    assert((uint32_t)interlaced % 16 == 0);

    memset(col_dirtyness, 0, fb_width / 2);
    memset(dirty_lines, 0, sizeof(bool) * fb_height);

    int x_end = min(fb_width, crop_to.x + crop_to.width);
    int y_end = min(fb_height, crop_to.y + crop_to.height);

    if (s_leading_skip_enabled) memset(s_present, 0, sizeof(s_present));
    for (int y = crop_to.y; y < y_end; y++) {
        uint32_t offset = y * fb_width / 2;
        int dirty = _epd_interlace_line(
            to + offset, from + offset, interlaced + offset * 2, col_dirtyness, fb_width
        );
        dirty_lines[y] = dirty;
        if (s_leading_skip_enabled) mark_present_line(to + offset, from + offset, fb_width);
    }
    s_present_for = s_leading_skip_enabled ? interlaced : NULL;

    int min_x, min_y, max_x, max_y;
    for (min_x = crop_to.x; min_x < x_end; min_x++) {
        uint8_t mask = min_x % 2 ? 0xF0 : 0x0F;
        if ((col_dirtyness[min_x / 2] & mask) != 0)
            break;
    }
    for (max_x = x_end - 1; max_x >= crop_to.x; max_x--) {
        uint8_t mask = min_x % 2 ? 0xF0 : 0x0F;
        if ((col_dirtyness[max_x / 2] & mask) != 0)
            break;
    }
    for (min_y = crop_to.y; min_y < y_end; min_y++) {
        if (dirty_lines[min_y] != 0)
            break;
    }
    for (max_y = y_end - 1; max_y >= crop_to.y; max_y--) {
        if (dirty_lines[max_y] != 0)
            break;
    }

    EpdRect crop_rect = {
        .x = min_x,
        .y = min_y,
        .width = max(max_x - min_x + 1, 0),
        .height = max(max_y - min_y + 1, 0),
    };

    return crop_rect;
}

EpdRect epd_difference_image(
    const uint8_t* to,
    const uint8_t* from,
    uint8_t* interlaced,
    bool* dirty_lines,
    uint8_t* col_dirtyness
) {
    return epd_difference_image_base(
        to,
        from,
        epd_full_screen(),
        epd_width(),
        epd_height(),
        interlaced,
        dirty_lines,
        col_dirtyness
    );
}

EpdRect epd_difference_image_cropped(
    const uint8_t* to,
    const uint8_t* from,
    EpdRect crop_to,
    uint8_t* interlaced,
    bool* dirty_lines,
    uint8_t* col_dirtyness
) {
    EpdRect result = epd_difference_image_base(
        to, from, crop_to, epd_width(), epd_height(), interlaced, dirty_lines, col_dirtyness
    );
    return result;
}
