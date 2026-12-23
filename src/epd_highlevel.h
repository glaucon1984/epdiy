/**
 * @file "epd_highlevel.h"
 * @brief High-level API for drawing to e-paper displays.
 *
 * The functions in this library provide a simple way to manage updates of e-paper display.
 * To use it, follow the steps below:
 *
 * 1. First, we declare a global object that manages the display state.
 *
 * 		EpdiyHighlevelState hl;
 *
 * 2. Then, the driver and framebuffers must be initialized.
 *
 * 		epd_init(EPD_LUT_1K);
 * 		hl = epd_hl_init(EPD_BUILTIN_WAVEFORM);
 *
 * 3. Now, we can draw to the allocated framebuffer,
 *    using the draw and text functions defined in `epdiy.h`.
 *    This will not yet update the display, but only its representation in memory.
 *
 * 		// A reference to the framebuffer
 * 		uint8_t* fb = epd_hl_get_framebuffer(&hl);
 *
 * 		// draw a black rectangle
 * 		EpdRect some_rect = {
 * 			.x = 100,
 * 			.y = 100,
 * 			.width = 100,
 * 			.height = 100
 * 		};
 * 		epd_fill_rect(some_rect, 0x0, fb);
 *
 * 		// write a message
 * 		int cursor_x = 100;
 * 		int cursor_y = 300;
 * 		epd_write_default(&FiraSans, "Hello, World!", &cursor_x, &cursor_y, fb);
 *
 * 		// finally, update the display!
 * 		int temperature = 25;
 * 		epd_poweron();
 * 		EpdDrawError err = epd_hl_update_screen(&hl, MODE_GC16, temperature);
 * 		epd_poweroff();
 *
 * 	That's it! For many application, this will be enough.
 * 	For special applications and requirements, have a
 * 	closer look at the `epdiy.h` header.
 *
 *  Colors
 *  ======
 *
 *  Since most displays only support 16 colors, we're only using the upper 4 bits (nibble) of a byte
 * to detect the color.
 *
 * 		char pixel_color = color & 0xF0;
 *
 *  So keep in mind, when passing a color to any function, to always set the upper 4 bits, otherwise
 * the color would be black.
 *
 *  Possible colors are `0xF0` (white) through `0x80` (median gray) til `0x00` (black).
 */

#ifdef __cplusplus
extern "C" {

#endif
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "epdiy.h"

#define EPD_BUILTIN_WAVEFORM NULL

/// Holds the internal state of the high-level API.
typedef struct {
    /// The "front" framebuffer object.
    uint8_t* front_fb;
    /// The "back" framebuffer object.
    uint8_t* back_fb;
    /// Buffer for holding the interlaced difference image.
    uint8_t* difference_fb;
    /// Tainted lines based on the last difference calculation.
    bool* dirty_lines;
    /// Tainted column nibbles based on the last difference calculation.
    uint8_t* dirty_columns;
    /// The waveform information to use.
    const EpdWaveform* waveform;
} EpdiyHighlevelState;

/**
 * Initialize a state object.
 * This allocates two framebuffers and an update buffer for
 * the display in the external PSRAM.
 * In order to keep things simple, a chip reset is triggered if this fails.
 *
 * @param waveform: The waveform to use for updates.
 * 		If you did not create your own, this will be `EPD_BUILTIN_WAVEFORM`.
 * @returns An initialized state object.
 */
EpdiyHighlevelState epd_hl_init(const EpdWaveform* waveform);

/// Get a reference to the front framebuffer.
/// Use this to draw on the framebuffer before updating the screen with `epd_hl_update_screen()`.
uint8_t* epd_hl_get_framebuffer(EpdiyHighlevelState* state);

/// Get a reference to the back framebuffer (last displayed image).
uint8_t* epd_hl_get_back_framebuffer(EpdiyHighlevelState* state);

/**
 * Update the EPD screen to match the content of the front frame buffer.
 * Prior to this, power to the display must be enabled via `epd_poweron()`
 * and should be disabled afterwards if no immediate additional updates follow.
 *
 * @param state: A reference to the `EpdiyHighlevelState` object used.
 * @param mode: The update mode to use.
 * 		Additional mode settings like the framebuffer format or
 * 		previous display state are determined by the driver and must not be supplied here.
 * 		In most cases, one of `MODE_GC16` and `MODE_GL16` should be used.
 * @param temperature: Environmental temperature of the display in °C.
 * @returns `EPD_DRAW_SUCCESS` on sucess, a combination of error flags otherwise.
 */
enum EpdDrawError epd_hl_update_screen(
    EpdiyHighlevelState* state, enum EpdDrawMode mode, int temperature
);

enum EpdDrawError epd_hl_update_screen_full(
    EpdiyHighlevelState* state, enum EpdDrawMode mode, int temperature
);

enum EpdDrawError epd_hl_update_screen_from_white(
    EpdiyHighlevelState* state, enum EpdDrawMode mode, int temperature
);

/**
 * Update an area of the screen to match the content of the front framebuffer.
 * Supplying a small area to update can speed up the update process.
 * Prior to this, power to the display must be enabled via `epd_poweron()`
 * and should be disabled afterwards if no immediate additional updates follow.
 *
 * @param state: A reference to the `EpdiyHighlevelState` object used.
 * @param mode: See `epd_hl_update_screen()`.
 * @param temperature: Environmental temperature of the display in °C.
 * @param area: Area of the screen to update.
 * @returns `EPD_DRAW_SUCCESS` on sucess, a combination of error flags otherwise.
 */
enum EpdDrawError epd_hl_update_area(
    EpdiyHighlevelState* state, enum EpdDrawMode mode, int temperature, EpdRect area
);

/**
 * Update a window of the screen to match the front framebuffer, scanning only
 * the window's rows (the area call above still scans the whole panel).
 * The glass outside the window keeps what it already shows; the front and back
 * framebuffers stay full-panel and are indexed by absolute row.
 *
 * @param window: Row range to scan. Within the window's rows the diff covers
 * 		the full line width, so every changed pixel of those rows drives,
 * 		including columns outside the window; `x`/`width` bound the checked
 * 		area, not the driven one. Pixels on other rows keep whatever the
 * 		glass shows and wait for a whole-panel pass.
 */
enum EpdDrawError epd_hl_update_window(
    EpdiyHighlevelState* state, enum EpdDrawMode mode, int temperature, EpdRect window
);

/**
 * Reset the front framebuffer to a white state.
 *
 * @param state: A reference to the `EpdiyHighlevelState` object used.
 */
void epd_hl_set_all_white(EpdiyHighlevelState* state);

/**
 * Bring the display to a fully white state and get rid of any
 * remaining artifacts.
 */
void epd_fullclear(EpdiyHighlevelState* state, int temperature);

/**
 * Just changes the used Waveform
 */
void epd_hl_waveform(EpdiyHighlevelState* state, const EpdWaveform* waveform);

/**
 * FreeInk: where the time of the last epd_hl_update_screen_full() went, in
 * microseconds: building the difference image, drawing it (epd_draw_base), and
 * copying the front buffer to the back buffer.
 */
void epd_hl_last_timing(int* diff_us, int* draw_us, int* copy_us);

/**
 * FreeInk: a frame prepared ahead.
 *
 * A consumer that knows its next frame before it is asked for (a reader that
 * has drawn the following page) can have the work epd_hl_update_screen_full()
 * does before its first phase done while it idles: the difference image
 * against the frame on the glass, the pairs it holds, and the page packed for
 * the compact wipe. The update then goes straight to the draw.
 *
 *     uint8_t* fb = epd_hl_prepare_begin(&hl);   // NULL: no memory
 *     ... draw the next frame into fb, as into the front buffer ...
 *     epd_hl_prepare_finish(&hl, true, stop, ctx);
 *
 *     // later, when the frame is to be shown: change in fb what has to be
 *     // different now, and tell which bytes
 *     epd_hl_prepared_touch(&hl, first_byte, bytes);
 *     if (epd_hl_prepared_adopt(&hl)) {
 *         err = epd_hl_update_screen_adopted(&hl, mode, temperature);
 *     }
 *
 * The prepared frame is compared with the back buffer as it was at
 * epd_hl_prepare_finish(). Every update drops it, since it changes the back
 * buffer; a caller that changes the back buffer itself must call
 * epd_hl_prepared_discard(). The spare buffers are allocated at the first use
 * and kept: four frame buffers of PSRAM with the packed page.
 */

/// The spare frame buffer to draw the next frame into, or NULL without memory.
/// Any frame prepared before is dropped.
uint8_t* epd_hl_prepare_begin(EpdiyHighlevelState* state);

/// Builds the difference image of the spare frame buffer against the back
/// buffer, and with `pack` the packed page of the compact wipe when the frame
/// has few enough pairs. `stop`, when not NULL, is asked every 16 rows; if it
/// returns true the work ends there and nothing is prepared. Returns true when
/// the frame is ready.
bool epd_hl_prepare_finish(
    EpdiyHighlevelState* state, bool pack, bool (*stop)(void* context), void* context
);

/// True while a prepared frame is ready and no update has dropped it.
bool epd_hl_prepared_ready(void);

/// Drops the prepared frame.
void epd_hl_prepared_discard(void);

/// After the caller changed `bytes` bytes from byte `first` of the spare frame
/// buffer of a ready frame: redoes their part of the difference image, the
/// pair counts and the packed page. A pixel pair the packed page has no code
/// for drops the packed page, and the update packs the page itself.
void epd_hl_prepared_touch(EpdiyHighlevelState* state, size_t first, size_t bytes);

/// Makes the prepared frame the front buffer (the two frame buffers and the
/// two difference buffers change places, so epd_hl_get_framebuffer() returns
/// another address from here on). Returns false, with nothing changed, when no
/// frame is ready.
bool epd_hl_prepared_adopt(EpdiyHighlevelState* state);

/// epd_hl_update_screen_full() for the frame epd_hl_prepared_adopt() just made
/// the front buffer: it draws without building the difference image. If
/// anything was drawn since the adoption it is epd_hl_update_screen_full().
enum EpdDrawError epd_hl_update_screen_adopted(
    EpdiyHighlevelState* state, enum EpdDrawMode mode, int temperature
);

/// Where the time of the last epd_hl_prepare_finish() went, in microseconds.
void epd_hl_prepare_timing(int* diff_us, int* pack_us);

#ifdef __cplusplus
}
#endif
