#pragma once
// Read after a stopped scan; no ISR logging is needed for stream diagnosis.
void epd_lcd_get_stream_stats(int* max_eof_gap_us,int* max_eof_work_us);
/** @brief 获取已停止扫描的最近一相 LCD 扫描耗时，单位为微秒。 */
int epd_lcd_get_scan_time_us(void);

#include <driver/gpio.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/**
 * LCD bus configuration parameters.
 */
typedef struct {
    // GPIO numbers of the parallel bus pins.
    gpio_num_t data[16];

    // horizontal clock pin.
    gpio_num_t clock;
    // vertical clock pin
    gpio_num_t ckv;

    // horizontal "Start Pulse", enabling data input on the line shift register
    gpio_num_t start_pulse;
    // latch enable
    gpio_num_t leh;
    // vertical start pulse, resetting the vertical line shift register.
    gpio_num_t stv;
} lcd_bus_config_t;

/// Configuration structure for the LCD-based Epd driver.
typedef struct {
    // high time for CKV in 1/10us.
    size_t pixel_clock;    // = 12000000
    int ckv_high_time;     // = 70
    int line_front_porch;  // = 4
    int le_high_time;      // = 4
    int bus_width;         // = 16
    lcd_bus_config_t bus;
    int dummy_clocks_after_data; // Minimum XCL clocks before the next XLE pulse.
    int white_border_pixels; // Multiple of four; output may only hold/whiten here.
} LcdEpdConfig_t;

typedef bool (*line_cb_func_t)(void*, uint8_t*);
typedef void (*frame_done_func_t)(void*);

void epd_lcd_init(const LcdEpdConfig_t* config, int display_width, int display_height);
void epd_lcd_deinit();
void epd_lcd_frame_done_cb(frame_done_func_t, void* payload);
void epd_lcd_line_source_cb(line_cb_func_t, void* payload);
void epd_lcd_start_frame();
// Stream only `lines` lines starting at gate row `y0`; rows above are skipped
// with fast gate pulses. The line source supplies the window's rows in order.
void epd_lcd_start_frame_at(int y0, int lines);
void epd_lcd_prime_white_border(bool enable);
int epd_lcd_white_border_pixels(void);
/**
 * @brief 中止当前帧（停 LCD/GDMA），供超时路径使用
 */
void epd_lcd_abort_frame();

/// FreeInk: hold XSTL (start_pulse) at `level` as a GPIO while the panel is
/// off, and give it back to LCD DE before the panel is driven again. For the
/// board's power-off and power-on; not per frame.
void epd_lcd_park_start_pulse(int level);
void epd_lcd_attach_start_pulse(void);
/**
 * Set the LCD pixel clock frequency in MHz.
 */
void epd_lcd_set_pixel_clock_MHz(int frequency);
