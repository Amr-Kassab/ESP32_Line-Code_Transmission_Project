#include "oled_scope.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "gpio_interface.h"

static const char *TAG = "oled_scope";

// =============================================================================
// Display & Plot Geometry (128x64 SSD1306)
// =============================================================================
#define OLED_WIDTH          128
#define OLED_HEIGHT         64
#define OLED_PAGES          (OLED_HEIGHT / 8)
#define OLED_FB_SIZE        (OLED_WIDTH * OLED_PAGES)
#define OLED_ADDR_PRIMARY   0x3C
#define OLED_ADDR_ALT       0x3D
#define OLED_I2C_HZ         400000

#define PLOT_X0             26
#define PLOT_WIDTH          (OLED_WIDTH - PLOT_X0)  // 102 columns
#define Y_SEP_LINE          10
#define Y_POS_3V3           17
#define Y_ZERO_V            37
#define Y_NEG_3V3           57
#define PIX_PER_DIV         20

#define BOOT_BTN_GPIO       0
#define BTN_DEBOUNCE_MS     40U
#define BTN_LONG_PRESS_MS   600U
#define RENDER_PERIOD_MS    30U

// =============================================================================
// Timebase Presets (Aligned to 300 ms display bit period / 150 ms half-bit)
// =============================================================================
typedef struct {
    uint64_t    sample_us;
    const char *div_label;
} timebase_preset_t;

static const timebase_preset_t s_timebases[] = {
    {  7500ULL, "150ms" }, // 0.5 bits/div (~2.5 bits on screen)
    { 15000ULL, "300ms" }, // 1.0 bit/div  (~5.1 bits on screen, default)
    { 30000ULL, "600ms" }, // 2.0 bits/div (~10.2 bits on screen)
    { 60000ULL, " 1.2s" }, // 4.0 bits/div (~20.4 bits on screen)
};
#define NUM_TIMEBASES (sizeof(s_timebases) / sizeof(s_timebases[0]))

// =============================================================================
// Module State
// =============================================================================
static i2c_master_bus_handle_t s_i2c_bus = NULL;
static i2c_master_dev_handle_t s_oled_dev = NULL;
static esp_timer_handle_t      s_sample_timer = NULL;
static portMUX_TYPE            s_mux = portMUX_INITIALIZER_UNLOCKED;

static bool    s_initialized = false;
static uint8_t s_tx_buf[1 + OLED_FB_SIZE]; // [0] = 0x40 data control byte, [1..1024] = framebuffer
static uint8_t *const s_fb = &s_tx_buf[1];

static int8_t  s_wave_buf[PLOT_WIDTH];
static int     s_write_idx = 0;
static int8_t  s_live_level = 0;
static uint8_t s_live_ch1 = 0;
static uint8_t s_live_ch2 = 0;
static int8_t  s_shown_level = 0;
static uint8_t s_shown_ch1 = 0;
static uint8_t s_shown_ch2 = 0;
static bool    s_paused = false;
static size_t  s_tb_idx = 1; // Default: 300ms/div

// =============================================================================
// Minimal 5x7 Bitmap Font (column-major, LSB = top row)
// =============================================================================
typedef struct {
    char    ch;
    uint8_t col[5];
} glyph_t;

static const glyph_t s_font[] = {
    { ' ', { 0x00, 0x00, 0x00, 0x00, 0x00 } },
    { '+', { 0x08, 0x08, 0x3E, 0x08, 0x08 } },
    { '-', { 0x08, 0x08, 0x08, 0x08, 0x08 } },
    { '.', { 0x00, 0x60, 0x60, 0x00, 0x00 } },
    { ':', { 0x00, 0x36, 0x36, 0x00, 0x00 } },
    { '0', { 0x3E, 0x51, 0x49, 0x45, 0x3E } },
    { '1', { 0x00, 0x42, 0x7F, 0x40, 0x00 } },
    { '2', { 0x42, 0x61, 0x51, 0x49, 0x46 } },
    { '3', { 0x21, 0x41, 0x45, 0x4B, 0x31 } },
    { '4', { 0x18, 0x14, 0x12, 0x7F, 0x10 } },
    { '5', { 0x27, 0x45, 0x45, 0x45, 0x39 } },
    { '6', { 0x3C, 0x4A, 0x49, 0x49, 0x30 } },
    { '7', { 0x01, 0x71, 0x09, 0x05, 0x03 } },
    { '8', { 0x36, 0x49, 0x49, 0x49, 0x36 } },
    { '9', { 0x06, 0x49, 0x49, 0x29, 0x1E } },
    { 'D', { 0x7F, 0x41, 0x41, 0x22, 0x1C } },
    { 'H', { 0x7F, 0x08, 0x08, 0x08, 0x7F } },
    { 'L', { 0x7F, 0x40, 0x40, 0x40, 0x40 } },
    { 'O', { 0x3E, 0x41, 0x41, 0x41, 0x3E } },
    { 'V', { 0x1F, 0x20, 0x40, 0x20, 0x1F } },
    { 'm', { 0x7C, 0x04, 0x18, 0x04, 0x78 } },
    { 's', { 0x48, 0x54, 0x54, 0x54, 0x20 } },
};

static const uint8_t *find_glyph(char c)
{
    for (size_t i = 0; i < (sizeof(s_font) / sizeof(s_font[0])); i++)
    {
        if (s_font[i].ch == c) { return s_font[i].col; }
    }
    return s_font[0].col;
}

// =============================================================================
// Framebuffer Primitives
// =============================================================================
static inline void fb_set_pixel(int x, int y, bool on)
{
    if (x < 0 || x >= OLED_WIDTH || y < 0 || y >= OLED_HEIGHT) { return; }
    uint8_t mask = (uint8_t)(1U << (y & 7));
    if (on) { s_fb[(y >> 3) * OLED_WIDTH + x] |=  mask; }
    else    { s_fb[(y >> 3) * OLED_WIDTH + x] &= (uint8_t)(~mask); }
}

static void fb_draw_hline(int x, int y, int w, bool on)
{
    for (int i = 0; i < w; i++) { fb_set_pixel(x + i, y, on); }
}

static void fb_draw_vline(int x, int y, int h, bool on)
{
    for (int i = 0; i < h; i++) { fb_set_pixel(x, y + i, on); }
}

static void fb_fill_rect(int x, int y, int w, int h, bool on)
{
    for (int dy = 0; dy < h; dy++) { fb_draw_hline(x, y + dy, w, on); }
}

static void fb_draw_text(int x, int y, const char *str, bool on)
{
    while (*str)
    {
        const uint8_t *cols = find_glyph(*str++);
        for (int cx = 0; cx < 5; cx++)
        {
            uint8_t bits = cols[cx];
            for (int cy = 0; cy < 7; cy++)
            {
                if (bits & (1U << cy)) { fb_set_pixel(x + cx, y + cy, on); }
            }
        }
        x += 6;
    }
}

// =============================================================================
// Low-Level SSD1306 I2C Commands
// =============================================================================
static esp_err_t ssd1306_send_cmds(const uint8_t *cmds, size_t len)
{
    uint8_t buf[32];
    if (len + 1 > sizeof(buf)) { return ESP_ERR_INVALID_SIZE; }
    buf[0] = 0x00; // Co=0, D/C#=0 (command stream)
    memcpy(&buf[1], cmds, len);
    return i2c_master_transmit(s_oled_dev, buf, len + 1, 100);
}

static esp_err_t ssd1306_init_panel(void)
{
    static const uint8_t init_seq[] = {
        0xAE,       // Display OFF
        0xD5, 0x80, // Display clock divide
        0xA8, 0x3F, // Multiplex ratio (64 - 1)
        0xD3, 0x00, // Display offset = 0
        0x40,       // Start line = 0
        0x8D, 0x14, // Enable charge pump
        0x20, 0x00, // Horizontal addressing mode
        0xA1,       // Segment remap (col 127 -> SEG0)
        0xC8,       // COM scan direction remapped
        0xDA, 0x12, // COM pins hardware config (128x64)
        0x81, 0xCF, // Contrast
        0xD9, 0xF1, // Pre-charge period
        0xDB, 0x40, // VCOMH deselect level
        0xA4,       // Resume to RAM content display
        0xA6,       // Normal (non-inverted) display
        0x2E,       // Deactivate scroll
        0xAF        // Display ON
    };
    return ssd1306_send_cmds(init_seq, sizeof(init_seq));
}

static esp_err_t ssd1306_flush(void)
{
    static const uint8_t win_cmds[] = {
        0x21, 0x00, 0x7F, // Column range 0..127
        0x22, 0x00, 0x07  // Page range 0..7
    };
    esp_err_t err = ssd1306_send_cmds(win_cmds, sizeof(win_cmds));
    if (err != ESP_OK) { return err; }
    s_tx_buf[0] = 0x40; // Co=0, D/C#=1 (GDDRAM data stream)
    return i2c_master_transmit(s_oled_dev, s_tx_buf, sizeof(s_tx_buf), 100);
}

// =============================================================================
// Periodic Hardware-Timed Sampler
// =============================================================================
static void on_sample_timer(void *arg)
{
    (void)arg;
    portENTER_CRITICAL(&s_mux);
    if (!s_paused)
    {
        s_shown_level = s_live_level;
        s_shown_ch1   = s_live_ch1;
        s_shown_ch2   = s_live_ch2;
        s_wave_buf[s_write_idx] = s_live_level;
        s_write_idx = (s_write_idx + 1) % PLOT_WIDTH;
    }
    portEXIT_CRITICAL(&s_mux);
}

static void apply_timebase(size_t idx)
{
    s_tb_idx = idx % NUM_TIMEBASES;
    if (s_sample_timer != NULL)
    {
        esp_timer_stop(s_sample_timer);
        esp_timer_start_periodic(s_sample_timer, s_timebases[s_tb_idx].sample_us);
    }
    ESP_LOGI(TAG, "Timebase: %s/div", s_timebases[s_tb_idx].div_label);
}

static void handle_boot_button(void)
{
    static bool     last_raw       = true;
    static bool     debounced      = true;
    static uint32_t last_change_ms = 0;
    static uint32_t press_start_ms = 0;
    static bool     long_handled   = false;

    bool raw = (gpio_read_level(BOOT_BTN_GPIO) == HIGH);
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000ULL);

    if (raw != last_raw)
    {
        last_raw = raw;
        last_change_ms = now;
    }

    if ((now - last_change_ms) >= BTN_DEBOUNCE_MS && raw != debounced)
    {
        debounced = raw;
        if (!debounced)
        {
            press_start_ms = now;
            long_handled = false;
        }
        else if (!long_handled)
        {
            portENTER_CRITICAL(&s_mux);
            s_paused = !s_paused;
            bool paused_now = s_paused;
            portEXIT_CRITICAL(&s_mux);
            ESP_LOGI(TAG, "Scope: %s", paused_now ? "HOLD" : "RUN");
        }
    }

    if (!debounced && !long_handled && (now - press_start_ms) >= BTN_LONG_PRESS_MS)
    {
        long_handled = true;
        apply_timebase(s_tb_idx + 1);
    }
}

static inline int level_to_y(int8_t level)
{
    if (level > 0) { return Y_POS_3V3; }
    if (level < 0) { return Y_NEG_3V3; }
    return Y_ZERO_V;
}

static void render_frame(void)
{
    int8_t  snap[PLOT_WIDTH];
    int8_t  diff_val;
    uint8_t ch1_val;
    uint8_t ch2_val;
    bool    paused;

    portENTER_CRITICAL(&s_mux);
    int start = s_write_idx;
    for (int i = 0; i < PLOT_WIDTH; i++)
    {
        snap[i] = s_wave_buf[(start + i) % PLOT_WIDTH];
    }
    diff_val = s_shown_level;
    ch1_val  = s_shown_ch1;
    ch2_val  = s_shown_ch2;
    paused   = s_paused;
    portEXIT_CRITICAL(&s_mux);

    memset(s_fb, 0, OLED_FB_SIZE);

    // --- 1. Header bar (y = 0..9) ---
    if (diff_val > 0)      { fb_draw_text(0, 1, "+3.3V", true); }
    else if (diff_val < 0) { fb_draw_text(0, 1, "-3.3V", true); }
    else                   { fb_draw_text(0, 1, " 0.0V", true); }

    char ch_str[10];
    snprintf(ch_str, sizeof(ch_str), "1:%c 2:%c", ch1_val ? 'H' : 'L', ch2_val ? 'H' : 'L');
    fb_draw_text(34, 1, ch_str, true);

    if (paused)
    {
        fb_fill_rect(96, 0, 32, 9, true);
        fb_draw_text(100, 1, "HOLD", false);
    }
    else
    {
        fb_draw_text(98, 1, s_timebases[s_tb_idx].div_label, true);
    }

    fb_draw_hline(0, Y_SEP_LINE, OLED_WIDTH, true);

    // --- 2. Y-axis labels & ticks (x = 0..25) ---
    fb_draw_text(0, Y_POS_3V3 - 3, "+3.3", true);
    fb_draw_text(0, Y_ZERO_V  - 3, " 0.0", true);
    fb_draw_text(0, Y_NEG_3V3 - 3, "-3.3", true);

    fb_draw_vline(PLOT_X0 - 1, Y_SEP_LINE + 1, OLED_HEIGHT - Y_SEP_LINE - 1, true);
    fb_set_pixel(PLOT_X0 - 2, Y_POS_3V3, true);
    fb_set_pixel(PLOT_X0 - 2, Y_ZERO_V,  true);
    fb_set_pixel(PLOT_X0 - 2, Y_NEG_3V3, true);

    // --- 3. Graticule grid ---
    for (int x = PLOT_X0 + 2; x < OLED_WIDTH; x += 4)
    {
        fb_set_pixel(x, Y_ZERO_V, true);
    }
    for (int x = PLOT_X0 + 10; x < OLED_WIDTH; x += 10)
    {
        fb_set_pixel(x, Y_POS_3V3, true);
        fb_set_pixel(x, Y_NEG_3V3, true);
    }
    for (int x = PLOT_X0 + PIX_PER_DIV; x < OLED_WIDTH; x += PIX_PER_DIV)
    {
        fb_draw_vline(x, OLED_HEIGHT - 2, 2, true);
    }

    // --- 4. Bold 2-px differential square wave trace ---
    int prev_y = level_to_y(snap[0]);
    for (int i = 0; i < PLOT_WIDTH; i++)
    {
        int x = PLOT_X0 + i;
        int y = level_to_y(snap[i]);

        fb_set_pixel(x, y, true);
        fb_set_pixel(x, y - 1, true);

        if (i > 0 && y != prev_y)
        {
            int y_top = ((y < prev_y) ? y : prev_y) - 1;
            int y_bot = (y > prev_y) ? y : prev_y;
            fb_draw_vline(x, y_top, (y_bot - y_top) + 1, true);
        }
        prev_y = y;
    }

    ssd1306_flush();
}

// =============================================================================
// Public API
// =============================================================================
void oled_scope_set_live_level(int8_t level, uint8_t ch1, uint8_t ch2)
{
    portENTER_CRITICAL(&s_mux);
    s_live_level = level;
    s_live_ch1   = ch1;
    s_live_ch2   = ch2;
    portEXIT_CRITICAL(&s_mux);
}

esp_err_t oled_scope_init(int sda_pin, int scl_pin)
{
    gpio_init_pin(BOOT_BTN_GPIO, INPUT, DRV_5MA);

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = (gpio_num_t)sda_pin,
        .scl_io_num = (gpio_num_t)scl_pin,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 0,
        .trans_queue_depth = 0,
        .flags = {
            .enable_internal_pullup = true,
            .allow_pd = false,
        },
    };

    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_i2c_bus);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "i2c_new_master_bus failed: %s", esp_err_to_name(err));
        return err;
    }

    uint16_t detected_addr = 0;
    if (i2c_master_probe(s_i2c_bus, OLED_ADDR_PRIMARY, 50) == ESP_OK)
    {
        detected_addr = OLED_ADDR_PRIMARY;
    }
    else if (i2c_master_probe(s_i2c_bus, OLED_ADDR_ALT, 50) == ESP_OK)
    {
        detected_addr = OLED_ADDR_ALT;
    }
    else
    {
        ESP_LOGW(TAG, "No SSD1306 OLED detected on SDA=%d SCL=%d (0x3C/0x3D)", sda_pin, scl_pin);
        return ESP_ERR_NOT_FOUND;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = detected_addr,
        .scl_speed_hz = OLED_I2C_HZ,
        .scl_wait_us = 0,
        .flags = { .disable_ack_check = false },
    };

    err = i2c_master_bus_add_device(s_i2c_bus, &dev_cfg, &s_oled_dev);
    if (err != ESP_OK) { return err; }

    err = ssd1306_init_panel();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "SSD1306 init failed: %s", esp_err_to_name(err));
        return err;
    }

    esp_timer_create_args_t timer_args = {
        .callback = &on_sample_timer,
        .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "oled_scope_sampler",
        .skip_unhandled_events = true,
    };
    err = esp_timer_create(&timer_args, &s_sample_timer);
    if (err != ESP_OK) { return err; }

    s_initialized = true;
    apply_timebase(s_tb_idx);
    render_frame();

    ESP_LOGI(TAG, "OLED oscilloscope ready at 0x%02X (SDA=%d, SCL=%d)", detected_addr, sda_pin, scl_pin);
    return ESP_OK;
}

void oled_scope_task(void *pvParameters)
{
    (void)pvParameters;
    while (1)
    {
        if (s_initialized)
        {
            handle_boot_button();
            render_frame();
        }
        vTaskDelay(pdMS_TO_TICKS(RENDER_PERIOD_MS));
    }
}
