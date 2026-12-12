/*
 * Equalizer DSP 3 băng tần thời gian thực - ESP32 DevKitC (ESP-IDF v5.x)
 *
 *  PCM1808 (I2S ADC) --I2S1 RX--> [ESP32: 3x biquad float] --I2S1 TX--> MAX98357A
 *  3 chiết áp  : ADC1 continuous (DMA)  GPIO34 (Bass), GPIO39 (Mid), GPIO36 (Treble)
 *  TFT ST7735  : SPI3 (VSPI) + DMA, 160x128, hiển thị gain + phổ FFT
 *
 *  Core 1: audio_task (DSP)       Core 0: adc_task + display_task
 *
 *  Sơ đồ chân
 *   I2S : MCLK=GPIO0 (-> SCKI PCM1808), BCLK=GPIO26, WS=GPIO25,
 *         DOUT=GPIO22 (-> DIN MAX98357A), DIN=GPIO21 (<- DOUT PCM1808)
 *   SPI : SCLK=GPIO18, MOSI=GPIO23, CS=GPIO5, DC=GPIO16, RST=GPIO17, BL=GPIO4
 *
 *  Lưu ý: ESP32 dùng I2S0 nội bộ cho ADC continuous => audio dùng I2S1.
 */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_adc/adc_continuous.h"
#include "driver/i2s_std.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"

static const char *TAG = "EQ3";

/* ============================ CẤU HÌNH ============================ */
#define FS            44100
#define NB            3
#define FRAMES        256            /* frame stereo / lần xử lý (~5.8 ms) */

#define GAIN_MIN_DB   (-12.0f)
#define GAIN_MAX_DB   (12.0f)

/* I2S */
#define PIN_MCLK      GPIO_NUM_0
#define PIN_BCLK      GPIO_NUM_26
#define PIN_WS        GPIO_NUM_25
#define PIN_DOUT      GPIO_NUM_22
#define PIN_DIN       GPIO_NUM_21

/* TFT */
#define PIN_SCLK      18
#define PIN_MOSI      23
#define PIN_CS        5
#define PIN_DC        16
#define PIN_RST       17
#define PIN_BL        4
#define LCD_W         160
#define LCD_H         128
#define LCD_XOFF      0              /* một số module "green tab" cần 1/2 */
#define LCD_YOFF      0
#define LCD_MADCTL    0xA0           /* landscape; nếu ngược/đảo màu thì thử 0x60,0xC0,0x00 */

/* Chiết áp: Bass=GPIO34 (CH6), Mid=GPIO39 (CH3), Treble=GPIO36 (CH0) */
static const adc_channel_t POT_CH[NB] = { ADC_CHANNEL_6, ADC_CHANNEL_3, ADC_CHANNEL_0 };

typedef enum { F_LOWSHELF, F_PEAK, F_HIGHSHELF } ftype_t;
static const ftype_t BAND_TYPE[NB] = { F_LOWSHELF, F_PEAK, F_HIGHSHELF };
static const float   BAND_FREQ[NB] = { 100.f, 1000.f, 8000.f };
static const float   BAND_Q[NB]    = { 0.707f, 0.9f, 0.707f };

/* ============================ BIẾN CHIA SẺ ============================ */
static volatile float g_gain_db[NB];       /* adc_task ghi, audio/display đọc */

#define FFT_N 256
static float          fft_in[FFT_N];       /* mẫu mono sau EQ, fs/4 = 11025 Hz */
static volatile int   fft_idx   = 0;
static volatile bool  fft_ready = false;

/* ============================ ADC CONTINUOUS (DMA) ============================ */
static adc_continuous_handle_t s_adc;
#define ADC_READ_LEN  256

static void adc_init(void)
{
    adc_continuous_handle_cfg_t h = {
        .max_store_buf_size = 1024,        /* ring buffer DMA */
        .conv_frame_size    = ADC_READ_LEN,
    };
    ESP_ERROR_CHECK(adc_continuous_new_handle(&h, &s_adc));

    adc_digi_pattern_config_t pat[NB];
    for (int i = 0; i < NB; i++) {
        pat[i].atten     = ADC_ATTEN_DB_12;      /* ~0..3.1 V */
        pat[i].channel   = POT_CH[i];
        pat[i].unit      = ADC_UNIT_1;
        pat[i].bit_width = ADC_BITWIDTH_12;
    }
    adc_continuous_config_t c = {
        .pattern_num    = NB,
        .adc_pattern    = pat,
        .sample_freq_hz = 20 * 1000,             /* tối thiểu của ESP32 */
        .conv_mode      = ADC_CONV_SINGLE_UNIT_1,
        .format         = ADC_DIGI_OUTPUT_FORMAT_TYPE1,
    };
    ESP_ERROR_CHECK(adc_continuous_config(s_adc, &c));
    ESP_ERROR_CHECK(adc_continuous_start(s_adc));
}

static void adc_task(void *arg)
{
    uint8_t buf[ADC_READ_LEN];
    float smooth[NB], last[NB];
    for (int i = 0; i < NB; i++) { smooth[i] = -1.0f; last[i] = 999.0f; }

    while (1) {
        uint32_t len = 0;
        if (adc_continuous_read(s_adc, buf, ADC_READ_LEN, &len, 100) != ESP_OK) continue;

        uint32_t sum[NB] = {0}, cnt[NB] = {0};
        for (uint32_t i = 0; i + SOC_ADC_DIGI_RESULT_BYTES <= len; i += SOC_ADC_DIGI_RESULT_BYTES) {
            adc_digi_output_data_t *p = (adc_digi_output_data_t *)&buf[i];
            for (int b = 0; b < NB; b++) {
                if (p->type1.channel == POT_CH[b]) { sum[b] += p->type1.data; cnt[b]++; }
            }
        }

        for (int b = 0; b < NB; b++) {
            if (!cnt[b]) continue;
            float avg = (float)sum[b] / cnt[b];
            smooth[b] = (smooth[b] < 0) ? avg : 0.85f * smooth[b] + 0.15f * avg;

            /* ADC ESP32 kém tuyến tính ở hai đầu -> cắt 150..3950 */
            float n = (smooth[b] - 150.0f) / (3950.0f - 150.0f);
            if (n < 0) n = 0;
            if (n > 1) n = 1;
            float db = GAIN_MIN_DB + (GAIN_MAX_DB - GAIN_MIN_DB) * n;
            if (fabsf(db) < 0.4f) db = 0.0f;              /* vùng chết quanh 0 dB */

            if (fabsf(db - last[b]) >= 0.3f || db == 0.0f) { /* hysteresis */
                if (db != last[b]) ESP_LOGI(TAG, "Band %d: %+.1f dB", b, db);
                last[b] = db;
                g_gain_db[b] = db;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* ============================ BIQUAD (RBJ) ============================ */
typedef struct { float b0, b1, b2, a1, a2; } coef_t;
typedef struct { float x1, x2, y1, y2; } state_t;

static void biquad_design(coef_t *c, ftype_t t, float f0, float q, float gdb)
{
    float A = powf(10.0f, gdb / 40.0f);
    float w0 = 2.0f * (float)M_PI * f0 / FS;
    float cw = cosf(w0), sw = sinf(w0);
    float b0, b1, b2, a0, a1, a2;

    if (t == F_PEAK) {
        float al = sw / (2.0f * q);
        b0 = 1 + al * A; b1 = -2 * cw; b2 = 1 - al * A;
        a0 = 1 + al / A; a1 = -2 * cw; a2 = 1 - al / A;
    } else {
        float al = sw / sqrtf(2.0f);                   /* S = 1 */
        float sA = 2.0f * sqrtf(A) * al;
        if (t == F_LOWSHELF) {
            b0 = A * ((A + 1) - (A - 1) * cw + sA);
            b1 = 2 * A * ((A - 1) - (A + 1) * cw);
            b2 = A * ((A + 1) - (A - 1) * cw - sA);
            a0 = (A + 1) + (A - 1) * cw + sA;
            a1 = -2 * ((A - 1) + (A + 1) * cw);
            a2 = (A + 1) + (A - 1) * cw - sA;
        } else {
            b0 = A * ((A + 1) + (A - 1) * cw + sA);
            b1 = -2 * A * ((A - 1) + (A + 1) * cw);
            b2 = A * ((A + 1) + (A - 1) * cw - sA);
            a0 = (A + 1) - (A - 1) * cw + sA;
            a1 = 2 * ((A - 1) - (A + 1) * cw);
            a2 = (A + 1) - (A - 1) * cw - sA;
        }
    }
    c->b0 = b0 / a0; c->b1 = b1 / a0; c->b2 = b2 / a0;
    c->a1 = a1 / a0; c->a2 = a2 / a0;
}

static inline float biquad_run(const coef_t *c, state_t *s, float x)
{
    float y = c->b0 * x + c->b1 * s->x1 + c->b2 * s->x2 - c->a1 * s->y1 - c->a2 * s->y2;
    s->x2 = s->x1; s->x1 = x;
    s->y2 = s->y1; s->y1 = y;
    return y;
}

/* ============================ I2S (DMA) ============================ */
static i2s_chan_handle_t s_tx, s_rx;

static void i2s_init(void)
{
    i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
    cc.dma_desc_num  = 4;
    cc.dma_frame_num = FRAMES;
    cc.auto_clear    = true;
    ESP_ERROR_CHECK(i2s_new_channel(&cc, &s_tx, &s_rx));

    i2s_std_config_t sc = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(FS),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT,
                                                        I2S_SLOT_MODE_STEREO),
        .gpio_cfg = { .mclk = PIN_MCLK, .bclk = PIN_BCLK, .ws = PIN_WS,
                      .dout = PIN_DOUT, .din = PIN_DIN },
    };
    sc.clk_cfg.clk_src       = I2S_CLK_SRC_APLL;          /* 44.1k chính xác */
    sc.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;     /* MCLK = 11.2896 MHz */

    ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_tx, &sc));
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_rx, &sc));
    ESP_ERROR_CHECK(i2s_channel_enable(s_tx));
    ESP_ERROR_CHECK(i2s_channel_enable(s_rx));
}

static void audio_task(void *arg)
{
    static int32_t buf[FRAMES * 2];                 /* L,R xen kẽ, 24-bit trong slot 32 */
    coef_t  coef[NB];
    state_t st[NB][2];
    float   used[NB];
    memset(st, 0, sizeof(st));
    for (int b = 0; b < NB; b++) {
        used[b] = 0.0f;
        biquad_design(&coef[b], BAND_TYPE[b], BAND_FREQ[b], BAND_Q[b], 0.0f);
    }

    float pre = 1.0f;
    float dec_acc = 0; int dec_cnt = 0;

    while (1) {
        size_t got = 0, wrote = 0;
        if (i2s_channel_read(s_rx, buf, sizeof(buf), &got, 1000) != ESP_OK || !got) continue;

        /* cập nhật hệ số khi gain đổi + headroom chống clip */
        float maxpos = 0;
        for (int b = 0; b < NB; b++) {
            float g = g_gain_db[b];
            if (g != used[b]) {
                used[b] = g;
                biquad_design(&coef[b], BAND_TYPE[b], BAND_FREQ[b], BAND_Q[b], g);
            }
            if (g > maxpos) maxpos = g;
        }
        pre = powf(10.0f, -maxpos / 20.0f);

        size_t n = got / sizeof(int32_t);
        for (size_t i = 0; i < n; i++) {
            int ch = i & 1;
            float x = (buf[i] / 2147483648.0f) * pre;
            for (int b = 0; b < NB; b++) x = biquad_run(&coef[b], &st[b][ch], x);
            if (x >  0.999f) x =  0.999f;
            if (x < -0.999f) x = -0.999f;
            buf[i] = (int32_t)(x * 2147483647.0f);

            /* lấy mẫu mono cho FFT, decimate x4 bằng trung bình */
            if (ch == 0) dec_acc = x;
            else {
                dec_acc = 0.5f * (dec_acc + x);
                static float acc = 0; static int c4 = 0;
                acc += dec_acc;
                if (++c4 == 4) {
                    if (!fft_ready) {
                        fft_in[fft_idx++] = acc * 0.25f;
                        if (fft_idx >= FFT_N) fft_ready = true;
                    }
                    acc = 0; c4 = 0;
                }
            }
        }
        (void)dec_cnt;
        i2s_channel_write(s_tx, buf, got, &wrote, 1000);
    }
}

/* ============================ ST7735 (SPI + DMA) ============================ */
static spi_device_handle_t s_lcd;
static uint16_t fb[LCD_W * LCD_H];                 /* framebuffer RGB565 (đã đảo byte) */

static inline uint16_t rgb(uint8_t r, uint8_t g, uint8_t b)
{
    uint16_t c = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
    return (c >> 8) | (c << 8);
}

static void lcd_pre_cb(spi_transaction_t *t) { gpio_set_level(PIN_DC, (int)t->user); }

static void lcd_write(int dc, const void *d, int n)
{
    if (n <= 0) return;
    spi_transaction_t t = { .length = n * 8, .tx_buffer = d, .user = (void *)dc };
    spi_device_polling_transmit(s_lcd, &t);
}
static void lcd_cmd(uint8_t c) { lcd_write(0, &c, 1); }
static void lcd_cd(uint8_t c, const uint8_t *d, int n) { lcd_cmd(c); lcd_write(1, d, n); }

static void lcd_init(void)
{
    gpio_config_t io = { .pin_bit_mask = (1ULL << PIN_DC) | (1ULL << PIN_RST) | (1ULL << PIN_BL),
                         .mode = GPIO_MODE_OUTPUT };
    gpio_config(&io);

    spi_bus_config_t bc = { .mosi_io_num = PIN_MOSI, .miso_io_num = -1, .sclk_io_num = PIN_SCLK,
                            .quadwp_io_num = -1, .quadhd_io_num = -1,
                            .max_transfer_sz = LCD_W * LCD_H * 2 };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &bc, SPI_DMA_CH_AUTO));
    spi_device_interface_config_t dc = { .clock_speed_hz = 20 * 1000 * 1000, .mode = 0,
                                         .spics_io_num = PIN_CS, .queue_size = 4,
                                         .pre_cb = lcd_pre_cb };
    ESP_ERROR_CHECK(spi_bus_add_device(SPI3_HOST, &dc, &s_lcd));

    gpio_set_level(PIN_RST, 0); vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(PIN_RST, 1); vTaskDelay(pdMS_TO_TICKS(120));

    lcd_cmd(0x01); vTaskDelay(pdMS_TO_TICKS(150));              /* SWRESET */
    lcd_cmd(0x11); vTaskDelay(pdMS_TO_TICKS(255));              /* SLPOUT  */
    lcd_cd(0xB1, (uint8_t[]){0x01, 0x2C, 0x2D}, 3);
    lcd_cd(0xB2, (uint8_t[]){0x01, 0x2C, 0x2D}, 3);
    lcd_cd(0xB3, (uint8_t[]){0x01, 0x2C, 0x2D, 0x01, 0x2C, 0x2D}, 6);
    lcd_cd(0xB4, (uint8_t[]){0x07}, 1);
    lcd_cd(0xC0, (uint8_t[]){0xA2, 0x02, 0x84}, 3);
    lcd_cd(0xC1, (uint8_t[]){0xC5}, 1);
    lcd_cd(0xC2, (uint8_t[]){0x0A, 0x00}, 2);
    lcd_cd(0xC3, (uint8_t[]){0x8A, 0x2A}, 2);
    lcd_cd(0xC4, (uint8_t[]){0x8A, 0xEE}, 2);
    lcd_cd(0xC5, (uint8_t[]){0x0E}, 1);
    lcd_cmd(0x20);                                              /* INVOFF */
    lcd_cd(0x36, (uint8_t[]){LCD_MADCTL}, 1);
    lcd_cd(0x3A, (uint8_t[]){0x05}, 1);                         /* RGB565 */
    lcd_cd(0xE0, (uint8_t[]){0x02,0x1C,0x07,0x12,0x37,0x32,0x29,0x2D,
                             0x29,0x25,0x2B,0x39,0x00,0x01,0x03,0x10}, 16);
    lcd_cd(0xE1, (uint8_t[]){0x03,0x1D,0x07,0x06,0x2E,0x2C,0x29,0x2D,
                             0x2E,0x2E,0x37,0x3F,0x00,0x00,0x02,0x10}, 16);
    lcd_cmd(0x13); vTaskDelay(pdMS_TO_TICKS(10));
    lcd_cmd(0x29); vTaskDelay(pdMS_TO_TICKS(100));              /* DISPON */
    gpio_set_level(PIN_BL, 1);
}

static void lcd_flush(void)
{
    uint8_t ca[4] = { 0, LCD_XOFF, 0, LCD_XOFF + LCD_W - 1 };
    uint8_t ra[4] = { 0, LCD_YOFF, 0, LCD_YOFF + LCD_H - 1 };
    lcd_cd(0x2A, ca, 4);
    lcd_cd(0x2B, ra, 4);
    lcd_cmd(0x2C);
    lcd_write(1, fb, sizeof(fb));                               /* 1 giao dịch DMA */
}

static void fill_rect(int x, int y, int w, int h, uint16_t c)
{
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > LCD_W) w = LCD_W - x;
    if (y + h > LCD_H) h = LCD_H - y;
    for (int j = 0; j < h; j++)
        for (int i = 0; i < w; i++) fb[(y + j) * LCD_W + x + i] = c;
}

/* Font 3x5: '0'-'9', '-', '+', '.' */
static const uint8_t FONT[13][5] = {
    {7,5,5,5,7},{2,6,2,2,7},{7,1,7,4,7},{7,1,7,1,7},{5,5,7,1,1},
    {7,4,7,1,7},{7,4,7,5,7},{7,1,1,1,1},{7,5,7,5,7},{7,5,7,1,7},
    {0,0,7,0,0},{0,2,7,2,0},{0,0,0,0,2}
};
static void draw_text(int x, int y, const char *s, int sc, uint16_t col)
{
    for (; *s; s++, x += 4 * sc) {
        int g = (*s >= '0' && *s <= '9') ? *s - '0' : (*s == '-') ? 10 : (*s == '+') ? 11 : (*s == '.') ? 12 : -1;
        if (g < 0) continue;
        for (int r = 0; r < 5; r++)
            for (int c = 0; c < 3; c++)
                if ((FONT[g][r] >> (2 - c)) & 1) fill_rect(x + c * sc, y + r * sc, sc, sc, col);
    }
}

/* ============================ FFT + hiển thị ============================ */
static void fft(float *re, float *im, int n)
{
    for (int i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { float t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
    }
    for (int len = 2; len <= n; len <<= 1) {
        float ang = -2.0f * (float)M_PI / len, wr = cosf(ang), wi = sinf(ang);
        for (int i = 0; i < n; i += len) {
            float cr = 1, ci = 0;
            for (int k = 0; k < len / 2; k++) {
                int a = i + k, b = i + k + len / 2;
                float vr = re[b] * cr - im[b] * ci, vi = re[b] * ci + im[b] * cr;
                re[b] = re[a] - vr; im[b] = im[a] - vi;
                re[a] += vr;        im[a] += vi;
                float t = cr * wr - ci * wi; ci = cr * wi + ci * wr; cr = t;
            }
        }
    }
}

#define BARS 32
static void display_task(void *arg)
{
    lcd_init();

    float re[FFT_N], im[FFT_N], win[FFT_N], spec[BARS] = {0};
    for (int i = 0; i < FFT_N; i++) win[i] = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * i / (FFT_N - 1));

    const uint16_t band_col[NB] = { rgb(255, 60, 60), rgb(60, 255, 80), rgb(60, 160, 255) };
    const float bin_hz = (FS / 4.0f) / FFT_N;                   /* ~43 Hz */

    while (1) {
        if (fft_ready) {
            for (int i = 0; i < FFT_N; i++) { re[i] = fft_in[i] * win[i]; im[i] = 0; }
            fft_idx = 0; fft_ready = false;
            fft(re, im, FFT_N);

            for (int k = 0; k < BARS; k++) {                    /* 50 Hz .. 5 kHz, log */
                float f0 = 50.0f * powf(100.0f, (float)k / BARS);
                float f1 = 50.0f * powf(100.0f, (float)(k + 1) / BARS);
                int lo = (int)(f0 / bin_hz), hi = (int)(f1 / bin_hz);
                if (lo < 1) lo = 1;
                if (hi <= lo) hi = lo + 1;
                if (hi > FFT_N / 2) hi = FFT_N / 2;
                float m = 0;
                for (int i = lo; i < hi; i++) {
                    float a = sqrtf(re[i] * re[i] + im[i] * im[i]) / (FFT_N / 4.0f);
                    if (a > m) m = a;
                }
                float v = (20.0f * log10f(m + 1e-6f) + 70.0f) / 70.0f;
                if (v < 0) v = 0;
                if (v > 1) v = 1;
                spec[k] = (v > spec[k]) ? v : spec[k] * 0.85f + v * 0.15f;
            }
        }

        memset(fb, 0, sizeof(fb));

        /* Khu vực gain (y 0..39) */
        for (int b = 0; b < NB; b++) {
            float g = g_gain_db[b];
            int x0 = b * 53;
            char txt[12];
            snprintf(txt, sizeof(txt), "%+.1f", g);
            draw_text(x0 + 6, 3, txt, 2, band_col[b]);
            fill_rect(x0 + 3, 20, 49, 10, rgb(40, 40, 40));              /* nền thanh */
            int cx = x0 + 3 + 24;
            int len = (int)(fabsf(g) / GAIN_MAX_DB * 24.0f);
            if (g >= 0) fill_rect(cx, 21, len, 8, band_col[b]);
            else        fill_rect(cx - len, 21, len, 8, band_col[b]);
            fill_rect(cx, 19, 1, 12, rgb(255, 255, 255));                /* vạch 0 dB */
        }

        /* Khu vực phổ (y 40..127) */
        for (int k = 0; k < BARS; k++) {
            int h = (int)(spec[k] * 80.0f);
            uint16_t c = spec[k] > 0.8f ? rgb(255, 40, 40) : spec[k] > 0.5f ? rgb(255, 220, 0) : rgb(0, 220, 80);
            fill_rect(k * 5, LCD_H - 2 - h, 4, h, c);
        }

        lcd_flush();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ============================ MAIN ============================ */
void app_main(void)
{
    for (int b = 0; b < NB; b++) g_gain_db[b] = 0.0f;

    adc_init();
    i2s_init();

    xTaskCreatePinnedToCore(audio_task,   "audio",   8192, NULL, 10, NULL, 1);
    xTaskCreatePinnedToCore(adc_task,     "adc",     4096, NULL, 4,  NULL, 0);
    xTaskCreatePinnedToCore(display_task, "display", 8192, NULL, 3,  NULL, 0);
    ESP_LOGI(TAG, "EQ 3 bang tan @ %d Hz san sang", FS);
}
