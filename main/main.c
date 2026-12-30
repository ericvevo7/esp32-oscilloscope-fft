#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_timer.h"

#define I2C_SCL_IO      22
#define I2C_SDA_IO      21
#define BUTTON_GPIO     18
#define POT_ADC_CHAN    ADC_CHANNEL_6 // GPIO 34

#define OLED_WIDTH      128
#define OLED_HEIGHT     64
#define OLED_PAGES      (OLED_HEIGHT / 8)
#define N_SAMPLES       128
#define PI              3.14159265358979323846f

static i2c_master_dev_handle_t oled_dev = NULL;
static adc_oneshot_unit_handle_t adc1_handle;
static QueueHandle_t frame_queue;
static uint8_t fb[OLED_WIDTH * OLED_PAGES];
static volatile float measured_fs = 4500.0f; // Actual measured sample rate (Hz)

// Minimal 5x7 font for HUD labels & numbers
static const uint8_t font5x7[][5] = {
    {0x3E,0x51,0x49,0x45,0x3E}, // 0 (idx 0)
    {0x00,0x42,0x7F,0x40,0x00}, // 1
    {0x42,0x61,0x51,0x49,0x46}, // 2
    {0x21,0x41,0x45,0x4B,0x31}, // 3
    {0x18,0x14,0x12,0x7F,0x10}, // 4
    {0x27,0x45,0x45,0x45,0x39}, // 5
    {0x3C,0x4A,0x49,0x49,0x30}, // 6
    {0x01,0x71,0x09,0x05,0x03}, // 7
    {0x36,0x49,0x49,0x49,0x36}, // 8
    {0x06,0x49,0x49,0x29,0x1E}, // 9 (idx 9)
    {0x00,0x60,0x60,0x00,0x00}, // . (idx 10)
    {0x00,0x36,0x36,0x00,0x00}, // : (idx 11)
    {0x00,0x00,0x00,0x00,0x00}, // ' ' (idx 12)
    {0x46,0x49,0x49,0x49,0x31}, // S (idx 13)
    {0x3E,0x41,0x41,0x41,0x22}, // C (idx 14)
    {0x3E,0x41,0x41,0x41,0x3E}, // O (idx 15)
    {0x7F,0x09,0x09,0x09,0x06}, // P (idx 16)
    {0x7F,0x49,0x49,0x49,0x41}, // E (idx 17)
    {0x7F,0x09,0x09,0x09,0x01}, // F (idx 18)
    {0x01,0x01,0x7F,0x01,0x01}, // T (idx 19)
    {0x1F,0x20,0x40,0x20,0x1F}, // V (idx 20)
    {0x7F,0x08,0x08,0x08,0x7F}, // H (idx 21)
    {0x44,0x64,0x54,0x4C,0x44}, // z (idx 22)
};

static int font_idx(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    switch (c) {
        case '.': return 10; case ':': return 11; case ' ': return 12;
        case 'S': return 13; case 'C': return 14; case 'O': return 15;
        case 'P': return 16; case 'E': return 17; case 'F': return 18;
        case 'T': return 19; case 'V': return 20; case 'H': return 21;
        case 'z': return 22; default:  return 12;
    }
}

static void fb_draw_str(int x, const char *str) {
    while (*str && x <= OLED_WIDTH - 5) {
        int idx = font_idx(*str++);
        memcpy(&fb[x], font5x7[idx], 5); // Draws directly into top page (y = 0..7)
        x += 6;
    }
}

static esp_err_t oled_cmd(uint8_t cmd) {
    uint8_t buf[2] = {0x00, cmd};
    return i2c_master_transmit(oled_dev, buf, sizeof(buf), 100);
}

static void oled_init(void) {
    const uint8_t init_cmds[] = {
        0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
        0x8D, 0x14, 0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x12,
        0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF
    };
    for (size_t i = 0; i < sizeof(init_cmds); i++) oled_cmd(init_cmds[i]);
}

static void oled_flush(void) {
    for (uint8_t page = 0; page < OLED_PAGES; page++) {
        oled_cmd(0xB0 + page);
        oled_cmd(0x00);
        oled_cmd(0x10);
        uint8_t tx[1 + OLED_WIDTH];
        tx[0] = 0x40;
        memcpy(&tx[1], &fb[page * OLED_WIDTH], OLED_WIDTH);
        i2c_master_transmit(oled_dev, tx, sizeof(tx), 100);
    }
}

static void fb_set_pixel(int x, int y) {
    if (x < 0 || x >= OLED_WIDTH || y < 10 || y >= OLED_HEIGHT) return; // Keep y=0..9 clear for HUD
    fb[x + (y / 8) * OLED_WIDTH] |= (1 << (y % 8));
}

static void compute_fft(float *real, float *imag, int n) {
    int j = 0;
    for (int i = 0; i < n; i++) {
        if (i < j) {
            float tr = real[i]; real[i] = real[j]; real[j] = tr;
            float ti = imag[i]; imag[i] = imag[j]; imag[j] = ti;
        }
        int m = n >> 1;
        while (m >= 1 && j >= m) { j -= m; m >>= 1; }
        j += m;
    }
    for (int size = 2; size <= n; size <<= 1) {
        int half = size >> 1;
        float theta = -2.0f * PI / (float)size;
        float w_step_r = cosf(theta), w_step_i = sinf(theta);
        for (int i = 0; i < n; i += size) {
            float wr = 1.0f, wi = 0.0f;
            for (int k = 0; k < half; k++) {
                int idx1 = i + k, idx2 = idx1 + half;
                float tr = wr * real[idx2] - wi * imag[idx2];
                float ti = wr * imag[idx2] + wi * real[idx2];
                real[idx2] = real[idx1] - tr;
                imag[idx2] = imag[idx1] - ti;
                real[idx1] += tr;
                imag[idx1] += ti;
                float next_wr = wr * w_step_r - wi * w_step_i;
                wi = wr * w_step_i + wi * w_step_r;
                wr = next_wr;
            }
        }
    }
}

// Core 0: High-rate ADC sampling with rising-edge trigger stabilization
static void adc_task(void *arg) {
    int raw_buf[N_SAMPLES * 2]; // Double buffer to search for a trigger edge
    int out_samples[N_SAMPLES];

    while (1) {
        int64_t t0 = esp_timer_get_time();
        for (int i = 0; i < N_SAMPLES * 2; i++) {
            adc_oneshot_read(adc1_handle, POT_ADC_CHAN, &raw_buf[i]);
            esp_rom_delay_us(200);
        }
        int64_t dt = esp_timer_get_time() - t0;
        if (dt > 0) measured_fs = ((float)(N_SAMPLES * 2) * 1000000.0f) / (float)dt;

        // Calculate midpoint to use as the auto-trigger threshold
        long sum = 0;
        for (int i = 0; i < N_SAMPLES; i++) sum += raw_buf[i];
        int trigger_lvl = (int)(sum / N_SAMPLES);

        // Scan first half for a rising edge crossing the midpoint
        int trig_idx = 0;
        for (int i = 1; i < N_SAMPLES; i++) {
            if (raw_buf[i - 1] < trigger_lvl && raw_buf[i] >= trigger_lvl) {
                trig_idx = i;
                break;
            }
        }

        // Copy 128 aligned samples starting at the trigger point
        memcpy(out_samples, &raw_buf[trig_idx], sizeof(out_samples));
        xQueueOverwrite(frame_queue, out_samples);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static void display_task(void *arg) {
    int samples[N_SAMPLES];
    float real[N_SAMPLES], imag[N_SAMPLES];
    int mode = 0;
    int last_btn = 1;
    char hud[24];

    while (1) {
        int btn = gpio_get_level(BUTTON_GPIO);
        if (last_btn == 1 && btn == 0) {
            mode = !mode;
            vTaskDelay(pdMS_TO_TICKS(150));
        }
        last_btn = btn;

        if (xQueueReceive(frame_queue, samples, pdMS_TO_TICKS(50))) {
            memset(fb, 0, sizeof(fb));

            // Divider line under HUD
            for (int x = 0; x < OLED_WIDTH; x++) fb[x + OLED_WIDTH] |= 0x01;

            if (mode == 0) {
                int min_raw = 4095, max_raw = 0;
                long sum = 0;
                for (int i = 0; i < N_SAMPLES; i++) {
                    if (samples[i] < min_raw) min_raw = samples[i];
                    if (samples[i] > max_raw) max_raw = samples[i];
                    sum += samples[i];
                }
                float v_avg = ((float)sum / N_SAMPLES) * (3.3f / 4095.0f);
                snprintf(hud, sizeof(hud), "SCOPE   %.2fV", v_avg);
                fb_draw_str(0, hud);

                for (int x = 0; x < OLED_WIDTH; x += 4) fb_set_pixel(x, 37);
                for (int x = 0; x < OLED_WIDTH; x++) {
                    int y = 63 - (samples[x] * 53 / 4095);
                    fb_set_pixel(x, y);
                }
            } else {
                float mean = 0.0f;
                for (int i = 0; i < N_SAMPLES; i++) mean += samples[i];
                mean /= (float)N_SAMPLES;

                for (int i = 0; i < N_SAMPLES; i++) {
                    float w = 0.5f * (1.0f - cosf(2.0f * PI * i / (N_SAMPLES - 1)));
                    real[i] = (samples[i] - mean) * w;
                    imag[i] = 0.0f;
                }
                compute_fft(real, imag, N_SAMPLES);

                float max_mag = 500.0f;
                int peak_bin = 0;
                float peak_val = 0.0f;
                float mags[N_SAMPLES / 2];

                for (int i = 1; i < N_SAMPLES / 2; i++) {
                    mags[i] = sqrtf(real[i] * real[i] + imag[i] * imag[i]);
                    if (mags[i] > max_mag) max_mag = mags[i];
                    if (mags[i] > peak_val) { peak_val = mags[i]; peak_bin = i; }
                }

                int peak_hz = (peak_val > 500.0f) ? (int)(peak_bin * measured_fs / N_SAMPLES) : 0;
                snprintf(hud, sizeof(hud), "FFT    %4dHz", peak_hz);
                fb_draw_str(0, hud);

                for (int i = 1; i < N_SAMPLES / 2; i++) {
                    int bar_h = (int)((mags[i] / max_mag) * 52.0f);
                    if (bar_h > 52) bar_h = 52;
                    for (int y = 63; y >= 63 - bar_h; y--) fb_set_pixel(i * 2, y);
                }
            }
            oled_flush();
        }
        vTaskDelay(pdMS_TO_TICKS(30));
    }
}

void app_main(void) {
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = I2C_SDA_IO,
        .scl_io_num = I2C_SCL_IO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus_handle;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus_handle));

    uint8_t found_addr = 0;
    if (i2c_master_probe(bus_handle, 0x3C, 100) == ESP_OK) found_addr = 0x3C;
    else if (i2c_master_probe(bus_handle, 0x3D, 100) == ESP_OK) found_addr = 0x3D;
    if (found_addr == 0) return;

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = found_addr,
        .scl_speed_hz = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_cfg, &oled_dev));
    oled_init();

    gpio_config_t btn_conf = {
        .pin_bit_mask = (1ULL << BUTTON_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&btn_conf);

    adc_oneshot_unit_init_cfg_t init_cfg = { .unit_id = ADC_UNIT_1 };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_cfg, &adc1_handle));
    adc_oneshot_chan_cfg_t chan_cfg = {
        .bitwidth = ADC_BITWIDTH_12,
        .atten = ADC_ATTEN_DB_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, POT_ADC_CHAN, &chan_cfg));

    frame_queue = xQueueCreate(1, sizeof(int) * N_SAMPLES);
    xTaskCreatePinnedToCore(adc_task, "adc_task", 4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(display_task, "display_task", 8192, NULL, 4, NULL, 1);
}