#include <stdio.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "SENSOR_JEMBATAN";

/* ---------------- Pin Configuration ---------------- */
#if CONFIG_IDF_TARGET_ESP32S3
  #define I2C_SDA_IO        8
  #define I2C_SCL_IO        9
#else
  #define I2C_SDA_IO        22
  #define I2C_SCL_IO        21
#endif
#define I2C_PORT            I2C_NUM_0
#define I2C_FREQ_HZ         400000
#define I2C_TIMEOUT         pdMS_TO_TICKS(50)

/* ---------------- MPU6500 Registers ---------------- */
#define MPU_ADDR            0x68
#define REG_SMPLRT_DIV      0x19
#define REG_ACCEL_CONFIG    0x1C
#define REG_ACCEL_CONFIG2   0x1D
#define REG_ACCEL_XOUT_H    0x3B
#define REG_PWR_MGMT_1      0x6B
#define REG_WHO_AM_I        0x75

/* ---------------- Acquisition & Edge DSP Parameters (IBDC 2027 TIM 30) ---------------- */
#define FS_HZ               1000
#define SAMPLES             4096        /* Power of 2; df = fs / SAMPLES (~0.244 Hz) */
#define PRE_SAMPLES         200         /* 0.2 s pre-trigger window */
#define N_AXES              3
#define ACCEL_RANGE_SEL     3           /* 0: +-2g, 1: +-4g, 2: +-8g, 3: +-16g FSR */
#define ACCEL_LSB_PER_G     (16384.0f / (float)(1 << ACCEL_RANGE_SEL))
#define ACCEL_DLPF_CFG      1           /* Internal DLPF 184 Hz (datasheet Sec. 5.1; A_DLPF_CFG = 1) */
#define TRIGGER_G           0.10f       /* Impulse trigger threshold relative to adaptive baseline (g) */
#define TRIGGER_COUNTS      (TRIGGER_G * ACCEL_LSB_PER_G)
#define HOLDOFF_SAMPLES     2000        /* 2.0 s post-event holdoff period */
#define WARMUP_SAMPLES      2000        /* 2.0 s initial baseline settling warmup after boot */
#define BASE_ALPHA_WARM     0.05f
#define BASE_ALPHA_RUN      0.002f      /* Adaptive EMA running alpha (~0.5 s time constant at 1 kHz) */
#define BAND_MIN_HZ         3.0f
#define BAND_MAX_HZ         300.0f
#define TAPER_FRAC          0.2f
#define N_PEAKS             3
#define FFT_SELFTEST        0
#define DUMP_RAW            0           /* 1: Dump raw ADC samples over UART for offline Python FFT cross-check */

#if CONFIG_FREERTOS_HZ < FS_HZ
  #error "Set configTICK_RATE_HZ >= FS_HZ (menuconfig -> FreeRTOS -> Kernel). Dengan tick 100 Hz periode 1 ms menjadi 0 tick."
#endif
_Static_assert((SAMPLES & (SAMPLES - 1)) == 0, "SAMPLES harus pangkat 2");
_Static_assert(PRE_SAMPLES < SAMPLES, "PRE_SAMPLES terlalu besar");
_Static_assert((1000 % FS_HZ) == 0, "FS_HZ harus membagi 1000");

#define TRY(x) do { esp_err_t _e = (x); if (_e != ESP_OK) return _e; } while (0)

static const char *AXIS_NAME[N_AXES] = { "X", "Y", "Z" };

static int16_t ring[N_AXES][SAMPLES];
static float   vReal[SAMPLES], vImag[SAMPLES];
static float   tw_cos[SAMPLES / 2], tw_sin[SAMPLES / 2];

/* ---------------- I2C & MPU6500 Driver ---------------- */
static esp_err_t i2c_init(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_SDA_IO,
        .scl_io_num = I2C_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_FREQ_HZ,
    };
    TRY(i2c_param_config(I2C_PORT, &conf));
    return i2c_driver_install(I2C_PORT, conf.mode, 0, 0, 0);
}

static esp_err_t mpu_write(uint8_t reg, uint8_t val)
{
    uint8_t b[2] = { reg, val };
    return i2c_master_write_to_device(I2C_PORT, MPU_ADDR, b, 2, I2C_TIMEOUT);
}

static esp_err_t mpu_read(uint8_t reg, uint8_t *buf, size_t len)
{
    return i2c_master_write_read_device(I2C_PORT, MPU_ADDR, ®, 1, buf, len, I2C_TIMEOUT);
}

static esp_err_t mpu_init(void)
{
    uint8_t id = 0;
    TRY(mpu_read(REG_WHO_AM_I, &id, 1));
    ESP_LOGI(TAG, "WHO_AM_I = 0x%02X (MPU6500 asli biasanya 0x70)", id);
    if (id != 0x70) {
        ESP_LOGW(TAG, "ID tidak 0x70: cek modul/klon dan wiring, lanjut dengan risiko sendiri");
    }
    TRY(mpu_write(REG_PWR_MGMT_1, 0x80));            /* Device reset */
    vTaskDelay(pdMS_TO_TICKS(100));
    TRY(mpu_write(REG_PWR_MGMT_1, 0x01));            /* Wake up, auto-select best clock source */
    vTaskDelay(pdMS_TO_TICKS(50));
    TRY(mpu_write(REG_SMPLRT_DIV, 0x00));            /* 1 kHz internal sample rate (DLPF enabled) */
    TRY(mpu_write(REG_ACCEL_CONFIG, (uint8_t)(ACCEL_RANGE_SEL << 3)));
    TRY(mpu_write(REG_ACCEL_CONFIG2, (uint8_t)(ACCEL_DLPF_CFG & 0x07))); /* ACCEL_FCHOICE_B = 0 (enable DLPF) */

    uint8_t c1 = 0, c2 = 0;                          /* Read back configuration registers for verification */
    TRY(mpu_read(REG_ACCEL_CONFIG, &c1, 1));
    TRY(mpu_read(REG_ACCEL_CONFIG2, &c2, 1));
    ESP_LOGI(TAG, "ACCEL_CONFIG=0x%02X (harus 0x%02X)  ACCEL_CONFIG2=0x%02X (harus 0x%02X)",
             c1, (unsigned)(ACCEL_RANGE_SEL << 3), c2, (unsigned)(ACCEL_DLPF_CFG & 0x07));
    return ESP_OK;
}

static bool read_accel(int16_t out[N_AXES])
{
    uint8_t d[6];
    if (mpu_read(REG_ACCEL_XOUT_H, d, 6) != ESP_OK) return false;
    for (int a = 0; a < N_AXES; a++) {
        out[a] = (int16_t)(((uint16_t)d[2 * a] << 8) | d[2 * a + 1]);
    }
    return true;
}

/* ---------------- 4,096-Point Radix-2 FFT ---------------- */
static void fft_init(void)
{
    for (int k = 0; k < SAMPLES / 2; k++) {
        float a = 2.0f * (float)M_PI * (float)k / (float)SAMPLES;
        tw_cos[k] = cosf(a);
        tw_sin[k] = sinf(a);
    }
}

static void fft(float *re, float *im, int n)
{
    int j = 0;
    for (int i = 0; i < n - 1; i++) {                /* Bit-reversal permutation */
        if (i < j) {
            float t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
        int k = n >> 1;
        while (k <= j) { j -= k; k >>= 1; }
        j += k;
    }
    for (int half = 1; half < n; half <<= 1) {       /* Decimation-in-time butterfly stages */
        int step = n / (half * 2);
        for (int base = 0; base < n; base += half * 2) {
            for (int k = 0; k < half; k++) {
                float c = tw_cos[k * step];
                float s = -tw_sin[k * step];
                int p = base + k, q = p + half;
                float tr = c * re[q] - s * im[q];
                float ti = s * re[q] + c * im[q];
                re[q] = re[p] - tr;  im[q] = im[p] - ti;
                re[p] += tr;         im[p] += ti;
            }
        }
    }
}

/* ---------------- Single-Axis Spectral Analysis ---------------- */
typedef struct { float f; float m; } peak_t;

static void analyze_axis(int axis, int head, float fs_meas)
{
    double sum = 0;
    for (int i = 0; i < SAMPLES; i++) {
        vReal[i] = (float)ring[axis][(head + i) % SAMPLES] / ACCEL_LSB_PER_G;   /* Convert raw counts to g in chronological order */
        sum += vReal[i];
    }
    float mean = (float)(sum / SAMPLES);             /* Remove DC offset (gravity and static sensor tilt) */

    int taper_start = (int)((float)SAMPLES * (1.0f - TAPER_FRAC));
    float peak_g = 0.0f;
    for (int i = 0; i < SAMPLES; i++) {
        float x = vReal[i] - mean;
        if (fabsf(x) > peak_g) peak_g = fabsf(x);
        float w = 1.0f;
        if (i >= taper_start) {
            w = 0.5f * (1.0f + cosf((float)M_PI * (float)(i - taper_start) / (float)(SAMPLES - taper_start)));
        }
        vReal[i] = x * w;
        vImag[i] = 0.0f;
    }

    fft(vReal, vImag, SAMPLES);

    for (int k = 0; k < SAMPLES / 2; k++) {          /* Compute single-sided FFT magnitude in-place (vReal[k]) */
        vReal[k] = sqrtf(vReal[k] * vReal[k] + vImag[k] * vImag[k]);
    }
    const float *mag = vReal;

    float df = fs_meas / (float)SAMPLES;
    int kmin = (int)ceilf(BAND_MIN_HZ / df);
    int kmax = (int)floorf(BAND_MAX_HZ / df);
    if (kmin < 1) kmin = 1;
    if (kmax > SAMPLES / 2 - 2) kmax = SAMPLES / 2 - 2;

    peak_t pk[N_PEAKS];
    memset(pk, 0, sizeof(pk));
    double band_sum = 0.0;
    int band_n = 0;
    for (int k = kmin; k <= kmax; k++) {
        band_sum += mag[k];
        band_n++;
        if (mag[k] > mag[k - 1] && mag[k] >= mag[k + 1]) {
            float a = mag[k - 1], b = mag[k], c = mag[k + 1];
            float den = a - 2.0f * b + c;
            float delta = (fabsf(den) > 1e-12f) ? 0.5f * (a - c) / den : 0.0f;   /* 3-point parabolic sub-bin peak interpolation */
            peak_t p = { ((float)k + delta) * df, b };
            for (int i = 0; i < N_PEAKS; i++) {
                if (p.m > pk[i].m) { peak_t t = pk[i]; pk[i] = p; p = t; }
            }
        }
    }
    float mean_mag = (band_n > 0) ? (float)(band_sum / band_n) : 1.0f;

    ESP_LOGI(TAG, "Sumbu %s | puncak |a| = %.3f g", AXIS_NAME[axis], peak_g);
    for (int i = 0; i < N_PEAKS; i++) {
        if (pk[i].m > 0.0f) {
            ESP_LOGI(TAG, "  Puncak %d: %.2f Hz  (rasio puncak/rata-rata pita = %.1f)", i + 1, pk[i].f, pk[i].m / mean_mag);
            printf("CSV,%s,%d,%.3f,%.4f,%.1f\n", AXIS_NAME[axis], i + 1, pk[i].f, pk[i].m, pk[i].m / mean_mag);
        }
    }
}

static void process_event(int head, float fs_meas)
{
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "fs terukur = %.2f Hz | resolusi bin = %.3f Hz | jendela = %.2f s",
             fs_meas, fs_meas / (float)SAMPLES, (float)SAMPLES / fs_meas);
    for (int a = 0; a < N_AXES; a++) analyze_axis(a, head, fs_meas);
#if DUMP_RAW
    printf("RAW_BEGIN,fs=%.3f,lsb_per_g=%.1f,n=%d\n", fs_meas, ACCEL_LSB_PER_G, SAMPLES);
    for (int i = 0; i < SAMPLES; i++) {
        int idx = (head + i) % SAMPLES;
        printf("RAW,%d,%d,%d,%d\n", i, ring[0][idx], ring[1][idx], ring[2][idx]);
    }
    printf("RAW_END\n");
#endif
    ESP_LOGI(TAG, "========================================");
}

/* ---------------- 1 kHz FreeRTOS Acquisition Task & Trigger State Machine ---------------- */
static void sensor_task(void *arg)
{
    ESP_ERROR_CHECK(i2c_init());
    ESP_ERROR_CHECK(mpu_init());
    fft_init();

#if FFT_SELFTEST
    for (int i = 0; i < SAMPLES; i++) {
        float t = (float)i / (float)FS_HZ;
        float z = 0.30f * expf(-t / 0.5f) * sinf(2.0f * (float)M_PI * 98.7f * t);   /* Vertical bending mode (~98.693 Hz target) */
        float y = 0.10f * expf(-t / 1.0f) * sinf(2.0f * (float)M_PI * 6.16f * t);   /* Fundamental lateral sway mode (~6.155 Hz target) */
        ring[0][i] = 0;
        ring[1][i] = (int16_t)(y * ACCEL_LSB_PER_G);
        ring[2][i] = (int16_t)((1.0f + z) * ACCEL_LSB_PER_G);                       /* Add +1g static gravity offset */
    }
    ESP_LOGI(TAG, "SELFTEST: Z harus ~98.70 Hz, Y harus ~6.16 Hz");
    process_event(0, (float)FS_HZ);
#endif

    const TickType_t period = pdMS_TO_TICKS(1000 / FS_HZ);
    TickType_t last_wake = xTaskGetTickCount();

    int head = 0;
    float baseline[N_AXES] = {0};
    int16_t prev[N_AXES] = {0}, last_good[N_AXES] = {0};
    bool have_base = false;
    int warmup = WARMUP_SAMPLES, holdoff = 0;
    int post_left = -1;
    uint32_t n_total = 0, err_count = 0, late_count = 0, dup_count = 0;
    int64_t t0 = esp_timer_get_time();

    ESP_LOGI(TAG, "Sistem siap. Menunggu pukulan aktuator...");

    for (;;) {
        if (xTaskDelayUntil(&last_wake, period) == pdFALSE) late_count++;   /* Missed deterministic 1 ms tick */

        int16_t x[N_AXES];
        if (read_accel(x)) {
            memcpy(last_good, x, sizeof(x));
        } else {
            memcpy(x, last_good, sizeof(x));
            err_count++;
        }
        if (x[0] == prev[0] && x[1] == prev[1] && x[2] == prev[2]) dup_count++;   /* Duplicate consecutive sample check */
        memcpy(prev, x, sizeof(x));

        for (int a = 0; a < N_AXES; a++) ring[a][head] = x[a];
        head = (head + 1) % SAMPLES;
        n_total++;
        if (!have_base) { for (int a = 0; a < N_AXES; a++) baseline[a] = (float)x[a]; have_base = true; }

        if (post_left < 0) {
            float devmax = 0.0f;
            for (int a = 0; a < N_AXES; a++) {
                float d = fabsf((float)x[a] - baseline[a]);
                if (d > devmax) devmax = d;
            }
            if (warmup == 0 && holdoff == 0 && devmax > TRIGGER_COUNTS) {
                ESP_LOGW(TAG, "Trigger! Mengumpulkan %d sampel pasca-trigger...", SAMPLES - PRE_SAMPLES - 1);
                post_left = SAMPLES - PRE_SAMPLES - 1;
            } else {
                float alpha = (warmup > 0) ? BASE_ALPHA_WARM : BASE_ALPHA_RUN;
                for (int a = 0; a < N_AXES; a++) {
                    float d = (float)x[a] - baseline[a];
                    if (fabsf(d) < TRIGGER_COUNTS) baseline[a] += alpha * d;
                }
                if (warmup > 0) warmup--;
                if (holdoff > 0) holdoff--;
            }
        } else if (--post_left == 0) {
            int64_t dt_us = esp_timer_get_time() - t0;
            float fs_meas = (dt_us > 0) ? (float)n_total * 1e6f / (float)dt_us : (float)FS_HZ;
            ESP_LOGI(TAG, "Diagnostik periode: error I2C=%u, tick terlambat=%u, sampel duplikat=%u (dari %u)",
                     (unsigned)err_count, (unsigned)late_count, (unsigned)dup_count, (unsigned)n_total);

            process_event(head, fs_meas);

            post_left = -1;
            holdoff = HOLDOFF_SAMPLES;
            err_count = late_count = dup_count = n_total = 0;
            last_wake = xTaskGetTickCount();
            t0 = esp_timer_get_time();
            ESP_LOGI(TAG, "Sistem siap. Menunggu pukulan aktuator...");
        }
    }
}

void app_main(void)
{
    xTaskCreate(sensor_task, "sensor_task", 6144, NULL, 5, NULL);
}
