#include <stdio.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include "driver/spi_master.h"
#include "driver/gptimer.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_dsp.h"

#define PIN_NUM_CS_T  54
#define PIN_NUM_CS_B  19
#define PIN_NUM_MISO  18
#define PIN_NUM_MOSI  17
#define PIN_NUM_CLK   16
#define PIN_NUM_RST_T 14
#define SPI_HOST     SPI2_HOST  // use VSPI to keep HSPI free and avoid Wi-Fi sharing

#define POOL_SIZE    4096
#define PERIOD_US    20
#define PAUSE_US     500000
#define TIMER_RES_HZ 20000000  // 20 MHz (XTAL/2) -> 50 ns ticks; divider must be >= 2 on ESP32-P4
#define USE_DMA      0         // set to 1 to test DMA; 0 keeps CPU-driven (faster for tiny xfers)

static const char *TAG = "SPI_DMA";

#define SAMPLE_RATE   50000.0f
#define FREQ_RES      (SAMPLE_RATE / POOL_SIZE)  // ~12.2 Hz per bin
#define MAX_FREQ_HZ   10000
#define NUM_BINS      ((int)(MAX_FREQ_HZ / FREQ_RES))  // bins for 0-10kHz

static spi_device_handle_t spi;
static DMA_ATTR uint16_t top_pool[POOL_SIZE];
static DMA_ATTR uint16_t bot_pool[POOL_SIZE];
static float fft_input[POOL_SIZE * 2];
static float window[POOL_SIZE];
static float magnitudes[POOL_SIZE / 2];

static uint8_t rx_buf[8];  // keep out of PSRAM and reuse to avoid stack churn
static size_t pool_pos = 0;
static TaskHandle_t spi_task_handle = NULL;
static gptimer_handle_t gptimer;
static uint8_t tx_buf[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};  // dummy bytes to clock out 4 bytes from the slave
static volatile bool capture_done = false;
static spi_transaction_t trans = {
    .length = 8 * 8,
    .rxlength = 8 * 8,
    .tx_buffer = tx_buf,
};


static void spi_init(void)
{
    spi_bus_config_t buscfg = {
        .mosi_io_num = PIN_NUM_MOSI,
        .miso_io_num = PIN_NUM_MISO,
        .sclk_io_num = PIN_NUM_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4096,
    };

    ESP_ERROR_CHECK(spi_bus_initialize(SPI_HOST, &buscfg, USE_DMA ? SPI_DMA_CH_AUTO : SPI_DMA_DISABLED));

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 40 * 1000 * 1000,  // set to what your slave supports
        .mode = 0,                           // SPI mode 0..3
        .spics_io_num = PIN_NUM_CS_T,
        .queue_size = 1,
    };

    ESP_ERROR_CHECK(spi_bus_add_device(SPI_HOST, &devcfg, &spi));
}

// Returns true if it paused because the pool was full.
static bool IRAM_ATTR spi_read_dma(void)
{
    trans.rx_buffer = rx_buf;

    esp_err_t ret = spi_device_polling_transmit(spi, &trans);  // blocking, minimal overhead
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "spi_device_transmit failed: %s", esp_err_to_name(ret));
        return false;
    }
    top_pool[pool_pos] = (uint16_t)(rx_buf[1] | (rx_buf[0] << 8));
    bot_pool[pool_pos] = (uint16_t)(rx_buf[5] | (rx_buf[4] << 8));
    pool_pos += 1;

    if (pool_pos >= POOL_SIZE) {
        capture_done = true;  // signal capture complete; do not wrap/overwrite
        return true;
    }

    return false;
}

static inline uint64_t IRAM_ATTR gptimer_now_ticks(void)
{
    uint64_t now = 0;
    gptimer_get_raw_count(gptimer, &now);
    return now;
}

static void IRAM_ATTR spi_task(void *arg)
{
    const uint64_t period_ticks = PERIOD_US * (TIMER_RES_HZ / 1000000);
    uint64_t next_tick = gptimer_now_ticks() + period_ticks;

    while (true) {
        bool paused = spi_read_dma();
        if (paused) {
            ESP_ERROR_CHECK(gptimer_stop(gptimer));
            ESP_ERROR_CHECK(gptimer_set_raw_count(gptimer, 0));
            vTaskSuspend(NULL);  // stop after filling pool once
        } else {
            // Busy-wait on the hardware timer to align start-to-start at 20 us
            while ((int64_t)(next_tick - gptimer_now_ticks()) > 0) {
                // tight loop; keep the core dedicated to SPI timing
            }
            next_tick += period_ticks;
        }
    }
}

static void process_fft(void)
{
    // Apply window and convert to float
    for (int i = 0; i < POOL_SIZE; i++) {
        fft_input[i * 2] = (float)((int16_t)(top_pool[i] ^ 0x8000)) * window[i];
        fft_input[i * 2 + 1] = 0.0f;
    }

    // Run FFT in-place
    dsps_fft2r_fc32(fft_input, POOL_SIZE);
    dsps_bit_rev_fc32(fft_input, POOL_SIZE);

    // Calculate magnitudes (only positive frequencies)
    for (int i = 0; i < POOL_SIZE / 2; i++) {
        float real = fft_input[i * 2];
        float imag = fft_input[i * 2 + 1];
        magnitudes[i] = sqrtf(real * real + imag * imag);
    }
}

// Output FFT magnitude data as compact text
// Format: #max_mag,mag0,mag1,mag2,...\n (magnitudes as uint16 scaled 0-65535)
static void dump_fft_bins(void)
{
    // Find max magnitude for scaling
    float max_mag = 0.0f;
    for (int i = 0; i < NUM_BINS; i++) {
        if (magnitudes[i] > max_mag) {
            max_mag = magnitudes[i];
        }
    }

    // Calculate scale factor (avoid division by zero)
    float scale = (max_mag > 0.0f) ? (65535.0f / max_mag) : 1.0f;

    // Send frame: # marker, max magnitude, then comma-separated uint16 values
    printf("#%.2f", max_mag);
    for (int i = 0; i < NUM_BINS; i++) {
        uint16_t val = (uint16_t)(magnitudes[i] * scale);
        printf(",%u", val);
    }
    printf("\n");
}

void initADS(void)
{
    gpio_config_t io_conf = {0};
    // Configure reset pins as outputs
    io_conf.pin_bit_mask = (1ULL << PIN_NUM_RST_T);
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    esp_err_t ret = gpio_config(&io_conf);
    gpio_set_level(PIN_NUM_RST_T, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
}

void app_main(void)
{
    spi_init();
    initADS();
    gptimer_config_t timer_config = {
        .clk_src = GPTIMER_CLK_SRC_XTAL,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = TIMER_RES_HZ,
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&timer_config, &gptimer));

    ESP_ERROR_CHECK(gptimer_enable(gptimer));
    ESP_ERROR_CHECK(gptimer_start(gptimer));  // free-run; we poll for timing

    // Initialize FFT tables (call once at startup)
    esp_err_t ret = dsps_fft2r_init_fc32(NULL, POOL_SIZE);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "FFT init failed");
    }

    // Initialize Hann window
    dsps_wind_hann_f32(window, POOL_SIZE);
    // Run SPI loop on a dedicated core with high priority to minimize jitter
    xTaskCreatePinnedToCore(spi_task, "spi_task", 4096, NULL, configMAX_PRIORITIES - 1, &spi_task_handle, 1);

    // Continuous capture loop
    while (true) {
        // Wait until capture completes
        while (!capture_done) {
            vTaskDelay(pdMS_TO_TICKS(1));
        }

        process_fft();
        dump_fft_bins();

        // Reset for next capture
        pool_pos = 0;
        capture_done = false;
        ESP_ERROR_CHECK(gptimer_set_raw_count(gptimer, 0));
        ESP_ERROR_CHECK(gptimer_start(gptimer));
        vTaskResume(spi_task_handle);
    }
}
