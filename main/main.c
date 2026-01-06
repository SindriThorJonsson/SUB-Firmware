#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gptimer.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_dsp.h"

#include "ads8689.h"
#include "network.h"

static const char *TAG = "MAIN";

// =============================================================================
// GPIO Pin Definitions
// =============================================================================
#define PIN_NUM_LED3  20
#define PIN_NUM_LED4  21
#define PIN_NUM_LED5  22
#define PIN_NUM_LED6  26
#define PIN_NUM_LED7  27
#define PIN_NUM_LED8  32
#define PIN_NUM_LED9  33
#define PIN_NUM_INPUT 23

// =============================================================================
// Sampling Configuration
// =============================================================================
#define SAMPLE_RATE   50000.0f
#define PERIOD_US     20
#define TIMER_RES_HZ  20000000  // 20 MHz

// =============================================================================
// FFT Configuration
// =============================================================================
#define POOL_SIZE     ADS8689_POOL_SIZE
#define FREQ_RES      (SAMPLE_RATE / POOL_SIZE)
#define MAX_FREQ_HZ   8500
#define NUM_BINS      ((int)(MAX_FREQ_HZ / FREQ_RES))

// =============================================================================
// Module State
// =============================================================================
static gptimer_handle_t gptimer;
static TaskHandle_t spi_task_handle = NULL;
static portMUX_TYPE timing_mux = portMUX_INITIALIZER_UNLOCKED;

// FFT buffers
static float fft_input[POOL_SIZE * 2];
static float window[POOL_SIZE];
static float magnitudes[POOL_SIZE / 2];
static float measured_vpp = 0.0f;
static float measured_vpp_2 = 0.0f;

// =============================================================================
// Timer Helper
// =============================================================================
static inline uint64_t IRAM_ATTR gptimer_now_ticks(void)
{
    uint64_t now = 0;
    gptimer_get_raw_count(gptimer, &now);
    return now;
}

// =============================================================================
// FFT Processing
// =============================================================================
static void process_fft(void)
{
    gpio_set_level(PIN_NUM_LED5, 1);

    const uint16_t *samples = ads8689_get_top_pool();
    float volts_per_count_top = ads8689_get_volts_per_count_top();
    float volts_per_count_bot = ads8689_get_volts_per_count_bot();
    float mag_to_vpeak = ads8689_get_mag_to_vpeak();

    // Find min/max ADC values for Vpp calculation
    int16_t adc_min = 32767;
    int16_t adc_max = -32768;

    // Apply window and convert to float
    for (int i = 0; i < POOL_SIZE; i++) {
        int16_t sample = (int16_t)(samples[i] ^ 0x8000);  // Convert to signed
        if (sample < adc_min) adc_min = sample;
        if (sample > adc_max) adc_max = sample;
        fft_input[i * 2] = (float)sample * window[i];
        fft_input[i * 2 + 1] = 0.0f;
    }

    // Calculate peak-to-peak voltage for ADC1 (using top ADC's scaling)
    measured_vpp = (float)(adc_max - adc_min) * volts_per_count_top;

    // Calculate peak-to-peak voltage for ADC2 (using bot ADC's scaling)
    const uint16_t *samples_2 = ads8689_get_bot_pool();
    int16_t adc_min_2 = 32767;
    int16_t adc_max_2 = -32768;
    for (int i = 0; i < POOL_SIZE; i++) {
        int16_t sample = (int16_t)(samples_2[i] ^ 0x8000);
        if (sample < adc_min_2) adc_min_2 = sample;
        if (sample > adc_max_2) adc_max_2 = sample;
    }
    measured_vpp_2 = (float)(adc_max_2 - adc_min_2) * volts_per_count_bot;

    // Auto-range FSR independently for each ADC
    ads8689_auto_range_top(measured_vpp);
    ads8689_auto_range_bot(measured_vpp_2);

    // Run FFT in-place
    dsps_fft2r_fc32(fft_input, POOL_SIZE);
    dsps_bit_rev_fc32(fft_input, POOL_SIZE);

    // Calculate magnitudes in peak volts (Vpk)
    for (int i = 0; i < POOL_SIZE / 2; i++) {
        float real = fft_input[i * 2];
        float imag = fft_input[i * 2 + 1];
        magnitudes[i] = sqrtf(real * real + imag * imag) * mag_to_vpeak;
    }

    gpio_set_level(PIN_NUM_LED5, 0);
}

static void send_fft_data(void)
{
    gpio_set_level(PIN_NUM_LED4, 1);

    // Find max magnitude for scaling
    float max_mag = 0.0f;
    for (int i = 0; i < NUM_BINS; i++) {
        if (magnitudes[i] > max_mag) {
            max_mag = magnitudes[i];
        }
    }

    // Get current FSR voltages for each ADC
    float fsr_v_top = ads8689_get_fsr_voltage(ads8689_get_fsr_top());
    float fsr_v_bot = ads8689_get_fsr_voltage(ads8689_get_fsr_bot());

    // Read leak sensor status
    bool leak_detected = gpio_get_level(PIN_NUM_INPUT) != 0;

    // Send via UDP
    network_send_fft(magnitudes, NUM_BINS, max_mag, measured_vpp, measured_vpp_2,
                     fsr_v_top, fsr_v_bot, leak_detected);

    gpio_set_level(PIN_NUM_LED4, 0);
}

// =============================================================================
// SPI Sampling Task
// =============================================================================
static void IRAM_ATTR spi_task(void *arg)
{
    const uint64_t period_ticks = PERIOD_US * (TIMER_RES_HZ / 1000000);
    uint64_t next_tick = gptimer_now_ticks() + period_ticks;

    while (true) {
        // Disable interrupts during timing-critical SPI read
        portENTER_CRITICAL(&timing_mux);

        // Busy-wait on the hardware timer to align start-to-start at 20 us
        while ((int64_t)(next_tick - gptimer_now_ticks()) > 0) {
            // tight loop
        }

        // Perform SPI read immediately after timing point
        bool buffer_full = ads8689_read_sample();
        next_tick += period_ticks;

        portEXIT_CRITICAL(&timing_mux);

        if (buffer_full) {
            // Process FFT and send UDP (non-time-critical)
            process_fft();
            send_fft_data();

            // Update status LED based on external input
            gpio_set_level(PIN_NUM_LED6, gpio_get_level(PIN_NUM_INPUT));

            // Reset for next capture
            ads8689_reset_pool();

            // Re-sync timing after processing pause
            next_tick = gptimer_now_ticks() + period_ticks;
        }
    }
}

// =============================================================================
// GPIO Initialization
// =============================================================================
static void gpio_init(void)
{
    // LED outputs
    gpio_config_t led_conf = {
        .pin_bit_mask = (1ULL << PIN_NUM_LED3) | (1ULL << PIN_NUM_LED4) |
                        (1ULL << PIN_NUM_LED5) | (1ULL << PIN_NUM_LED6) |
                        (1ULL << PIN_NUM_LED7) | (1ULL << PIN_NUM_LED8) |
                        (1ULL << PIN_NUM_LED9),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&led_conf);

    // External input
    gpio_config_t input_conf = {
        .pin_bit_mask = (1ULL << PIN_NUM_INPUT),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&input_conf);
}

static void set_all_leds(int level)
{
    gpio_set_level(PIN_NUM_LED3, level);
    gpio_set_level(PIN_NUM_LED4, level);
    gpio_set_level(PIN_NUM_LED5, level);
    gpio_set_level(PIN_NUM_LED6, level);
    gpio_set_level(PIN_NUM_LED7, level);
    gpio_set_level(PIN_NUM_LED8, level);
    gpio_set_level(PIN_NUM_LED9, level);
}

// =============================================================================
// Timer Initialization
// =============================================================================
static void timer_init(void)
{
    gptimer_config_t timer_config = {
        .clk_src = GPTIMER_CLK_SRC_XTAL,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = TIMER_RES_HZ,
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&timer_config, &gptimer));
    ESP_ERROR_CHECK(gptimer_enable(gptimer));
    ESP_ERROR_CHECK(gptimer_start(gptimer));
    ESP_LOGI(TAG, "Timer started (free-running at %d Hz)", TIMER_RES_HZ);
}

// =============================================================================
// Application Entry Point
// =============================================================================
void app_main(void)
{
    // Initialize GPIO and turn on all LEDs during startup
    gpio_init();
    set_all_leds(1);

    // Initialize network (blocks until connected)
    network_init();
    gpio_set_level(PIN_NUM_LED3, 0);

    network_udp_init();

    // Turn off remaining startup LEDs
    set_all_leds(0);

    // Initialize ADC
    ads8689_init();

    // Initialize timer for precise sampling
    timer_init();

    // Initialize FFT
    esp_err_t ret = dsps_fft2r_init_fc32(NULL, POOL_SIZE);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "FFT init failed");
    }
    dsps_wind_hann_f32(window, POOL_SIZE);

    ESP_LOGI(TAG, "FFT: %d samples, %.1f Hz resolution, %d bins (0-%d Hz)",
             POOL_SIZE, FREQ_RES, NUM_BINS, MAX_FREQ_HZ);

    // Start sampling task on dedicated core with high priority
    xTaskCreatePinnedToCore(spi_task, "spi_task", 4096, NULL,
                            configMAX_PRIORITIES - 1, &spi_task_handle, 1);
}
