#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gptimer.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_dsp.h"

#include "esp_ldo_regulator.h"

#include "nvs_flash.h"
#include "ads8689.h"
#include "pga854.h"
#include "network.h"

static const char *TAG = "MAIN";

// =============================================================================
// GPIO Pin Definitions
// =============================================================================
#define PIN_NUM_LED3  20
#define PIN_NUM_LED4  21
#define PIN_NUM_LED5  22
#define PIN_NUM_LED6  26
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
static float magnitudes_top[POOL_SIZE / 2];
static float magnitudes_bot[POOL_SIZE / 2];
static float measured_vpp_top = 0.0f;
static float measured_vpp_bot = 0.0f;
static float measured_vpp_adc_top = 0.0f;
static float measured_vpp_adc_bot = 0.0f;
static float control_vpp_adc_top = 0.0f;
static float control_vpp_adc_bot = 0.0f;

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
static void compute_fft_magnitudes(const uint16_t *samples,
                                   float adc_mean,
                                   float mag_to_vpeak_adc,
                                   float *out_magnitudes)
{
    for (int i = 0; i < POOL_SIZE; i++) {
        int16_t sample = (int16_t)(samples[i] ^ 0x8000);
        float centered_sample = (float)sample - adc_mean;
        fft_input[i * 2] = centered_sample * window[i];
        fft_input[i * 2 + 1] = 0.0f;
    }

    dsps_fft2r_fc32(fft_input, POOL_SIZE);
    dsps_bit_rev_fc32(fft_input, POOL_SIZE);

    for (int i = 0; i < POOL_SIZE / 2; i++) {
        float real = fft_input[i * 2];
        float imag = fft_input[i * 2 + 1];
        out_magnitudes[i] = sqrtf(real * real + imag * imag) * mag_to_vpeak_adc;
    }
}

static float find_max_magnitude(const float *magnitudes, int num_bins)
{
    float max_mag = 0.0f;
    for (int i = 1; i < num_bins; i++) {
        if (magnitudes[i] > max_mag) {
            max_mag = magnitudes[i];
        }
    }
    return max_mag;
}

static void process_fft(void)
{
    const float rms_to_vpp = 2.0f * 1.41421356f;   // Sine-equivalent Vpp from RMS
    const float spike_limit_factor = 3.5f;         // Limit one-sample spikes in auto-gain path
    const uint16_t *samples_top = ads8689_get_top_pool();
    const uint16_t *samples_bot = ads8689_get_bot_pool();
    float volts_per_count_top_adc = ads8689_get_volts_per_count_top();
    float volts_per_count_bot_adc = ads8689_get_volts_per_count_bot();
    float mag_to_vpeak_top_adc = ads8689_get_mag_to_vpeak();
    float mag_to_vpeak_bot_adc = mag_to_vpeak_top_adc;
    if (volts_per_count_top_adc > 0.0f) {
        mag_to_vpeak_bot_adc *= (volts_per_count_bot_adc / volts_per_count_top_adc);
    }
    float gain_top = pga854_get_gain_value(pga854_get_gain_top());
    float gain_bot = pga854_get_gain_value(pga854_get_gain_bot());

    // Top channel Vpp (input to top PGA chain).
    int16_t adc_min_top = 32767;
    int16_t adc_max_top = -32768;
    int64_t adc_sum_top = 0;
    int64_t adc_sum_sq_top = 0;
    for (int i = 0; i < POOL_SIZE; i++) {
        int16_t sample_top = (int16_t)(samples_top[i] ^ 0x8000);
        if (sample_top < adc_min_top) adc_min_top = sample_top;
        if (sample_top > adc_max_top) adc_max_top = sample_top;
        adc_sum_top += sample_top;
        adc_sum_sq_top += (int32_t)sample_top * (int32_t)sample_top;
    }
    measured_vpp_adc_top = (float)(adc_max_top - adc_min_top) * volts_per_count_top_adc;
    float adc_mean_top = (float)adc_sum_top / (float)POOL_SIZE;
    float adc_mean_sq_top = (float)adc_sum_sq_top / (float)POOL_SIZE;
    float adc_var_top = adc_mean_sq_top - (adc_mean_top * adc_mean_top);
    if (adc_var_top < 0.0f) adc_var_top = 0.0f;
    float rms_vpp_adc_top = sqrtf(adc_var_top) * volts_per_count_top_adc * rms_to_vpp;
    control_vpp_adc_top = fminf(measured_vpp_adc_top, rms_vpp_adc_top * spike_limit_factor);

    // Bottom channel Vpp and mean for FFT/DC removal.
    int16_t adc_min_bot = 32767;
    int16_t adc_max_bot = -32768;
    int64_t adc_sum_bot = 0;
    int64_t adc_sum_sq_bot = 0;

    // First pass on bottom channel: collect min/max and mean for DC removal.
    for (int i = 0; i < POOL_SIZE; i++) {
        int16_t sample_bot = (int16_t)(samples_bot[i] ^ 0x8000);  // Convert to signed
        if (sample_bot < adc_min_bot) adc_min_bot = sample_bot;
        if (sample_bot > adc_max_bot) adc_max_bot = sample_bot;
        adc_sum_bot += sample_bot;
        adc_sum_sq_bot += (int32_t)sample_bot * (int32_t)sample_bot;
    }
    float adc_mean_bot = (float)adc_sum_bot / (float)POOL_SIZE;

    measured_vpp_adc_bot = (float)(adc_max_bot - adc_min_bot) * volts_per_count_bot_adc;
    float adc_mean_sq_bot = (float)adc_sum_sq_bot / (float)POOL_SIZE;
    float adc_var_bot = adc_mean_sq_bot - (adc_mean_bot * adc_mean_bot);
    if (adc_var_bot < 0.0f) adc_var_bot = 0.0f;
    float rms_vpp_adc_bot = sqrtf(adc_var_bot) * volts_per_count_bot_adc * rms_to_vpp;
    control_vpp_adc_bot = fminf(measured_vpp_adc_bot, rms_vpp_adc_bot * spike_limit_factor);

    // Report input-referred voltages (before PGA gain).
    measured_vpp_top = measured_vpp_adc_top / gain_top;
    measured_vpp_bot = measured_vpp_adc_bot / gain_bot;

    compute_fft_magnitudes(samples_top, adc_mean_top, mag_to_vpeak_top_adc, magnitudes_top);
    compute_fft_magnitudes(samples_bot, adc_mean_bot, mag_to_vpeak_bot_adc, magnitudes_bot);
}

static void send_fft_data(void)
{
    // Skip DC bin; DC offset is not useful for signal level display.
    float max_mag_top = find_max_magnitude(magnitudes_top, NUM_BINS);
    float max_mag_bot = find_max_magnitude(magnitudes_bot, NUM_BINS);

    // ADC full-scale voltage (±V) is fixed at 5.12 V for both channels.
    float fsr_v_top = ads8689_get_fsr_voltage(ads8689_get_fsr_top());
    float fsr_v_bot = ads8689_get_fsr_voltage(ads8689_get_fsr_bot());
    float gain_top = pga854_get_gain_value(pga854_get_gain_top());
    float gain_bot = pga854_get_gain_value(pga854_get_gain_bot());

    // Read leak sensor status
    bool leak_detected = gpio_get_level(PIN_NUM_INPUT) != 0;

    // Send bottom and top antenna FFT data in separate UDP streams.
    network_send_fft_bot(magnitudes_bot, NUM_BINS, max_mag_bot, measured_vpp_bot,
                         fsr_v_bot, gain_bot, leak_detected);
    network_send_fft_top(magnitudes_top, NUM_BINS, max_mag_top, measured_vpp_top,
                         fsr_v_top, gain_top, leak_detected);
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
            pga854_auto_range_top(control_vpp_adc_top);
            pga854_auto_range_bot(control_vpp_adc_bot);

            // Reset for next capture
            ads8689_reset_pool();

            // Re-sync timing after processing pause
            next_tick = gptimer_now_ticks() + period_ticks;
        }
    }
}

// =============================================================================
// LED Status Task (runs on core 0, does not affect SPI timing on core 1)
// =============================================================================
static void led_task(void *arg)
{
    // LED3 = power indicator, already ON from app_main
    bool eth_blink = false;
    bool hb_state = false;
    TickType_t last_eth_blink = xTaskGetTickCount();
    uint32_t prev_hb_tick = 0;

    while (true) {
        TickType_t now = xTaskGetTickCount();

        // LED4: Ethernet status — fast blink (100ms) when connected, OFF when disconnected
        if (network_is_connected()) {
            if ((now - last_eth_blink) >= pdMS_TO_TICKS(100)) {
                eth_blink = !eth_blink;
                gpio_set_level(PIN_NUM_LED4, eth_blink);
                last_eth_blink = now;
            }
        } else {
            gpio_set_level(PIN_NUM_LED4, 0);
            eth_blink = false;
            last_eth_blink = now;
        }

        // LED5: Heartbeat from GUI — toggle on each received heartbeat,
        // turn off if no heartbeat for 2 seconds.
        uint32_t hb_tick = network_get_last_heartbeat_tick();
        if (hb_tick != prev_hb_tick) {
            hb_state = !hb_state;
            gpio_set_level(PIN_NUM_LED5, hb_state);
            prev_hb_tick = hb_tick;
        } else if (hb_tick == 0 || (now - (TickType_t)hb_tick) > pdMS_TO_TICKS(2000)) {
            gpio_set_level(PIN_NUM_LED5, 0);
            hb_state = false;
        }

        // LED6: Leak sensor — mirror input pin
        gpio_set_level(PIN_NUM_LED6, gpio_get_level(PIN_NUM_INPUT));

        vTaskDelay(pdMS_TO_TICKS(50));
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
                        (1ULL << PIN_NUM_LED5) | (1ULL << PIN_NUM_LED6),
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
    // Enable LDO VO4 in bypass mode (3300 mV = pass-through of VDD_LDO).
    // This powers VDD_IO_5 (pin 85), which is the IO voltage domain for
    // GPIO 46-48 (PGA-T ADD0/1/2). Without this the domain is unpowered
    // and those pads only weakly drive to ~1.5 V.
    static esp_ldo_channel_handle_t s_ldo_vo4;
    esp_ldo_channel_config_t ldo_cfg = {
        .chan_id    = 4,
        .voltage_mv = 3300,
    };
    ESP_ERROR_CHECK(esp_ldo_acquire_channel(&ldo_cfg, &s_ldo_vo4));

    // Initialize NVS (required for persisting target IP)
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_err);

    // Initialize GPIO and set LED3 as power indicator
    gpio_init();
    set_all_leds(0);
    gpio_set_level(PIN_NUM_LED3, 1);   // LED3: power ON

    // Initialize PGA gain control.
    pga854_init();

    // Initialize network (blocks until connected)
    network_init();
    network_udp_init();
    network_start_http_server();
    network_start_heartbeat_listener();

    // Start LED status task on core 0 (low priority, no impact on SPI timing)
    xTaskCreatePinnedToCore(led_task, "led_task", 2048, NULL, 1, NULL, 0);

    // Initialize ADC (fixed full-swing at +/-5.12 V)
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
