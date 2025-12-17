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

// Ethernet and UDP
#include "esp_eth.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "lwip/sockets.h"
#include "freertos/event_groups.h"

#define PIN_NUM_CS_T  54
#define PIN_NUM_CS_B  19
#define PIN_NUM_MISO  18
#define PIN_NUM_MOSI  17
#define PIN_NUM_CLK   16
#define PIN_NUM_RST_T 14

#define PIN_NUM_LED3 20
#define PIN_NUM_LED4 21
#define PIN_NUM_LED5 22
#define PIN_NUM_LED6 26

#define PIN_NUM_LED7 27
#define PIN_NUM_LED8 32
#define PIN_NUM_LED9 33

#define SPI_HOST     SPI2_HOST  // use VSPI to keep HSPI free and avoid Wi-Fi sharing

#define POOL_SIZE    4096
#define PERIOD_US    20
#define PAUSE_US     500000
#define TIMER_RES_HZ 20000000  // 20 MHz (XTAL/2) -> 50 ns ticks; divider must be >= 2 on ESP32-P4
#define USE_DMA      0         // set to 1 to test DMA; 0 keeps CPU-driven (faster for tiny xfers)


static const char *TAG = "SPI_DMA";

#define SAMPLE_RATE   50000.0f
#define FREQ_RES      (SAMPLE_RATE / POOL_SIZE)  // ~12.2 Hz per bin
#define MAX_FREQ_HZ   8500
#define NUM_BINS      ((int)(MAX_FREQ_HZ / FREQ_RES))  // bins for 0-8.5kHz

// =============================================================================
// ADS8689 FSR (Full Scale Range) Configuration
// Register 0x14, VREF = 4.096V
// =============================================================================
typedef enum {
    FSR_PM_12V288 = 0x00,  // ±3.0 × VREF = ±12.288V
    FSR_PM_10V24  = 0x01,  // ±2.5 × VREF = ±10.24V
    FSR_PM_6V144  = 0x02,  // ±1.5 × VREF = ±6.144V
    FSR_PM_5V12   = 0x03,  // ±1.25 × VREF = ±5.12V
    FSR_PM_2V56   = 0x04,  // ±0.625 × VREF = ±2.56V
    FSR_COUNT     = 5
} ads8689_fsr_t;

// FSR voltage lookup table (± voltage for each range)
static const float FSR_VOLTAGE[FSR_COUNT] = {
    12.288f,  // FSR_PM_12V288
    10.24f,   // FSR_PM_10V24
    6.144f,   // FSR_PM_6V144
    5.12f,    // FSR_PM_5V12
    2.56f     // FSR_PM_2V56
};

// FSR names for logging
static const char *FSR_NAMES[FSR_COUNT] = {
    "±12.288V", "±10.24V", "±6.144V", "±5.12V", "±2.56V"
};

// Current FSR setting
static ads8689_fsr_t current_fsr = FSR_PM_12V288;

// Auto-range thresholds (percentage of full scale Vpp)
#define FSR_UPSCALE_THRESH   0.90f   // Switch to larger range if Vpp > 90%
#define FSR_DOWNSCALE_THRESH 0.40f   // Switch to smaller range if Vpp < 40%
#define FSR_HYSTERESIS_COUNT 3       // Require N consecutive frames before switching

static int fsr_switch_counter = 0;
static ads8689_fsr_t fsr_pending = FSR_PM_12V288;

// Voltage scaling (dynamic, depends on current FSR)
#define ADC_COUNTS        32768.0f
#define FFT_WINDOW_CORR   2.0f
#define FFT_SINGLE_SIDED  2.0f
#define FFT_SCALE         (FFT_SINGLE_SIDED * FFT_WINDOW_CORR / POOL_SIZE)

static float volts_per_count = 12.288f / 32768.0f;
static float mag_to_vpeak = FFT_SCALE * (12.288f / 32768.0f);

// UDP configuration
#define UDP_TARGET_IP   "192.168.1.100"
#define UDP_TARGET_PORT 5005
#define UDP_PACKET_SIZE (4 + 4 + 4 + 4 + NUM_BINS * 2)  // sync + max_mag + vpp + fsr_voltage + magnitudes

// Ethernet event bits
#define ETH_CONNECTED_BIT BIT0
static EventGroupHandle_t eth_event_group;

static spi_device_handle_t spi;
static DMA_ATTR uint16_t top_pool[POOL_SIZE];
static DMA_ATTR uint16_t bot_pool[POOL_SIZE];
static float fft_input[POOL_SIZE * 2];
static float window[POOL_SIZE];
static float magnitudes[POOL_SIZE / 2];
static float measured_vpp = 0.0f;  // Peak-to-peak voltage from ADC samples

// UDP socket and packet buffer
static int udp_sock = -1;
static struct sockaddr_in dest_addr;
static uint8_t udp_packet[UDP_PACKET_SIZE];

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

// Ethernet event handler
static void eth_event_handler(void *arg, esp_event_base_t event_base,
                              int32_t event_id, void *event_data)
{
    if (event_base == ETH_EVENT) {
        if (event_id == ETHERNET_EVENT_CONNECTED) {
            ESP_LOGI(TAG, "Ethernet connected");
        } else if (event_id == ETHERNET_EVENT_DISCONNECTED) {
            ESP_LOGI(TAG, "Ethernet disconnected");
            xEventGroupClearBits(eth_event_group, ETH_CONNECTED_BIT);
        }
    } else if (event_base == IP_EVENT) {
        if (event_id == IP_EVENT_ETH_GOT_IP) {
            ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
            ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
            xEventGroupSetBits(eth_event_group, ETH_CONNECTED_BIT);
        }
    }
}

static void ethernet_init(void)
{
    eth_event_group = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    esp_netif_config_t netif_cfg = ESP_NETIF_DEFAULT_ETH();
    esp_netif_t *eth_netif = esp_netif_new(&netif_cfg);

    eth_mac_config_t mac_config = ETH_MAC_DEFAULT_CONFIG();
    eth_phy_config_t phy_config = ETH_PHY_DEFAULT_CONFIG();

    // ESP32-P4 internal Ethernet MAC
    eth_esp32_emac_config_t esp32_emac_config = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&esp32_emac_config, &mac_config);

    // Use IP101 PHY (common on ESP32-P4 boards) - adjust if your board uses a different PHY
    esp_eth_phy_t *phy = esp_eth_phy_new_ip101(&phy_config);

    esp_eth_config_t eth_config = ETH_DEFAULT_CONFIG(mac, phy);
    esp_eth_handle_t eth_handle = NULL;
    ESP_ERROR_CHECK(esp_eth_driver_install(&eth_config, &eth_handle));
    ESP_ERROR_CHECK(esp_netif_attach(eth_netif, esp_eth_new_netif_glue(eth_handle)));

    ESP_ERROR_CHECK(esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, &eth_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, &eth_event_handler, NULL));

    ESP_ERROR_CHECK(esp_eth_start(eth_handle));

    ESP_LOGE(TAG, "Waiting for Ethernet connection...");
    xEventGroupWaitBits(eth_event_group, ETH_CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);
}

static void udp_init(void)
{
    dest_addr.sin_addr.s_addr = inet_addr(UDP_TARGET_IP);
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(UDP_TARGET_PORT);

    udp_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (udp_sock < 0) {
        ESP_LOGE(TAG, "Failed to create UDP socket");
        return;
    }
    ESP_LOGI(TAG, "UDP socket created, target %s:%d", UDP_TARGET_IP, UDP_TARGET_PORT);
}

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

// =============================================================================
// ADS8689 FSR Control Functions
// =============================================================================

// Update voltage scaling factors when FSR changes
static void update_voltage_scaling(void)
{
    float fsr_v = FSR_VOLTAGE[current_fsr];
    volts_per_count = fsr_v / ADC_COUNTS;
    mag_to_vpeak = FFT_SCALE * volts_per_count;
}

// Set FSR on both daisy-chained ADS8689 devices
// Command format: 0xD0 (write) | 0x14 (range reg) | 0x00 | range_code
static void ads8689_set_fsr(ads8689_fsr_t fsr)
{
    if (fsr >= FSR_COUNT) return;

    uint8_t tx_data[8] = {
        0xD0, 0x14, 0x00, (uint8_t)fsr,  // First ADC
        0xD0, 0x14, 0x00, (uint8_t)fsr   // Second ADC (daisy-chained)
    };
    uint8_t rx_data[8] = {0};

    spi_transaction_t fsr_trans = {
        .length = 64,
        .tx_buffer = tx_data,
        .rx_buffer = rx_data,
    };

    esp_err_t ret = spi_device_polling_transmit(spi, &fsr_trans);
    if (ret == ESP_OK) {
        current_fsr = fsr;
        update_voltage_scaling();
        ESP_LOGI(TAG, "FSR changed to %s", FSR_NAMES[fsr]);
    } else {
        ESP_LOGE(TAG, "FSR change failed: %s", esp_err_to_name(ret));
    }
}

// Auto-range based on measured Vpp
// Returns true if FSR was changed
static bool auto_range_fsr(float vpp)
{
    float current_full_scale_vpp = FSR_VOLTAGE[current_fsr] * 2.0f;  // ± to peak-to-peak
    float utilization = vpp / current_full_scale_vpp;

    ads8689_fsr_t desired_fsr = current_fsr;

    // Check if we need to upscale (signal too large)
    if (utilization > FSR_UPSCALE_THRESH && current_fsr > FSR_PM_12V288) {
        desired_fsr = (ads8689_fsr_t)(current_fsr - 1);  // Move to larger range
    }
    // Check if we can downscale (signal small, can increase resolution)
    else if (utilization < FSR_DOWNSCALE_THRESH && current_fsr < FSR_PM_2V56) {
        // Check if signal will fit in next smaller range
        float next_full_scale_vpp = FSR_VOLTAGE[current_fsr + 1] * 2.0f;
        if (vpp < next_full_scale_vpp * FSR_UPSCALE_THRESH) {
            desired_fsr = (ads8689_fsr_t)(current_fsr + 1);  // Move to smaller range
        }
    }

    // Hysteresis: only switch after N consecutive frames requesting same change
    if (desired_fsr != current_fsr) {
        if (desired_fsr == fsr_pending) {
            fsr_switch_counter++;
            if (fsr_switch_counter >= FSR_HYSTERESIS_COUNT) {
                ads8689_set_fsr(desired_fsr);
                fsr_switch_counter = 0;
                return true;
            }
        } else {
            fsr_pending = desired_fsr;
            fsr_switch_counter = 1;
        }
    } else {
        fsr_switch_counter = 0;
    }

    return false;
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

static void process_fft(void)
{
    gpio_set_level(PIN_NUM_LED5, 1);

    // Find min/max ADC values for Vpp calculation
    int16_t adc_min = 32767;
    int16_t adc_max = -32768;

    // Apply window and convert to float (still in ADC counts for FFT)
    for (int i = 0; i < POOL_SIZE; i++) {
        int16_t sample = (int16_t)(top_pool[i] ^ 0x8000);  // Convert to signed
        if (sample < adc_min) adc_min = sample;
        if (sample > adc_max) adc_max = sample;
        fft_input[i * 2] = (float)sample * window[i];
        fft_input[i * 2 + 1] = 0.0f;
    }

    // Calculate peak-to-peak voltage (using dynamic scaling)
    measured_vpp = (float)(adc_max - adc_min) * volts_per_count;

    // Auto-range FSR based on signal level
    auto_range_fsr(measured_vpp);

    // Run FFT in-place
    dsps_fft2r_fc32(fft_input, POOL_SIZE);
    dsps_bit_rev_fc32(fft_input, POOL_SIZE);

    // Calculate magnitudes in peak volts (Vpk)
    // mag_to_vpeak accounts for: single-sided spectrum, Hann window, and V/count scaling
    for (int i = 0; i < POOL_SIZE / 2; i++) {
        float real = fft_input[i * 2];
        float imag = fft_input[i * 2 + 1];
        magnitudes[i] = sqrtf(real * real + imag * imag) * mag_to_vpeak;
    }
    gpio_set_level(PIN_NUM_LED5, 0);
}

// Send FFT magnitude data via UDP as binary
// Format: [sync: 4B] [max_mag: 4B float] [vpp: 4B float] [fsr_v: 4B float] [magnitudes: NUM_BINS x 2B uint16]
static void send_fft_udp(void)
{
    gpio_set_level(PIN_NUM_LED4, 1);
    if (udp_sock < 0) {
        return;  // Socket not ready
    }

    // Find max magnitude for scaling
    float max_mag = 0.0f;
    for (int i = 0; i < NUM_BINS; i++) {
        if (magnitudes[i] > max_mag) {
            max_mag = magnitudes[i];
        }
    }

    // Calculate scale factor (avoid division by zero)
    float scale = (max_mag > 0.0f) ? (65535.0f / max_mag) : 1.0f;

    // Build UDP packet
    uint8_t *ptr = udp_packet;

    // Sync marker (4 bytes of 0xFF)
    ptr[0] = 0xFF;
    ptr[1] = 0xFF;
    ptr[2] = 0xFF;
    ptr[3] = 0xFF;
    ptr += 4;

    // Max magnitude (float, little-endian)
    memcpy(ptr, &max_mag, sizeof(float));
    ptr += sizeof(float);

    // Peak-to-peak voltage (float, little-endian)
    memcpy(ptr, &measured_vpp, sizeof(float));
    ptr += sizeof(float);

    // Current FSR voltage (float, little-endian) - ± voltage of current range
    float fsr_v = FSR_VOLTAGE[current_fsr];
    memcpy(ptr, &fsr_v, sizeof(float));
    ptr += sizeof(float);

    // Scaled magnitudes (uint16, little-endian)
    for (int i = 0; i < NUM_BINS; i++) {
        uint16_t val = (uint16_t)(magnitudes[i] * scale);
        ptr[0] = val & 0xFF;         // Low byte
        ptr[1] = (val >> 8) & 0xFF;  // High byte
        ptr += 2;
    }

    // Send UDP packet
    int err = sendto(udp_sock, udp_packet, UDP_PACKET_SIZE, 0,
                     (struct sockaddr *)&dest_addr, sizeof(dest_addr));
    if (err < 0) {
        ESP_LOGE(TAG, "UDP send failed: errno %d", errno);
    }
    gpio_set_level(PIN_NUM_LED4, 0);
}

// Spinlock for critical timing section
static portMUX_TYPE timing_mux = portMUX_INITIALIZER_UNLOCKED;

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
        bool paused = spi_read_dma();
        next_tick += period_ticks;

        portEXIT_CRITICAL(&timing_mux);

        if (paused) {
            ESP_ERROR_CHECK(gptimer_stop(gptimer));
            ESP_ERROR_CHECK(gptimer_set_raw_count(gptimer, 0));
            process_fft();
            send_fft_udp();
            if (gpio_get_level(23) == 1) {
                gpio_set_level(PIN_NUM_LED6, 1);
            } else {
                gpio_set_level(PIN_NUM_LED6, 0);
            }
            // Reset for next capture
            pool_pos = 0;
            ESP_ERROR_CHECK(gptimer_set_raw_count(gptimer, 0));
            ESP_ERROR_CHECK(gptimer_start(gptimer));
            // Re-anchor the next tick to the freshly reset timer so the schedule does not drift
            next_tick = gptimer_now_ticks() + period_ticks;
        }
    }
}


void initPins(void)
{
    esp_err_t ret;
    /* LEDS */
    gpio_config_t led_conf = {0};
    led_conf.pin_bit_mask = (1ULL << PIN_NUM_LED3 | 1ULL << PIN_NUM_LED4 | 1ULL << PIN_NUM_LED5 | 1ULL << PIN_NUM_LED6 | 1ULL << PIN_NUM_LED7 | 1ULL << PIN_NUM_LED8 | 1ULL << PIN_NUM_LED9);
    led_conf.mode = GPIO_MODE_OUTPUT;
    led_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    led_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    led_conf.intr_type = GPIO_INTR_DISABLE;
    ret = gpio_config(&led_conf);

    /* INPUTS */
    gpio_config_t input_conf = {0};
    input_conf.pin_bit_mask = (1ULL << 23);
    input_conf.mode = GPIO_MODE_INPUT;
    input_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    input_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    input_conf.intr_type = GPIO_INTR_DISABLE;
    ret = gpio_config(&input_conf);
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

    // Reset the ADS8689 devices
    gpio_set_level(PIN_NUM_RST_T, 0);
    vTaskDelay(pdMS_TO_TICKS(1));
    gpio_set_level(PIN_NUM_RST_T, 1);
    vTaskDelay(pdMS_TO_TICKS(10));

    // Set initial FSR (start with largest range for safety)
    ads8689_set_fsr(FSR_PM_12V288);
    ESP_LOGI(TAG, "ADS8689 initialized with FSR %s", FSR_NAMES[current_fsr]);
}


void app_main(void)
{
    initPins();
    gpio_set_level(PIN_NUM_LED3, 1);
    gpio_set_level(PIN_NUM_LED4, 1);
    gpio_set_level(PIN_NUM_LED5, 1);
    gpio_set_level(PIN_NUM_LED6, 1);
    gpio_set_level(PIN_NUM_LED7, 1);
    gpio_set_level(PIN_NUM_LED8, 1);
    gpio_set_level(PIN_NUM_LED9, 1);


    // Initialize Ethernet and UDP first
    ethernet_init();
    gpio_set_level(PIN_NUM_LED3, 0);
    udp_init();

    gpio_set_level(PIN_NUM_LED4, 0);
    gpio_set_level(PIN_NUM_LED5, 0);
    gpio_set_level(PIN_NUM_LED6, 0);
    gpio_set_level(PIN_NUM_LED7, 0);
    gpio_set_level(PIN_NUM_LED8, 0);
    gpio_set_level(PIN_NUM_LED9, 0);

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
}
