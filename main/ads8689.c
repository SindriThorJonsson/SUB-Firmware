#include "ads8689.h"
#include <string.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "ADS8689";

// =============================================================================
// Pin Configuration
// =============================================================================
#define PIN_NUM_CS    54
#define PIN_NUM_MISO  18
#define PIN_NUM_MOSI  17
#define PIN_NUM_CLK   16
#define PIN_NUM_RST   14

#define SPI_HOST_ID   SPI2_HOST
#define USE_DMA       0  // CPU-driven is faster for small transfers

// =============================================================================
// FSR Configuration Tables
// =============================================================================
static const float FSR_VOLTAGE[FSR_COUNT] = {
    12.288f,  // FSR_PM_12V288
    10.24f,   // FSR_PM_10V24
    6.144f,   // FSR_PM_6V144
    5.12f,    // FSR_PM_5V12
    2.56f     // FSR_PM_2V56
};

static const char *FSR_NAMES[FSR_COUNT] = {
    "±12.288V", "±10.24V", "±6.144V", "±5.12V", "±2.56V"
};

// Auto-range thresholds
#define FSR_UPSCALE_THRESH   0.90f
#define FSR_DOWNSCALE_THRESH 0.40f
#define FSR_HYSTERESIS_COUNT 3

// =============================================================================
// Voltage Scaling Constants
// =============================================================================
#define ADC_COUNTS       32768.0f
#define FFT_WINDOW_CORR  2.0f
#define FFT_SINGLE_SIDED 2.0f
#define FFT_SCALE        (FFT_SINGLE_SIDED * FFT_WINDOW_CORR / ADS8689_POOL_SIZE)

// =============================================================================
// Module State
// =============================================================================
static spi_device_handle_t spi_handle;
static DMA_ATTR uint16_t top_pool[ADS8689_POOL_SIZE];
static DMA_ATTR uint16_t bot_pool[ADS8689_POOL_SIZE];
static size_t pool_pos = 0;

// Per-ADC FSR state
static ads8689_fsr_t current_fsr_top = FSR_PM_12V288;
static ads8689_fsr_t current_fsr_bot = FSR_PM_12V288;
static float volts_per_count_top = 12.288f / 32768.0f;
static float volts_per_count_bot = 12.288f / 32768.0f;
static float mag_to_vpeak = FFT_SCALE * (12.288f / 32768.0f);

// Per-ADC hysteresis state
static int fsr_switch_counter_top = 0;
static int fsr_switch_counter_bot = 0;
static ads8689_fsr_t fsr_pending_top = FSR_PM_12V288;
static ads8689_fsr_t fsr_pending_bot = FSR_PM_12V288;

// SPI transaction buffers (keep out of stack)
static uint8_t tx_buf[8] = {0};
static uint8_t rx_buf[8];
static spi_transaction_t trans = {
    .length = 8 * 8,
    .rxlength = 8 * 8,
    .tx_buffer = tx_buf,
};

// =============================================================================
// Private Functions
// =============================================================================

static void update_voltage_scaling_top(void)
{
    float fsr_v = FSR_VOLTAGE[current_fsr_top];
    volts_per_count_top = fsr_v / ADC_COUNTS;
    // FFT uses top ADC data, so mag_to_vpeak uses top scaling
    mag_to_vpeak = FFT_SCALE * volts_per_count_top;
}

static void update_voltage_scaling_bot(void)
{
    float fsr_v = FSR_VOLTAGE[current_fsr_bot];
    volts_per_count_bot = fsr_v / ADC_COUNTS;
}

static void spi_bus_init(void)
{
    spi_bus_config_t buscfg = {
        .mosi_io_num = PIN_NUM_MOSI,
        .miso_io_num = PIN_NUM_MISO,
        .sclk_io_num = PIN_NUM_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4096,
    };

    ESP_ERROR_CHECK(spi_bus_initialize(SPI_HOST_ID, &buscfg, USE_DMA ? SPI_DMA_CH_AUTO : SPI_DMA_DISABLED));

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = ADS8689_SPI_CLOCK_HZ,
        .mode = 0,
        .spics_io_num = PIN_NUM_CS,
        .queue_size = 1,
    };

    ESP_ERROR_CHECK(spi_bus_add_device(SPI_HOST_ID, &devcfg, &spi_handle));
}

static void hardware_reset(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << PIN_NUM_RST),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);

    gpio_set_level(PIN_NUM_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(1));
    gpio_set_level(PIN_NUM_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
}

// =============================================================================
// Public API Implementation
// =============================================================================

void ads8689_init(void)
{
    spi_bus_init();
    hardware_reset();
    ads8689_set_fsr(FSR_PM_12V288);  // Sets both ADCs to same initial FSR
    ESP_LOGI(TAG, "Initialized with FSR top=%s, bot=%s",
             FSR_NAMES[current_fsr_top], FSR_NAMES[current_fsr_bot]);
}

bool IRAM_ATTR ads8689_read_sample(void)
{
    trans.rx_buffer = rx_buf;

    esp_err_t ret = spi_device_polling_transmit(spi_handle, &trans);
    if (ret != ESP_OK) {
        return false;
    }

    top_pool[pool_pos] = (uint16_t)(rx_buf[1] | (rx_buf[0] << 8));
    bot_pool[pool_pos] = (uint16_t)(rx_buf[5] | (rx_buf[4] << 8));
    pool_pos++;

    return (pool_pos >= ADS8689_POOL_SIZE);
}

void ads8689_reset_pool(void)
{
    pool_pos = 0;
}

size_t ads8689_get_pool_pos(void)
{
    return pool_pos;
}

const uint16_t* ads8689_get_top_pool(void)
{
    return top_pool;
}

const uint16_t* ads8689_get_bot_pool(void)
{
    return bot_pool;
}

void ads8689_set_fsr(ads8689_fsr_t fsr)
{
    if (fsr >= FSR_COUNT) return;

    uint8_t tx_data[8] = {
        0xD0, 0x14, 0x00, (uint8_t)fsr,  // Top ADC (first in chain)
        0xD0, 0x14, 0x00, (uint8_t)fsr   // Bot ADC (second in chain)
    };
    uint8_t rx_data[8] = {0};

    spi_transaction_t fsr_trans = {
        .length = 64,
        .tx_buffer = tx_data,
        .rx_buffer = rx_data,
    };

    esp_err_t ret = spi_device_polling_transmit(spi_handle, &fsr_trans);
    if (ret == ESP_OK) {
        current_fsr_top = fsr;
        current_fsr_bot = fsr;
        update_voltage_scaling_top();
        update_voltage_scaling_bot();
        ESP_LOGI(TAG, "FSR changed to %s (both ADCs)", FSR_NAMES[fsr]);
    } else {
        ESP_LOGE(TAG, "FSR change failed: %s", esp_err_to_name(ret));
    }
}

void ads8689_set_fsr_top(ads8689_fsr_t fsr)
{
    if (fsr >= FSR_COUNT) return;

    uint8_t tx_data[8] = {
        0xD0, 0x14, 0x00, (uint8_t)fsr,  // Top ADC: set FSR
        0x00, 0x00, 0x00, 0x00           // Bot ADC: NOP
    };
    uint8_t rx_data[8] = {0};

    spi_transaction_t fsr_trans = {
        .length = 64,
        .tx_buffer = tx_data,
        .rx_buffer = rx_data,
    };

    esp_err_t ret = spi_device_polling_transmit(spi_handle, &fsr_trans);
    if (ret == ESP_OK) {
        current_fsr_top = fsr;
        update_voltage_scaling_top();
        ESP_LOGI(TAG, "Top ADC FSR changed to %s", FSR_NAMES[fsr]);
    } else {
        ESP_LOGE(TAG, "Top ADC FSR change failed: %s", esp_err_to_name(ret));
    }
}

void ads8689_set_fsr_bot(ads8689_fsr_t fsr)
{
    if (fsr >= FSR_COUNT) return;

    uint8_t tx_data[8] = {
        0x00, 0x00, 0x00, 0x00,          // Top ADC: NOP
        0xD0, 0x14, 0x00, (uint8_t)fsr   // Bot ADC: set FSR
    };
    uint8_t rx_data[8] = {0};

    spi_transaction_t fsr_trans = {
        .length = 64,
        .tx_buffer = tx_data,
        .rx_buffer = rx_data,
    };

    esp_err_t ret = spi_device_polling_transmit(spi_handle, &fsr_trans);
    if (ret == ESP_OK) {
        current_fsr_bot = fsr;
        update_voltage_scaling_bot();
        ESP_LOGI(TAG, "Bot ADC FSR changed to %s", FSR_NAMES[fsr]);
    } else {
        ESP_LOGE(TAG, "Bot ADC FSR change failed: %s", esp_err_to_name(ret));
    }
}

ads8689_fsr_t ads8689_get_fsr_top(void)
{
    return current_fsr_top;
}

ads8689_fsr_t ads8689_get_fsr_bot(void)
{
    return current_fsr_bot;
}

float ads8689_get_fsr_voltage(ads8689_fsr_t fsr)
{
    if (fsr >= FSR_COUNT) return 0.0f;
    return FSR_VOLTAGE[fsr];
}

float ads8689_get_volts_per_count_top(void)
{
    return volts_per_count_top;
}

float ads8689_get_volts_per_count_bot(void)
{
    return volts_per_count_bot;
}

float ads8689_get_mag_to_vpeak(void)
{
    return mag_to_vpeak;
}

bool ads8689_auto_range_top(float vpp)
{
    float current_full_scale_vpp = FSR_VOLTAGE[current_fsr_top] * 2.0f;
    float utilization = vpp / current_full_scale_vpp;

    ads8689_fsr_t desired_fsr = current_fsr_top;

    // Check if we need to upscale (signal too large)
    if (utilization > FSR_UPSCALE_THRESH && current_fsr_top > FSR_PM_12V288) {
        desired_fsr = (ads8689_fsr_t)(current_fsr_top - 1);
    }
    // Check if we can downscale (signal small, can increase resolution)
    else if (utilization < FSR_DOWNSCALE_THRESH && current_fsr_top < FSR_PM_2V56) {
        float next_full_scale_vpp = FSR_VOLTAGE[current_fsr_top + 1] * 2.0f;
        if (vpp < next_full_scale_vpp * FSR_UPSCALE_THRESH) {
            desired_fsr = (ads8689_fsr_t)(current_fsr_top + 1);
        }
    }

    // Hysteresis: only switch after N consecutive frames requesting same change
    if (desired_fsr != current_fsr_top) {
        if (desired_fsr == fsr_pending_top) {
            fsr_switch_counter_top++;
            if (fsr_switch_counter_top >= FSR_HYSTERESIS_COUNT) {
                ads8689_set_fsr_top(desired_fsr);
                fsr_switch_counter_top = 0;
                return true;
            }
        } else {
            fsr_pending_top = desired_fsr;
            fsr_switch_counter_top = 1;
        }
    } else {
        fsr_switch_counter_top = 0;
    }

    return false;
}

bool ads8689_auto_range_bot(float vpp)
{
    float current_full_scale_vpp = FSR_VOLTAGE[current_fsr_bot] * 2.0f;
    float utilization = vpp / current_full_scale_vpp;

    ads8689_fsr_t desired_fsr = current_fsr_bot;

    // Check if we need to upscale (signal too large)
    if (utilization > FSR_UPSCALE_THRESH && current_fsr_bot > FSR_PM_12V288) {
        desired_fsr = (ads8689_fsr_t)(current_fsr_bot - 1);
    }
    // Check if we can downscale (signal small, can increase resolution)
    else if (utilization < FSR_DOWNSCALE_THRESH && current_fsr_bot < FSR_PM_2V56) {
        float next_full_scale_vpp = FSR_VOLTAGE[current_fsr_bot + 1] * 2.0f;
        if (vpp < next_full_scale_vpp * FSR_UPSCALE_THRESH) {
            desired_fsr = (ads8689_fsr_t)(current_fsr_bot + 1);
        }
    }

    // Hysteresis: only switch after N consecutive frames requesting same change
    if (desired_fsr != current_fsr_bot) {
        if (desired_fsr == fsr_pending_bot) {
            fsr_switch_counter_bot++;
            if (fsr_switch_counter_bot >= FSR_HYSTERESIS_COUNT) {
                ads8689_set_fsr_bot(desired_fsr);
                fsr_switch_counter_bot = 0;
                return true;
            }
        } else {
            fsr_pending_bot = desired_fsr;
            fsr_switch_counter_bot = 1;
        }
    } else {
        fsr_switch_counter_bot = 0;
    }

    return false;
}
