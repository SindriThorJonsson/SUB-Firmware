#ifndef ADS8689_H
#define ADS8689_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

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

// =============================================================================
// Configuration
// =============================================================================
#define ADS8689_POOL_SIZE    4096
#define ADS8689_SPI_CLOCK_HZ (40 * 1000 * 1000)

// =============================================================================
// Public API
// =============================================================================

/**
 * Initialize SPI bus and ADS8689 devices
 */
void ads8689_init(void);

/**
 * Perform a single SPI read from daisy-chained ADCs
 * Stores samples in internal pool buffers
 * @return true if pool is full (capture complete), false otherwise
 */
bool ads8689_read_sample(void);

/**
 * Reset pool position to start new capture
 */
void ads8689_reset_pool(void);

/**
 * Get current pool position
 */
size_t ads8689_get_pool_pos(void);

/**
 * Get pointer to top ADC sample pool (read-only after capture)
 */
const uint16_t* ads8689_get_top_pool(void);

/**
 * Get pointer to bottom ADC sample pool (read-only after capture)
 */
const uint16_t* ads8689_get_bot_pool(void);

/**
 * Set FSR on both daisy-chained ADS8689 devices.
 * Runtime is locked to FSR_PM_5V12; other requests are ignored.
 */
void ads8689_set_fsr(ads8689_fsr_t fsr);

/**
 * Set FSR on top ADC only (first in daisy chain).
 * Runtime is locked to FSR_PM_5V12; other requests are ignored.
 */
void ads8689_set_fsr_top(ads8689_fsr_t fsr);

/**
 * Set FSR on bottom ADC only (second in daisy chain).
 * Runtime is locked to FSR_PM_5V12; other requests are ignored.
 */
void ads8689_set_fsr_bot(ads8689_fsr_t fsr);

/**
 * Get current FSR setting for top ADC
 */
ads8689_fsr_t ads8689_get_fsr_top(void);

/**
 * Get current FSR setting for bottom ADC
 */
ads8689_fsr_t ads8689_get_fsr_bot(void);

/**
 * Get FSR voltage for a given FSR setting (± voltage)
 */
float ads8689_get_fsr_voltage(ads8689_fsr_t fsr);

/**
 * Get current volts per ADC count for top ADC
 */
float ads8689_get_volts_per_count_top(void);

/**
 * Get current volts per ADC count for bottom ADC
 */
float ads8689_get_volts_per_count_bot(void);

/**
 * Get current magnitude to Vpeak scaling factor (uses top ADC FSR)
 */
float ads8689_get_mag_to_vpeak(void);

/**
 * Legacy API retained for compatibility (no-op when ADS FSR is fixed).
 */
bool ads8689_auto_range_top(float vpp);

/**
 * Legacy API retained for compatibility (no-op when ADS FSR is fixed).
 */
bool ads8689_auto_range_bot(float vpp);

#endif // ADS8689_H
