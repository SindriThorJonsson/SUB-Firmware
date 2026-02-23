#ifndef PGA854_H
#define PGA854_H

#include <stdbool.h>

typedef enum {
    PGA854_GAIN_0P5 = 0,
    PGA854_GAIN_1,
    PGA854_GAIN_2,
    PGA854_GAIN_5,
    PGA854_GAIN_10,
    PGA854_GAIN_20,
    PGA854_GAIN_50,
    PGA854_GAIN_100,
    PGA854_GAIN_COUNT
} pga854_gain_t;

/**
 * Initialize PGA854 control GPIOs and set both channels to 0.5x gain.
 */
void pga854_init(void);

/**
 * Set PGA gain for top channel.
 */
void pga854_set_gain_top(pga854_gain_t gain);

/**
 * Set PGA gain for bottom channel.
 */
void pga854_set_gain_bot(pga854_gain_t gain);

/**
 * Get current PGA gain for top channel.
 */
pga854_gain_t pga854_get_gain_top(void);

/**
 * Get current PGA gain for bottom channel.
 */
pga854_gain_t pga854_get_gain_bot(void);

/**
 * Convert PGA gain enum to numeric gain factor.
 */
float pga854_get_gain_value(pga854_gain_t gain);

/**
 * Get input-referred full-scale voltage (±V) for top channel.
 */
float pga854_get_input_full_scale_top(void);

/**
 * Get input-referred full-scale voltage (±V) for bottom channel.
 */
float pga854_get_input_full_scale_bot(void);

/**
 * Auto-range top channel gain based on ADC-side Vpp.
 * @return true if gain changed.
 */
bool pga854_auto_range_top(float adc_vpp);

/**
 * Auto-range bottom channel gain based on ADC-side Vpp.
 * @return true if gain changed.
 */
bool pga854_auto_range_bot(float adc_vpp);

#endif // PGA854_H
