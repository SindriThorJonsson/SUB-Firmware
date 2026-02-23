#include "pga854.h"

#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"

static const char *TAG = "PGA854";

// Placeholder GPIOs for PGA854 gain-address pins.
// Replace these with the final board pinout.
#define PIN_NUM_PGA_BOT_ADD2 27
#define PIN_NUM_PGA_BOT_ADD1 32
#define PIN_NUM_PGA_BOT_ADD0 33
#define PIN_NUM_PGA_TOP_ADD2 46
#define PIN_NUM_PGA_TOP_ADD1 47
#define PIN_NUM_PGA_TOP_ADD0 48

// ADS full-swing is fixed to +/-5.12 V.
#define ADS_FIXED_FULL_SWING_V   5.12f
#define PGA_OUTPUT_LIMIT_ABS_V   5.0f
#define PGA_OUTPUT_LIMIT_VPP     (PGA_OUTPUT_LIMIT_ABS_V * 2.0f)
// Target close to full-scale without riding the rails.
#define PGA_UPSCALE_TARGET_VPP   9.6f
// If we get too close to +/-5V, back off immediately.
#define PGA_OVERLOAD_VPP         9.95f
#define PGA_OVERLOAD_TARGET_VPP  9.0f
#define PGA_HYSTERESIS_COUNT     3
// Set to 1 only if board wiring inverts ADD logic.
#define PGA_TOP_ADD_PINS_ACTIVE_LOW  0
#define PGA_BOT_ADD_PINS_ACTIVE_LOW  0

static const float PGA_GAIN_VALUES[PGA854_GAIN_COUNT] = {
    0.5f, 1.0f, 2.0f, 5.0f, 10.0f, 20.0f, 50.0f, 100.0f
};

static const char *PGA_GAIN_NAMES[PGA854_GAIN_COUNT] = {
    "0.5x", "1x", "2x", "5x", "10x", "20x", "50x", "100x"
};

static const uint8_t PGA_ADD_CODES[PGA854_GAIN_COUNT] = {
    0b000,  // A2:A0=000 -> 0.5x
    0b001,  // A2:A0=001 -> 1x
    0b010,  // A2:A0=010 -> 2x
    0b011,  // A2:A0=011 -> 5x
    0b100,  // A2:A0=100 -> 10x
    0b101,  // A2:A0=101 -> 20x
    0b110,  // A2:A0=110 -> 50x
    0b111   // A2:A0=111 -> 100x
};

typedef struct {
    const char *name;
    int add0_pin;
    int add1_pin;
    int add2_pin;
    bool add_pins_active_low;
    pga854_gain_t current_gain;
    pga854_gain_t pending_gain;
    int switch_counter;
} pga854_channel_t;

static pga854_channel_t top_channel = {
    .name = "top",
    .add0_pin = PIN_NUM_PGA_TOP_ADD0,
    .add1_pin = PIN_NUM_PGA_TOP_ADD1,
    .add2_pin = PIN_NUM_PGA_TOP_ADD2,
    .add_pins_active_low = PGA_TOP_ADD_PINS_ACTIVE_LOW,
    .current_gain = PGA854_GAIN_0P5,
    .pending_gain = PGA854_GAIN_0P5,
    .switch_counter = 0,
};

static pga854_channel_t bot_channel = {
    .name = "bot",
    .add0_pin = PIN_NUM_PGA_BOT_ADD0,
    .add1_pin = PIN_NUM_PGA_BOT_ADD1,
    .add2_pin = PIN_NUM_PGA_BOT_ADD2,
    .add_pins_active_low = PGA_BOT_ADD_PINS_ACTIVE_LOW,
    .current_gain = PGA854_GAIN_0P5,
    .pending_gain = PGA854_GAIN_0P5,
    .switch_counter = 0,
};

static inline uint8_t gain_to_add_code(pga854_gain_t gain)
{
    if (gain >= PGA854_GAIN_COUNT) {
        return PGA_ADD_CODES[PGA854_GAIN_0P5];
    }
    return PGA_ADD_CODES[gain];
}

static inline void set_add_pin_level(int pin, int level)
{
    esp_err_t err = gpio_set_level(pin, level);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_set_level(pin=%d, level=%d) failed: %s",
                 pin, level, esp_err_to_name(err));
    }
}

static inline void write_add_pins_a2a0(const pga854_channel_t *channel, uint8_t add_code_a2a0)
{
    int a2 = (add_code_a2a0 >> 2) & 0x1;
    int a1 = (add_code_a2a0 >> 1) & 0x1;
    int a0 = (add_code_a2a0 >> 0) & 0x1;
    if (channel->add_pins_active_low) {
        set_add_pin_level(channel->add2_pin, !a2);
        set_add_pin_level(channel->add1_pin, !a1);
        set_add_pin_level(channel->add0_pin, !a0);
    } else {
        set_add_pin_level(channel->add2_pin, a2);
        set_add_pin_level(channel->add1_pin, a1);
        set_add_pin_level(channel->add0_pin, a0);
    }
}

static pga854_gain_t select_best_gain(float input_vpp, float target_adc_vpp)
{
    pga854_gain_t best_gain = PGA854_GAIN_0P5;

    for (int gain = 0; gain < PGA854_GAIN_COUNT; gain++) {
        float predicted_adc_vpp = input_vpp * PGA_GAIN_VALUES[gain];
        if (predicted_adc_vpp <= target_adc_vpp) {
            best_gain = (pga854_gain_t)gain;
        } else {
            break;
        }
    }

    return best_gain;
}

static void write_channel_gain(pga854_channel_t *channel, pga854_gain_t gain)
{
    if (gain >= PGA854_GAIN_COUNT) {
        return;
    }

    uint8_t add_code_a2a0 = gain_to_add_code(gain);
    write_add_pins_a2a0(channel, add_code_a2a0);
    int a2_level = gpio_get_level(channel->add2_pin);
    int a1_level = gpio_get_level(channel->add1_pin);
    int a0_level = gpio_get_level(channel->add0_pin);

    if (channel->current_gain != gain) {
        ESP_LOGI(TAG, "%s gain -> %s (A2:A0=%d%d%d, gpio%d=%d gpio%d=%d gpio%d=%d)",
                 channel->name, PGA_GAIN_NAMES[gain],
                 (add_code_a2a0 >> 2) & 0x1,
                 (add_code_a2a0 >> 1) & 0x1,
                 (add_code_a2a0 >> 0) & 0x1,
                 channel->add2_pin, a2_level,
                 channel->add1_pin, a1_level,
                 channel->add0_pin, a0_level);
    }

    channel->current_gain = gain;
    channel->pending_gain = gain;
    channel->switch_counter = 0;
}

static bool auto_range_channel(pga854_channel_t *channel, float adc_vpp)
{
    if (adc_vpp < 0.0f) {
        adc_vpp = 0.0f;
    }

    float current_gain = PGA_GAIN_VALUES[channel->current_gain];
    float input_vpp = adc_vpp / current_gain;
    bool overload = (adc_vpp >= PGA_OVERLOAD_VPP);
    float target_adc_vpp = overload ? PGA_OVERLOAD_TARGET_VPP : PGA_UPSCALE_TARGET_VPP;
    pga854_gain_t desired_gain = select_best_gain(input_vpp, target_adc_vpp);

    // If ADC-side swing reaches the safety ceiling, never allow gain to hold/increase.
    if (adc_vpp >= PGA_OUTPUT_LIMIT_VPP && desired_gain >= channel->current_gain) {
        if (channel->current_gain > PGA854_GAIN_0P5) {
            desired_gain = (pga854_gain_t)(channel->current_gain - 1);
        } else {
            desired_gain = PGA854_GAIN_0P5;
        }
    }

    if (desired_gain == channel->current_gain) {
        channel->pending_gain = channel->current_gain;
        channel->switch_counter = 0;
        return false;
    }

    // Reduce gain immediately when above target; only upscale with hysteresis.
    if (desired_gain < channel->current_gain) {
        write_channel_gain(channel, desired_gain);
        return true;
    }

    if (desired_gain == channel->pending_gain) {
        channel->switch_counter++;
    } else {
        channel->pending_gain = desired_gain;
        channel->switch_counter = 1;
    }

    if (channel->switch_counter >= PGA_HYSTERESIS_COUNT) {
        write_channel_gain(channel, desired_gain);
        return true;
    }

    return false;
}

void pga854_init(void)
{
    uint64_t pin_mask =
        (1ULL << top_channel.add0_pin) |
        (1ULL << top_channel.add1_pin) |
        (1ULL << top_channel.add2_pin) |
        (1ULL << bot_channel.add0_pin) |
        (1ULL << bot_channel.add1_pin) |
        (1ULL << bot_channel.add2_pin);

    gpio_config_t io_conf = {
        .pin_bit_mask = pin_mask,
        .mode = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    write_channel_gain(&top_channel, PGA854_GAIN_0P5);
    write_channel_gain(&bot_channel, PGA854_GAIN_0P5);

    ESP_LOGI(TAG, "Initialized (top[%d,%d,%d] inv=%d, bot[%d,%d,%d] inv=%d)",
             top_channel.add0_pin, top_channel.add1_pin, top_channel.add2_pin, top_channel.add_pins_active_low,
             bot_channel.add0_pin, bot_channel.add1_pin, bot_channel.add2_pin, bot_channel.add_pins_active_low);
}

void pga854_set_gain_top(pga854_gain_t gain)
{
    write_channel_gain(&top_channel, gain);
}

void pga854_set_gain_bot(pga854_gain_t gain)
{
    write_channel_gain(&bot_channel, gain);
}

pga854_gain_t pga854_get_gain_top(void)
{
    return top_channel.current_gain;
}

pga854_gain_t pga854_get_gain_bot(void)
{
    return bot_channel.current_gain;
}

float pga854_get_gain_value(pga854_gain_t gain)
{
    if (gain >= PGA854_GAIN_COUNT) {
        return 1.0f;
    }
    return PGA_GAIN_VALUES[gain];
}

float pga854_get_input_full_scale_top(void)
{
    return ADS_FIXED_FULL_SWING_V / PGA_GAIN_VALUES[top_channel.current_gain];
}

float pga854_get_input_full_scale_bot(void)
{
    return ADS_FIXED_FULL_SWING_V / PGA_GAIN_VALUES[bot_channel.current_gain];
}

bool pga854_auto_range_top(float adc_vpp)
{
    return auto_range_channel(&top_channel, adc_vpp);
}

bool pga854_auto_range_bot(float adc_vpp)
{
    return auto_range_channel(&bot_channel, adc_vpp);
}
