#include "encoder.h"
#include "driver/pulse_cnt.h"
#include "driver/gpio.h"
#include "esp_err.h"

// Pinos dos Encoders (evitar conflito com ADC1: GPIO0 a GPIO6)
#define ENC_R_GPIO_A   GPIO_NUM_10
#define ENC_R_GPIO_B   GPIO_NUM_11
#define ENC_L_GPIO_A   GPIO_NUM_12
#define ENC_L_GPIO_B   GPIO_NUM_13

#define HIGH_LIMIT     30000
#define LOW_LIMIT     -30000

static pcnt_unit_handle_t enc_unit_r = NULL;
static pcnt_unit_handle_t enc_unit_l = NULL;

static void init_single_encoder(pcnt_unit_handle_t *unit, gpio_num_t gpio_a, gpio_num_t gpio_b) {
    pcnt_unit_config_t unit_config = {
        .high_limit = HIGH_LIMIT,
        .low_limit = LOW_LIMIT,
        .flags.accum_count = true,
    };
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, unit));

    pcnt_chan_config_t chan_config = {
        .edge_gpio_num = gpio_a,
        .level_gpio_num = gpio_b,
    };
    pcnt_channel_handle_t enc_chan = NULL;
    ESP_ERROR_CHECK(pcnt_new_channel(*unit, &chan_config, &enc_chan));

    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(enc_chan, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(enc_chan, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    ESP_ERROR_CHECK(pcnt_unit_enable(*unit));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(*unit));
    ESP_ERROR_CHECK(pcnt_unit_start(*unit));
}

void encoder_init(void) {
    init_single_encoder(&enc_unit_r, ENC_R_GPIO_A, ENC_R_GPIO_B);
    init_single_encoder(&enc_unit_l, ENC_L_GPIO_A, ENC_L_GPIO_B);
}

int32_t encoder_get_count_right(void) {
    int count = 0;
    pcnt_unit_get_count(enc_unit_r, &count);
    return (int32_t)count;
}

int32_t encoder_get_count_left(void) {
    int count = 0;
    pcnt_unit_get_count(enc_unit_l, &count);
    return (int32_t)count;
}

void encoder_reset_counts(void) {
    pcnt_unit_clear_count(enc_unit_r);
    pcnt_unit_clear_count(enc_unit_l);
}