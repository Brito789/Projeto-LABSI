#include "motor_control.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_err.h"

#define MOTOR_R_PWM   GPIO_NUM_20  
#define MOTOR_R_DIR   GPIO_NUM_21  
#define MOTOR_L_PWM   GPIO_NUM_23  
#define MOTOR_L_DIR   GPIO_NUM_22 

#define LEDC_TIMER     LEDC_TIMER_0
#define LEDC_MODE      LEDC_LOW_SPEED_MODE
#define LEDC_CHANNEL_R LEDC_CHANNEL_0
#define LEDC_CHANNEL_L LEDC_CHANNEL_1
#define LEDC_DUTY_RES  LEDC_TIMER_10_BIT 
#define LEDC_FREQUENCY 20000     

#define MAX_SAFE_DUTY 829 // (6V x 1023) / 7.4V = 829

void motors_init(void) {
    ledc_timer_config_t ledc_timer = {
        .speed_mode       = LEDC_MODE,
        .timer_num        = LEDC_TIMER,
        .duty_resolution  = LEDC_DUTY_RES,
        .freq_hz          = LEDC_FREQUENCY,
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ledc_timer_config(&ledc_timer);

    ledc_channel_config_t ledc_channel_r = {
        .speed_mode     = LEDC_MODE,
        .channel        = LEDC_CHANNEL_R,
        .timer_sel      = LEDC_TIMER,
        .intr_type      = LEDC_INTR_DISABLE,
        .gpio_num       = MOTOR_R_PWM,
        .duty           = 0,
        .hpoint         = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel_r));

    ledc_channel_config_t ledc_channel_l = {
        .speed_mode     = LEDC_MODE,
        .channel        = LEDC_CHANNEL_L,
        .timer_sel      = LEDC_TIMER,
        .intr_type      = LEDC_INTR_DISABLE,
        .gpio_num       = MOTOR_L_PWM,
        .duty           = 0,
        .hpoint         = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel_l));

    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << MOTOR_R_DIR) | (1ULL << MOTOR_L_DIR),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));
}

void set_motor_speeds(int speed_r, int speed_l) {
    // Saturação de segurança para nunca ultrapassar os 6V médios nos motores
    if (speed_r > MAX_SAFE_DUTY)  speed_r = MAX_SAFE_DUTY;
    if (speed_r < -MAX_SAFE_DUTY) speed_r = -MAX_SAFE_DUTY;

    if (speed_l > MAX_SAFE_DUTY)  speed_l = MAX_SAFE_DUTY;
    if (speed_l < -MAX_SAFE_DUTY) speed_l = -MAX_SAFE_DUTY;

    // Motor Direito
    if (speed_r >= 0) {
        gpio_set_level(MOTOR_R_DIR, 1);
        ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_R, speed_r);
    } else {
        gpio_set_level(MOTOR_R_DIR, 0);
        ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_R, -speed_r);
    }
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_R);

    // Motor Esquerdo
    if (speed_l >= 0) {
        gpio_set_level(MOTOR_L_DIR, 1);
        ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_L, speed_l);
    } else {
        gpio_set_level(MOTOR_L_DIR, 0);
        ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_L, -speed_l);
    }
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_L);
}