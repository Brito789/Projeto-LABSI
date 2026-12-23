#include "robot_logic.h"
#include "motor_control.h"
#include "encoder.h"
#include "QTR-8A.h"
#include "vl53l0x.h"
#include "tcs34725.h"
#include "driver/i2c_master.h"
#include "stdbool.h"
#include <stdint.h>
#include "driver/gpio.h"
#include <esp_err.h>
#include "esp_log.h"
#include <esp_timer.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TAG "ROBOT_LOGIC"

// Pinos I2C partilhados (VL53L0X + TCS34725)
#define I2C_SCL_PIN         GPIO_NUM_6
#define I2C_SDA_PIN         GPIO_NUM_7

// Pino do botão de arranque (liga o pino a 3.3V quando pressionado)
#define START_BUTTON_PIN    GPIO_NUM_18

// Debounce mínimo entre pressões do botão (200 ms)
#define BUTTON_DEBOUNCE_US  200000LL

// Velocidades base seguras (dentro do limite máximo de 667)
#define BASE_SPEED_LINE     260
#define BASE_SPEED_WALL     400

static robot_state_t current_state = STATE_LINE_FOLLOWING;
static bool motors_stopped = false;
static bool last_btn_state = false;
static int64_t last_btn_press_us = 0;

static void init_i2c_e_sensores(void) {
    i2c_master_bus_config_t bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .scl_io_num = I2C_SCL_PIN,
        .sda_io_num = I2C_SDA_PIN,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus_handle;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus_handle));

    // Ordem obrigatória: primeiro VL53L0X mudam de endereço (0x30 e 0x31), depois liga-se o TCS34725 (0x29)
    vl53_init_ambos(bus_handle);
    tcs34725_init(bus_handle);
}

static void init_start_button(void) {
    gpio_config_t btn_conf = {
        .pin_bit_mask = (1ULL << START_BUTTON_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE, // Mantém em 0 quando solto
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&btn_conf));
}

static void wait_for_start_button(void) {
    set_motor_speeds(0, 0);
    ESP_LOGI(TAG, "A aguardar que carregues no botao (GPIO %d -> 3.3V) para iniciar...", START_BUTTON_PIN);

    while (1) {
        if (gpio_get_level(START_BUTTON_PIN) == 1) {
            vTaskDelay(pdMS_TO_TICKS(50));
            if (gpio_get_level(START_BUTTON_PIN) == 1) {
                while (gpio_get_level(START_BUTTON_PIN) == 1) {
                    vTaskDelay(pdMS_TO_TICKS(20));
                }
                vTaskDelay(pdMS_TO_TICKS(200));
                break;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    ESP_LOGI(TAG, "Botao pressionado! A iniciar percurso...");
}

static bool button_pressed_event(void) {
    bool raw = (gpio_get_level(START_BUTTON_PIN) == 1);
    int64_t now = esp_timer_get_time();
    bool triggered = false;

    if (raw && !last_btn_state && (now - last_btn_press_us) > BUTTON_DEBOUNCE_US) {
        triggered = true;
        last_btn_press_us = now;
    }

    last_btn_state = raw;
    return triggered;
}

void robot_logic_init(void) {
    current_state = STATE_LINE_FOLLOWING;
    set_motor_speeds(0, 0);

    init_i2c_e_sensores();
    init_start_button();
    wait_for_start_button();

    pid_reset();
    vl53_pid_reset();
    encoder_reset_counts();

    motors_stopped = false;
    last_btn_state = (gpio_get_level(START_BUTTON_PIN) == 1);
    last_btn_press_us = esp_timer_get_time();

    ESP_LOGI(TAG, "FSM iniciada em STATE_LINE_FOLLOWING");
}

void robot_logic_step(void) {
    if(button_pressed_event()) {
        motors_stopped = !motors_stopped;
        if(motors_stopped) {
            set_motor_speeds(0, 0);
            ESP_LOGI(TAG, "Motores parados (botao pressionado)");
        } else {
            pid_reset();
            encoder_reset_counts();
            ESP_LOGI(TAG, "Motores reactivados (botao pressionado)");
        }
    }

    if(motors_stopped) {
        set_motor_speeds(0, 0);
        vTaskDelay(pdMS_TO_TICKS(20));
        return;
    }

    switch (current_state) {
        case STATE_LINE_FOLLOWING: {
            //Verifica se passou na marca vermelha de transição para a 2.ª volta
            if (tcs34725_detetar_vermelho()) {
                current_state = STATE_WALL_FOLLOWING;
                vl53_pid_reset();
                ESP_LOGI(TAG, "VERMELHO DETETADO! A transitar para STATE_WALL_FOLLOWING");
                break;
            }

            float pos = read_line_position();
            float correction = compute_pid_correction(0.0f, pos);

            /*static int debug_tick = 0;
            if (++debug_tick >= 20) {
                debug_tick = 0;
                qtr_debug_print(pos, correction);
            }*/

            int speed_l = BASE_SPEED_LINE - (int)correction;
            int speed_r = BASE_SPEED_LINE + (int)correction;

            set_motor_speeds(speed_r, speed_l);
            break;
        }

        case STATE_WALL_FOLLOWING: {
            float error = vl53_read_wall_error();    
            float correction = vl53_compute_pid_correction(error);

            int speed_l = BASE_SPEED_WALL - (int)correction;
            int speed_r = BASE_SPEED_WALL + (int)correction;

            set_motor_speeds(speed_r, speed_l);
            set_motor_speeds(0, 0);
            break;
        }
    }
}