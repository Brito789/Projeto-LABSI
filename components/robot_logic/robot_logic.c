#include "robot_logic.h"
#include "motor_control.h"
#include "encoder.h"
#include "QTR-8A.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TAG "ROBOT_LOGIC"

// Velocidade base segura (dentro do limite máximo de 829)
#define BASE_SPEED_LINE 450

// Pino do botão de arranque (liga o pino a 3.3V quando pressionado)
#define START_BUTTON_PIN GPIO_NUM_18

static robot_state_t current_state = STATE_LINE_FOLLOWING;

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
    //ESP_LOGI(TAG, "A aguardar que carregues no botao (GPIO %d -> 3.3V) para iniciar...", START_BUTTON_PIN);

    while (1) {
        if (gpio_get_level(START_BUTTON_PIN) == 1) {
            // Pequeno debounce para evitar leituras falsas do contacto mecânico
            vTaskDelay(pdMS_TO_TICKS(50));
            if (gpio_get_level(START_BUTTON_PIN) == 1) {
                // Espera largar o botão para o robô não arrancar com o dedo em cima
                while (gpio_get_level(START_BUTTON_PIN) == 1) {
                    vTaskDelay(pdMS_TO_TICKS(20));
                }
                vTaskDelay(pdMS_TO_TICKS(200)); // Pequena pausa antes de arrancar
                break;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    // ESP_LOGI(TAG, "Botao pressionado! A iniciar percurso...");
}

void robot_logic_init(void) {
    current_state = STATE_LINE_FOLLOWING;
    set_motor_speeds(0, 0);

    init_start_button();
    qtr_check_or_calibrate();
    wait_for_start_button();

    pid_reset();
    encoder_reset_counts();
    ESP_LOGI(TAG, "FSM iniciada em STATE_LINE_FOLLOWING");
}

void robot_logic_step(void) {
    switch (current_state) {
        case STATE_LINE_FOLLOWING: {
            float pos = read_line_position();
            float correction = compute_pid_correction(0.0f, pos);

            int speed_l = BASE_SPEED_LINE - (int)correction;
            int speed_r = BASE_SPEED_LINE + (int)correction;

            set_motor_speeds(speed_r, speed_l);

            // TODO: Ler cor no TCS34725 para transitar para STATE_WALL_FOLLOWING
            break;
        }

        case STATE_WALL_FOLLOWING: {
            // TODO: Navegação por paredes com os 2x VL53L0X
            set_motor_speeds(0, 0);
            break;
        }
    }
}