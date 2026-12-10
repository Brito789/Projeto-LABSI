#include "robot_logic.h"
#include "motor_control.h"
#include "encoder.h"
#include "QTR-8A.h"
#include "vl53l0x.h"
#include "tcs34725.h"

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TAG "ROBOT_LOGIC"

// Pinos I2C partilhados (VL53L0X + TCS34725)
#define I2C_SCL_PIN         GPIO_NUM_6
#define I2C_SDA_PIN         GPIO_NUM_7

// Velocidades base seguras (dentro do limite máximo de 829)
#define BASE_SPEED_LINE     450
#define BASE_SPEED_WALL     500

// Ganhos PID para a 2.ª volta (paredes VL53L0X)
#define KP_WALL             0.8f
#define KI_WALL             0.01f
#define KD_WALL             0.2f

// Pino do botão de arranque (liga o pino a 3.3V quando pressionado)
#define START_BUTTON_PIN    GPIO_NUM_18

static robot_state_t current_state = STATE_LINE_FOLLOWING;
static float last_wall_error = 0.0f;
static float wall_integral = 0.0f;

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

void robot_logic_init(void) {
    current_state = STATE_LINE_FOLLOWING;
    set_motor_speeds(0, 0);

    init_i2c_e_sensores();
    init_start_button();
    qtr_check_or_calibrate();
    wait_for_start_button();

    pid_reset();
    encoder_reset_counts();
    last_wall_error = 0.0f;
    wall_integral = 0.0f;

    ESP_LOGI(TAG, "FSM iniciada em STATE_LINE_FOLLOWING");
}

void robot_logic_step(void) {
    switch (current_state) {
        case STATE_LINE_FOLLOWING: {
            // Verifica se passou na marca vermelha de transição para a 2.ª volta
            if (tcs34725_detetar_vermelho()) {
                current_state = STATE_WALL_FOLLOWING;
                last_wall_error = 0.0f;
                wall_integral = 0.0f;
                ESP_LOGI(TAG, "VERMELHO DETETADO! A transitar para STATE_WALL_FOLLOWING");
                break;
            }

            float pos = read_line_position();
            float correction = compute_pid_correction(0.0f, pos);

            int speed_l = BASE_SPEED_LINE - (int)correction;
            int speed_r = BASE_SPEED_LINE + (int)correction;

            set_motor_speeds(speed_r, speed_l);
            break;
        }

        case STATE_WALL_FOLLOWING: {
            uint16_t dist_esq = vl53_ler_esquerda_mm();
            uint16_t dist_dir = vl53_ler_direita_mm();

            // Erro > 0: mais longe da esquerda (mais perto da direita) -> virar à esquerda
            float error = (float)dist_esq - (float)dist_dir;
            wall_integral += error;

            if (wall_integral > 2000.0f)  wall_integral = 2000.0f;
            if (wall_integral < -2000.0f) wall_integral = -2000.0f;

            float derivative = error - last_wall_error;
            last_wall_error = error;

            int correction = (int)((KP_WALL * error) + (KI_WALL * wall_integral) + (KD_WALL * derivative));

            int speed_l = BASE_SPEED_WALL - correction;
            int speed_r = BASE_SPEED_WALL + correction;

            set_motor_speeds(speed_r, speed_l);
            break;
        }
    }
}