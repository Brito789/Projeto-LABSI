#include "robot_logic.h"
#include "motor_control.h"
#include "encoder.h"
#include "QTR-8A.h"
#include "esp_log.h"

#define TAG "ROBOT_LOGIC"

// Velocidade base segura (dentro do limite máximo de 829)
#define BASE_SPEED_LINE 450

static robot_state_t current_state = STATE_LINE_FOLLOWING;

void robot_logic_init(void) {
    current_state = STATE_LINE_FOLLOWING;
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