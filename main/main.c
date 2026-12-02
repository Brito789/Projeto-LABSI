#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "motor_control.h"
#include "encoder.h"
#include "QTR-8A.h"
#include "robot_logic.h"

#define TAG "ROBOT_MAIN"

void app_main(void) {
    ESP_LOGI(TAG, "A iniciar firmware do Robo Autonomo Hibrido (ESP32-C6)...");

    // Inicializar periféricos e lógica
    motors_init();
    encoder_init();
    qtr_sensor_init();
    robot_logic_init();

    while (1) {
        // Executar passo da Máquina de Estados (FSM)
        robot_logic_step();

        // Ciclo de controlo a 100 Hz (10 ms)
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}