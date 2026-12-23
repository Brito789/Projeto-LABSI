#include "QTR-8A.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"
#include "esp_log.h"
#include <stdio.h>

#define TAG "QTR_8A"
#define NUM_SENSORS 6


// Ordem física: índice 0 = mais à esquerda, índice 5 = mais à direita
static adc_channel_t qtr_channels[NUM_SENSORS] = {
    ADC_CHANNEL_5, // LED7 / Sen6 -> GPIO5 (esquerda)
    ADC_CHANNEL_4, // LED6 / Sen5 -> GPIO4
    ADC_CHANNEL_3, // LED5 / Sen4 -> GPIO3
    ADC_CHANNEL_2, // LED4 / Sen3 -> GPIO2
    ADC_CHANNEL_1, // LED3 / Sen2 -> GPIO1
    ADC_CHANNEL_0  // LED2 / Sen1 -> GPIO0 (direita)
};

static adc_oneshot_unit_handle_t adc_handle = NULL;

// Ganhos PID (a afinar em pista)
static float Kp = 1.4f;
static float Ki = 0.00f;
static float Kd = 0.20f;

static float last_error = 0.0f;
static float integral = 0.0f;

void qtr_sensor_init(void) {
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_1,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc_handle));

    adc_oneshot_chan_cfg_t config = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN_DB_12,
    };

    for (int i = 0; i < NUM_SENSORS; i++) {
        ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, qtr_channels[i], &config));
    }
}

// Retorna a posição da linha entre -2500 (esquerda) e +2500 (direita); 0 = centro exato
float read_line_position(void) {
    long weighted_sum = 0;
    long total_sum = 0;

    for (int i = 0; i < NUM_SENSORS; i++) {
        int raw = 0;
        adc_oneshot_read(adc_handle, qtr_channels[i], &raw);

        // Limiar básico para filtrar ruído
        if (raw < 200) raw = 0;

        weighted_sum += (long)raw * (i * 1000);
        total_sum += raw;
    }

    // Se perder a linha, mantém a última direção
    if (total_sum == 0) {
        return (last_error > 0) ? 2500.0f : -2500.0f;
    }

    float position = (float)weighted_sum / (float)total_sum;
    return position - 2500.0f; // Para 6 sensores, o centro exato da escala (0..5000) é 2500
}

float compute_pid_correction(float setpoint, float current_value) {
    float error = setpoint - current_value;
    integral += error;

    if (integral > 5000.0f)  integral = 5000.0f;
    if (integral < -5000.0f) integral = -5000.0f;

    float derivative = error - last_error;
    float correction = (Kp * error) + (Ki * integral) + (Kd * derivative);
    last_error = error;

    return correction;
}

void pid_reset(void) {
    last_error = 0.0f;
    integral = 0.0f;
}

/*void qtr_debug_print(float position, float correction) {
    int raw[NUM_SENSORS];
    for (int i = 0; i < NUM_SENSORS; i++) {
        int val=0;
        if(adc_oneshot_read(adc_handle, qtr_channels[i], &val) == ESP_OK) {
            raw[i] = val;
        }
    }
    
    ESP_LOGI("QTR_DBG", "S0..S5: [%d, %d, %d, %d, %d, %d] | pos=%.1f | corr=%.1f",
             raw[0], raw[1], raw[2], raw[3], raw[4], raw[5], position, correction);
}*/