#include "QTR-8A.h"
#include <stdio.h>
#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TAG "QTR_8A"
#define NUM_SENSORS 6
#define NVS_NAMESPACE "qtr_cal"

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

static int valores_minimos[NUM_SENSORS];
static int valores_maximos[NUM_SENSORS];
static bool sensores_calibrados = false;

// Ganhos PID (a afinar em pista)
static float Kp = 0.15f;
static float Ki = 0.00f;
static float Kd = 0.80f;

static float last_error = 0.0f;
static float integral = 0.0f;

//limita um valor inteiro entre min_val e max_val
static int clamp_int(int val, int min_val, int max_val) {
    if (val < min_val) return min_val;
    if (val > max_val) return max_val;
    return val;
}


static int map_int(long x, long in_min, long in_max, long out_min, long out_max) {
    if (in_max == in_min) return (int)out_min;
    return (int)((x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min);
}

//lê a média de 3 leituras do sensor especificado pelo índice
static int read_raw_averaged(int sensor_idx) {
    long soma = 0;
    for (int j = 0; j < 3; j++) {
        int raw = 0;
        if (adc_oneshot_read(adc_handle, qtr_channels[sensor_idx], &raw) == ESP_OK) {
            soma += raw;
        }
        esp_rom_delay_us(50);
    }
    return (int)(soma / 3);
}

static void mostrar_calibracao(void) {
    ESP_LOGI(TAG, "Valores de calibracao:");
    for (int i = 0; i < NUM_SENSORS; i++) {
        ESP_LOGI(TAG, "Sensor %d: Min=%d Max=%d Range=%d",
                 i, valores_minimos[i], valores_maximos[i],
                 valores_maximos[i] - valores_minimos[i]);
    }
}

static void mostrar_valores_sensores(void) {
    char buf[128];
    int pos = 0;
    pos += snprintf(buf + pos, sizeof(buf) - pos, "Valores atuais: ");
    for (int i = 0; i < NUM_SENSORS && pos < (int)sizeof(buf) - 8; i++) {
        pos += snprintf(buf + pos, sizeof(buf) - pos, "%d ", read_raw_averaged(i));
    }
    ESP_LOGI(TAG, "%s", buf);
}

// Salva os valores de calibracao na NVS
static esp_err_t salvar_calibracao_nvs(void) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;

    err = nvs_set_blob(handle, "min_vals", valores_minimos, sizeof(valores_minimos));
    if (err == ESP_OK) {
        err = nvs_set_blob(handle, "max_vals", valores_maximos, sizeof(valores_maximos));
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

// Carrega os valores de calibracao da NVS, retorna true se bem-sucedido
static bool carregar_calibracao_nvs(void) {
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return false;
    }

    size_t size_min = sizeof(valores_minimos);
    size_t size_max = sizeof(valores_maximos);
    esp_err_t err1 = nvs_get_blob(handle, "min_vals", valores_minimos, &size_min);
    esp_err_t err2 = nvs_get_blob(handle, "max_vals", valores_maximos, &size_max);
    nvs_close(handle);

    if (err1 != ESP_OK || err2 != ESP_OK) {
        return false;
    }

    for (int i = 0; i < NUM_SENSORS; i++) {
        if ((valores_maximos[i] - valores_minimos[i]) < 100) {
            return false;
        }
    }
    return true;
}


static void calibrar_branco(void) {
    ESP_LOGI(TAG, "Calibrando BRANCO, mova o robo sobre a superficie branca por 3 segundos...");
    int64_t inicio_us = esp_timer_get_time();

    while ((esp_timer_get_time() - inicio_us) < 3000000LL) {
        for (int i = 0; i < NUM_SENSORS; i++) {
            int valor = read_raw_averaged(i);
            if (valor < valores_minimos[i]) {
                valores_minimos[i] = valor;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    ESP_LOGI(TAG, "BRANCO calibrado!");
    mostrar_calibracao();
}

static void calibrar_preto(void) {
    ESP_LOGI(TAG, "Calibrando PRETO, mova o robo sobre a superficie preta por 3 segundos...");
    int64_t inicio_us = esp_timer_get_time();

    while ((esp_timer_get_time() - inicio_us) < 3000000LL) {
        for (int i = 0; i < NUM_SENSORS; i++) {
            int valor = read_raw_averaged(i);
            if (valor > valores_maximos[i]) {
                valores_maximos[i] = valor;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    ESP_LOGI(TAG, "PRETO calibrado!");
    mostrar_calibracao();
}

// Finaliza a calibracao, verifica se é válida e salva na NVS se for
static void finalizar_calibracao(void) {
    ESP_LOGI(TAG, "=== CALIBRACAO FINALIZADA ===");
    mostrar_calibracao();

    bool calibracao_valida = true;
    for (int i = 0; i < NUM_SENSORS; i++) {
        if ((valores_maximos[i] - valores_minimos[i]) < 100) {
            ESP_LOGW(TAG, "Sensor %d pode ter calibracao insuficiente!", i);
            calibracao_valida = false;
        }
    }

    if (calibracao_valida) {
        if (salvar_calibracao_nvs() == ESP_OK) {
            ESP_LOGI(TAG, "Calibracao guardada na memoria flash (NVS)!");
        } else {
            ESP_LOGE(TAG, "Erro ao guardar na NVS (vai manter apenas ate desligar).");
        }
        sensores_calibrados = true;
        ESP_LOGI(TAG, "Calibracao valida! Iniciando robo...");
    } else {
        ESP_LOGW(TAG, "Recomenda-se recalibrar os sensores!");
    }
}

// Executa o menu de calibracao, aguardando comandos do usuário via terminal
static void executar_menu_calibracao(void) {
    for (int i = 0; i < NUM_SENSORS; i++) {
        valores_minimos[i] = 4095;
        valores_maximos[i] = 0;
    }
    sensores_calibrados = false;

    ESP_LOGI(TAG, "=== CALIBRACAO AUTOMATICA DOS SENSORES ===");
    ESP_LOGI(TAG, "1. Coloque o robo sobre uma superficie BRANCA");
    ESP_LOGI(TAG, "2. Envie 'b' para calibrar BRANCO");
    ESP_LOGI(TAG, "3. Coloque o robo sobre uma superficie PRETA");
    ESP_LOGI(TAG, "4. Envie 'p' para calibrar PRETO");
    ESP_LOGI(TAG, "5. Envie 's' para guardar e iniciar o robo");

    while (!sensores_calibrados) {
        int ch = fgetc(stdin);
        if (ch != EOF) {
            switch (ch) {
                case 'b':
                case 'B':
                    calibrar_branco();
                    break;
                case 'p':
                case 'P':
                    calibrar_preto();
                    break;
                case 's':
                case 'S':
                    finalizar_calibracao();
                    break;
                default:
                    break;
            }
        }

        if (!sensores_calibrados) {
            mostrar_valores_sensores();
            vTaskDelay(pdMS_TO_TICKS(200));
        }
    }
}

void qtr_sensor_init(void) {
    // Inicializa NVS (caso ainda não tenha sido inicializada no app_main)
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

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

    if (carregar_calibracao_nvs()) {
        sensores_calibrados = true;
        ESP_LOGI(TAG, "Calibracao anterior carregada da NVS com sucesso!");
        mostrar_calibracao();
    } else {
        sensores_calibrados = false;
        ESP_LOGW(TAG, "Nenhuma calibracao guardada encontrada na NVS.");
    }
}

void qtr_check_or_calibrate(void) {
    setvbuf(stdin, NULL, _IONBF, 0);

    if (sensores_calibrados) {
        ESP_LOGI(TAG, "A usar calibracao guardada. Envie 'c' nos proximos 3 segundos para recalibrar...");
        int64_t inicio_us = esp_timer_get_time();

        while ((esp_timer_get_time() - inicio_us) < 3000000LL) {
            int ch = fgetc(stdin);
            if (ch == 'c' || ch == 'C') {
                executar_menu_calibracao();
                return;
            }
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        ESP_LOGI(TAG, "Tempo esgotado. A arrancar com os valores guardados!");
    } else {
        executar_menu_calibracao();
    }
}

bool qtr_is_calibrated(void) {
    return sensores_calibrados;
}

float read_line_position(void) {
    long weighted_sum = 0;
    long total_sum = 0;

    for (int i = 0; i < NUM_SENSORS; i++) {
        int val = read_raw_averaged(i);

        if (sensores_calibrados) {
            val = map_int(val, valores_minimos[i], valores_maximos[i], 0, 1000);
            val = clamp_int(val, 0, 1000);
            if (val < 200) val = 0;
        } else {
            if (val < 200) val = 0;
        }

        weighted_sum += (long)val * (i * 1000);
        total_sum += val;
    }

    if (total_sum == 0) {
        return (last_error > 0) ? 2500.0f : -2500.0f;
    }

    float position = (float)weighted_sum / (float)total_sum;
    return position - 2500.0f;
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