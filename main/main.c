#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"

// Pinos do esquema elétrico (ESP32-C6)
#define I2C_SCL_PIN         GPIO_NUM_6
#define I2C_SDA_PIN         GPIO_NUM_7
#define XSHUT_ESQ_PIN       GPIO_NUM_15
#define XSHUT_DIR_PIN       GPIO_NUM_19

// Endereços I2C
#define VL53L0X_ADDR_PADRAO 0x29
#define VL53L0X_ADDR_ESQ    0x30
#define VL53L0X_ADDR_DIR    0x29

static const char *TAG = "PAREDES";

static i2c_master_bus_handle_t bus_handle;
static i2c_master_dev_handle_t dev_esq;
static i2c_master_dev_handle_t dev_dir;

// Escreve 1 byte num registo do VL53L0X
static esp_err_t vl53_write_reg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t val) {
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(dev, buf, 2, pdMS_TO_TICKS(100));
}

// Lê 1 byte de um registo do VL53L0X
static esp_err_t vl53_read_reg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *val) {
    return i2c_master_transmit_receive(dev, &reg, 1, val, 1, pdMS_TO_TICKS(100));
}

// Lê a distância em milímetros (medição única)
static uint16_t vl53_ler_distancia_mm(i2c_master_dev_handle_t dev) {
    uint8_t status = 0;
    uint8_t reg_dist = 0x1E; // Registo de resultado de distância (2 bytes)
    uint8_t data[2] = {0};

    // Inicia medição única (SYSRANGE_START = 0x01)
    if (vl53_write_reg(dev, 0x00, 0x01) != ESP_OK) {
        return 0xFFFF;
    }

    // Espera até a medição terminar (máx ~50 ms)
    for (int i = 0; i < 50; i++) {
        if (vl53_read_reg(dev, 0x13, &status) == ESP_OK && (status & 0x07) != 0) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    // Lê os 2 bytes da distância
    if (i2c_master_transmit_receive(dev, &reg_dist, 1, data, 2, pdMS_TO_TICKS(100)) != ESP_OK) {
        return 0xFFFF;
    }

    // Limpa a flag de interrupção
    vl53_write_reg(dev, 0x0B, 0x01);

    return ((uint16_t)data[0] << 8) | data[1];
}

// Inicializa o barramento I2C e atribui endereços diferentes aos dois sensores
static void inicializar_sensores_parede(void) {
    // 1. Configurar pinos XSHUT como saída e desligar ambos os sensores
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << XSHUT_ESQ_PIN) | (1ULL << XSHUT_DIR_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);

    gpio_set_level(XSHUT_ESQ_PIN, 0);
    gpio_set_level(XSHUT_DIR_PIN, 0);
    vTaskDelay(pdMS_TO_TICKS(20));

    // 2. Configurar barramento I2C Master
    i2c_master_bus_config_t bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .scl_io_num = I2C_SCL_PIN,
        .sda_io_num = I2C_SDA_PIN,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus_handle));

    // 3. Ligar APENAS o sensor esquerdo e mudar o endereço de 0x29 para 0x30
    gpio_set_level(XSHUT_ESQ_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(20));

    i2c_device_config_t dev_cfg_temp = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = VL53L0X_ADDR_PADRAO,
        .scl_speed_hz = 100000,
    };
    i2c_master_dev_handle_t dev_temp;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_cfg_temp, &dev_temp));

    // Escreve novo endereço no registo I2C_SLAVE_DEVICE_ADDRESS (0x8A)
    ESP_ERROR_CHECK(vl53_write_reg(dev_temp, 0x8A, VL53L0X_ADDR_ESQ));
    i2c_master_bus_rm_device(dev_temp);

    // Adiciona o sensor esquerdo com o novo endereço (0x30)
    i2c_device_config_t dev_cfg_esq = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = VL53L0X_ADDR_ESQ,
        .scl_speed_hz = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_cfg_esq, &dev_esq));

    // 4. Ligar o sensor direito (fica com o endereço padrão 0x29)
    gpio_set_level(XSHUT_DIR_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(20));

    i2c_device_config_t dev_cfg_dir = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = VL53L0X_ADDR_DIR,
        .scl_speed_hz = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_cfg_dir, &dev_dir));

    ESP_LOGI(TAG, "Sensores VL53L0X prontos (Esq: 0x30 | Dir: 0x29)");
}

void app_main(void) {
    inicializar_sensores_parede();

    while (1) {
        uint16_t dist_esq = vl53_ler_distancia_mm(dev_esq);
        uint16_t dist_dir = vl53_ler_distancia_mm(dev_dir);

        // Cálculo do erro para centrar o robô entre paredes (0 = centrado)
        int erro = (int)dist_esq - (int)dist_dir;

        printf("Esq: %4u mm | Dir: %4u mm | Erro: %+d mm\n", dist_esq, dist_dir, erro);

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}