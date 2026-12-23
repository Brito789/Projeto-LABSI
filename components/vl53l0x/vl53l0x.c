#include "vl53l0x.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"

#define XSHUT_ESQ_PIN       GPIO_NUM_15
#define XSHUT_DIR_PIN       GPIO_NUM_19

#define ADDR_PADRAO_VL53    0x29
#define ADDR_VL53_ESQ       0x30
#define ADDR_VL53_DIR       0x31 // Mudado para 0x31 para não chocar com o TCS34725 (0x29)

#define kp 0.8f
#define ki 0.01f
#define kd 0.02f

static i2c_master_dev_handle_t dev_vl53_esq;
static i2c_master_dev_handle_t dev_vl53_dir;

static float last_error = 0.0f;
static float integral = 0.0f;

static esp_err_t write_reg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t val) {
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(dev, buf, 2, pdMS_TO_TICKS(50));
}

static esp_err_t read_reg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *val) {
    return i2c_master_transmit_receive(dev, &reg, 1, val, 1, pdMS_TO_TICKS(50));
}

static uint16_t ler_sensor(i2c_master_dev_handle_t dev) {
    uint8_t status = 0;
    uint8_t reg_dist = 0x1E;
    uint8_t data[2] = {0};

    if (write_reg(dev, 0x00, 0x01) != ESP_OK) return 800;

    for (int i = 0; i < 40; i++) {
        if (read_reg(dev, 0x13, &status) == ESP_OK && (status & 0x07) != 0) break;
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    if (i2c_master_transmit_receive(dev, &reg_dist, 1, data, 2, pdMS_TO_TICKS(50)) != ESP_OK) {
        return 800;
    }

    write_reg(dev, 0x0B, 0x01);
    uint16_t dist = ((uint16_t)data[0] << 8) | data[1];
    return (dist > 800) ? 800 : dist;
}

void vl53_init_ambos(i2c_master_bus_handle_t bus_handle) {
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << XSHUT_ESQ_PIN) | (1ULL << XSHUT_DIR_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);

    // Desliga ambos primeiro (liberta o endereço 0x29)
    gpio_set_level(XSHUT_ESQ_PIN, 0);
    gpio_set_level(XSHUT_DIR_PIN, 0);
    vTaskDelay(pdMS_TO_TICKS(20));

    i2c_device_config_t cfg_padrao = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = ADDR_PADRAO_VL53,
        .scl_speed_hz = 100000,
    };
    i2c_master_dev_handle_t dev_temp;

    // 1. Liga o Esquerdo e muda para 0x30
    gpio_set_level(XSHUT_ESQ_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &cfg_padrao, &dev_temp));
    ESP_ERROR_CHECK(write_reg(dev_temp, 0x8A, ADDR_VL53_ESQ));
    i2c_master_bus_rm_device(dev_temp);

    i2c_device_config_t cfg_esq = cfg_padrao;
    cfg_esq.device_address = ADDR_VL53_ESQ;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &cfg_esq, &dev_vl53_esq));

    // 2. Liga o Direito e muda para 0x31
    gpio_set_level(XSHUT_DIR_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &cfg_padrao, &dev_temp));
    ESP_ERROR_CHECK(write_reg(dev_temp, 0x8A, ADDR_VL53_DIR));
    i2c_master_bus_rm_device(dev_temp);

    i2c_device_config_t cfg_dir = cfg_padrao;
    cfg_dir.device_address = ADDR_VL53_DIR;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &cfg_dir, &dev_vl53_dir));
}

uint16_t vl53_ler_esquerda_mm(void) {
    return ler_sensor(dev_vl53_esq);
}

uint16_t vl53_ler_direita_mm(void) {
    return ler_sensor(dev_vl53_dir);
}

void vl53_pid_reset(void) {
    last_error = 0.0f;
    integral = 0.0f;
}

float vl53_read_wall_error(void) {
    uint16_t dist_esq = vl53_ler_esquerda_mm();
    uint16_t dist_dir = vl53_ler_direita_mm();
    float error = (float)(dist_dir - dist_esq);
    return error;
}

float vl53_compute_pid_correction(float error) {
    integral += error;

    if (integral > 2000.0f)  integral = 2000.0f;
    if (integral < -2000.0f) integral = -2000.0f;

    float derivative = error - last_error;
    last_error = error;
    float correction = (kp * error) + (ki * integral) + (kd * derivative);

    return correction;
}