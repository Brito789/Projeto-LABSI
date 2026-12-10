#include "tcs34725.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define ADDR_TCS34725   0x29

static i2c_master_dev_handle_t dev_cor;

static esp_err_t write_reg(uint8_t reg, uint8_t val) {
    uint8_t buf[2] = {0x80 | reg, val};
    return i2c_master_transmit(dev_cor, buf, 2, pdMS_TO_TICKS(50));
}

void tcs34725_init(i2c_master_bus_handle_t bus_handle) {
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = ADDR_TCS34725,
        .scl_speed_hz = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_cfg, &dev_cor));

    write_reg(0x01, 0xEB); // ATIME ~50ms
    write_reg(0x0F, 0x01); // Ganho 4x
    write_reg(0x00, 0x01); // Power ON
    vTaskDelay(pdMS_TO_TICKS(5));
    write_reg(0x00, 0x03); // Power ON + RGBC Enable
}

bool tcs34725_detetar_vermelho(void) {
    uint8_t reg_r = 0x80 | 0x16;
    uint8_t data[6] = {0};

    if (i2c_master_transmit_receive(dev_cor, &reg_r, 1, data, 6, pdMS_TO_TICKS(50)) != ESP_OK) {
        return false;
    }

    uint16_t r = ((uint16_t)data[1] << 8) | data[0];
    uint16_t g = ((uint16_t)data[3] << 8) | data[2];
    uint16_t b = ((uint16_t)data[5] << 8) | data[4];

    return (r > 150) && (r > (uint16_t)(g * 1.5f)) && (r > (uint16_t)(b * 1.5f));
}