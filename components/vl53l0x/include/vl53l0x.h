#ifndef VL53L0X_H
#define VL53L0X_H

#include <stdint.h>
#include "driver/i2c_master.h"

void vl53_init_ambos(i2c_master_bus_handle_t bus_handle);
uint16_t vl53_ler_esquerda_mm(void);
uint16_t vl53_ler_direita_mm(void);

#endif