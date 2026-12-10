#ifndef TCS34725_H
#define TCS34725_H

#include <stdbool.h>
#include "driver/i2c_master.h"

void tcs34725_init(i2c_master_bus_handle_t bus_handle);
bool tcs34725_detetar_vermelho(void);

#endif