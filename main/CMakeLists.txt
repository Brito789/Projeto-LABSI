idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES vl53l0x tcs34725 esp_driver_i2c)