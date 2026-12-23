idf_component_register(SRCS "robot_logic.c"
                    INCLUDE_DIRS "include"
                    REQUIRES motor_control encoder QTR-8A vl53l0x tcs34725 esp_driver_gpio esp_driver_i2c esp_timer)