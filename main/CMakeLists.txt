idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    PRIV_REQUIRES motor_control encoder QTR-8A robot_logic tcs34725 vl53l0x)
