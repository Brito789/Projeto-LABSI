idf_component_register(SRCS "robot_logic.c"
                    INCLUDE_DIRS "include"
                    REQUIRES motor_control encoder QTR-8A tcs34725 vl53l0x)
