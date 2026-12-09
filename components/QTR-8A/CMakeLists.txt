idf_component_register(SRCS "QTR-8A.c"
                    INCLUDE_DIRS "include"
                    REQUIRES esp_adc esp_driver_gpio esp_timer nvs_flash)