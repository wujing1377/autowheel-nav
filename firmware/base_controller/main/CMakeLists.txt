idf_component_register(SRCS "base_controller.c"
                       PRIV_REQUIRES esp_driver_gpio esp_driver_ledc esp_driver_uart esp_rom esp_timer hal nvs_flash)
