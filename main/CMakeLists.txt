idf_component_register(SRCS "main.c"
                       PRIV_REQUIRES spi_flash
                       REQUIRES esp_driver_i2c esp_driver_gpio esp_adc esp_timer
                       INCLUDE_DIRS "")