idf_component_register(
    SRCS "main.c" "ui.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES jeeves_board esp_driver_gpio esp_timer esp_wifi spi_flash
)
