idf_component_register(
    SRCS "src/uart_ber.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_uart esp_timer
)
