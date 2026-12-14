idf_component_register(
    SRCS "trip_logger.c"
    INCLUDE_DIRS "include"
    REQUIRES modem_manager board_peripherals esp_http_client esp_wifi mbedtls nvs_flash json
)
