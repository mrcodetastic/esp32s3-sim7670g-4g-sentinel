idf_component_register(
    SRCS "app_main.c"
    INCLUDE_DIRS "."
    REQUIRES nvs_flash esp_netif esp_event esp_wifi web_wifi modem_manager board_peripherals trip_logger serial_log
)
