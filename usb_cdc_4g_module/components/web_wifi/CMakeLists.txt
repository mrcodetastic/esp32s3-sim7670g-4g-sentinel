set(PUB_REQUIRES esp_wifi esp_http_server)
set(PRIV_REQS esp_eth esp_timer nvs_flash littlefs spi_flash esp_partition esp_psram esp-tls vfs lwip json modem_manager board_peripherals trip_logger app_update serial_log)

if(CONFIG_EXAMPLE_ENABLE_WEB_ROUTER)
    idf_component_register(SRC_DIRS "." "router_web"
                    INCLUDE_DIRS "." "include" "router_web"
                    REQUIRES ${PUB_REQUIRES}
                    PRIV_REQUIRES ${PRIV_REQS})
    littlefs_create_partition_image(storage ./spiffs FLASH_IN_PROJECT)
else()
    idf_component_register(SRC_DIRS "."
                    INCLUDE_DIRS "." "include"
                    REQUIRES ${PUB_REQUIRES}
                    PRIV_REQUIRES ${PRIV_REQS})
endif()
