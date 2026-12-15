idf_component_register(
    SRCS "modem_manager.c"
    INCLUDE_DIRS "include"
    REQUIRES driver nvs_flash esp_netif esp_event esp_timer lwip iot_usbh_rndis iot_usbh_cdc iot_eth
    PRIV_REQUIRES board_peripherals
)
