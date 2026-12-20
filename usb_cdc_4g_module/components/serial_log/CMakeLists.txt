idf_component_register(
    SRCS "serial_log.c"
    INCLUDE_DIRS "include"
    REQUIRES freertos esp_hw_support log
)
