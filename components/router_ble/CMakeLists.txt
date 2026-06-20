idf_component_register(
    SRCS "src/router_ble.c"
    INCLUDE_DIRS "include"
    REQUIRES bt nvs_flash
)
