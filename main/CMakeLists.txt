idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES utlp cc1101 router_ble router_ctl router_store
                             router_btn esp_hw_support)