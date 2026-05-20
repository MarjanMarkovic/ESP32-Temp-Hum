idf_component_register(SRCS "gattc_demo.c"
                    PRIV_REQUIRES bt nvs_flash esp_wifi esp_event esp_netif esp_timer mqtt
                    INCLUDE_DIRS ".")
