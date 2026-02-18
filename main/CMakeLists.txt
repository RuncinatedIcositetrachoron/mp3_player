idf_component_register(SRCS "main.c" "bt_app_core.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES bt nvs_flash fatfs sdmmc)