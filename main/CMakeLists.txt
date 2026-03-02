idf_component_register(SRCS "bt_audio.c" "mp3_decoder.c" "sd_card.c" "main.c" "bt_app_core.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES bt nvs_flash fatfs sdmmc)

# minimp3 uses floating-point arithmetic; link libm explicitly to be safe.
target_link_libraries(${COMPONENT_LIB} PRIVATE m)