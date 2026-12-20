idf_component_register(SRCS "app_main.c" "beacon.c" "radio_tx.c" "fp_mac.c" "pp_mac.c" "hlink.c" "cardputer_ui.c" "cardputer_audio.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_sdr sdr_os dect_phy esp_timer nvs_flash esp_driver_gpio esp_driver_i2c esp_driver_spi esp_driver_i2s)
