idf_component_register(SRCS "hid_main.c" "gamepad_frame.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES bt esp_hid esp_driver_uart esp_timer nvs_flash)
