idf_component_register(SRCS "esc_passthrough.c" "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES esp_driver_mcpwm esp_driver_gpio esp_driver_rmt esp_driver_uart esp_hal_gpio esp_timer
                             esp_driver_usb_serial_jtag)
