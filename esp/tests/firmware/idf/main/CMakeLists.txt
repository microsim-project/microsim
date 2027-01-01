idf_component_register(SRCS "${PROGRAM}.c"
                       PRIV_REQUIRES esp_driver_gpio esp_driver_uart esp_driver_usb_serial_jtag)
