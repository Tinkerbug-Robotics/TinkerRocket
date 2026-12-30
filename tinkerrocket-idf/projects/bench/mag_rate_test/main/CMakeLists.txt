# The pin map is the flight image's own header, not a copy of it.
idf_component_register(SRCS "main.cpp"
                       INCLUDE_DIRS "."
                       PRIV_INCLUDE_DIRS "../../../flight_computer/main/board"
                       PRIV_REQUIRES TR_MMC5983MA esp_driver_gpio esp_driver_spi
                                     esp_driver_usb_serial_jtag esp_timer esp_rom)
