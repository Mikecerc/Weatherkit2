idf_component_register(SRCS "p4.cpp" "drivers/MaxM10sGps.cpp" "drivers/MaxM10nGps.cpp" "drivers/Sx1262Radio.cpp" "drivers/LoRaMeshGateway.cpp" INCLUDE_DIRS "." REQUIRES LoRa-ULP esp_driver_gpio esp_driver_spi esp_driver_i2c esp_driver_uart esp_timer esp_rom ui esp_driver_jpeg esp_driver_ppa esp_partition nvs_flash heap)

option(WK_PI_DSI_LCD "Use the Waveshare Raspberry Pi 4.3inch DSI LCD" ON)
if(WK_PI_DSI_LCD)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE WK_PI_DSI_LCD=1)
endif()
