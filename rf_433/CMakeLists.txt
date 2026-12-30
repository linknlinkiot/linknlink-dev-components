set(rf_433_srcs "")
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    if(CONFIG_LINKNLINK_RF_433)
        list(APPEND rf_433_srcs "rf_433.c")
    endif()
endif()

idf_component_register(
    SRCS ${rf_433_srcs}
    INCLUDE_DIRS "include"
    REQUIRES board_pins board_io esp_driver_gpio esp_driver_uart esp_hw_support freertos log
)
