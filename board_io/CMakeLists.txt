set(board_io_srcs "")
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    if(CONFIG_LINKNLINK_BOARD_IO)
        list(APPEND board_io_srcs "board_io.c")
    endif()
endif()

idf_component_register(
    SRCS ${board_io_srcs}
    INCLUDE_DIRS "include"
    REQUIRES board_pins esp_driver_gpio esp_driver_uart esp_adc esp_timer freertos log
)
