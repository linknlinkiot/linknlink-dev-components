set(rs485_srcs "")
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    if(CONFIG_LINKNLINK_RS485)
        list(APPEND rs485_srcs
            "rs485_bus.c"
            "rs485_modbus.c"
            "rs485_dlt645.c"
        )
    endif()
endif()

idf_component_register(
    SRCS ${rs485_srcs}
    INCLUDE_DIRS "include"
    REQUIRES board_pins board_io esp_driver_gpio esp_driver_uart esp_timer freertos log
)
