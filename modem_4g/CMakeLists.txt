set(modem_srcs "")
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    idf_build_get_property(build_components BUILD_COMPONENTS)
    if(CONFIG_LWIP_PPP_SUPPORT AND "espressif__esp_modem" IN_LIST build_components)
        list(APPEND modem_srcs "modem_4g.c")
    endif()
endif()

idf_component_register(
    SRCS ${modem_srcs}
    INCLUDE_DIRS "include"
    REQUIRES board_pins board_io esp_netif esp_driver_gpio esp_driver_uart esp_event esp_hw_support esp_timer freertos log lwip
)

if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    idf_component_optional_requires(PRIVATE espressif__esp_modem)
endif()
