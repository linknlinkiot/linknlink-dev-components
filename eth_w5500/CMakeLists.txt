set(eth_srcs "")
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    idf_build_get_property(build_components BUILD_COMPONENTS)
    if(CONFIG_ETH_USE_SPI_ETHERNET AND "espressif__w5500" IN_LIST build_components)
        list(APPEND eth_srcs "eth_w5500.c")
    endif()
endif()

idf_component_register(
    SRCS ${eth_srcs}
    INCLUDE_DIRS "include"
    REQUIRES board_pins board_io esp_eth esp_netif esp_driver_gpio esp_driver_spi esp_event freertos log
)

if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    idf_component_optional_requires(PRIVATE espressif__w5500)
endif()
