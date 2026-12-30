set(net_manager_srcs "")
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    if(CONFIG_LINKNLINK_NET_MANAGER)
        list(APPEND net_manager_srcs "net_manager.c")
    endif()
endif()

idf_component_register(
    SRCS ${net_manager_srcs}
    INCLUDE_DIRS "include"
    REQUIRES board_io eth_w5500 modem_4g esp_wifi esp_netif esp_event nvs_flash freertos log lwip
)
