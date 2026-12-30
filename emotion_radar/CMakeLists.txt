set(radar_firmware_embed)
if(CONFIG_EMOTION_RADAR_EMBEDDED_FIRMWARE)
    set(radar_firmware_src "${CMAKE_CURRENT_LIST_DIR}/firmware/radar.bin")
    if(DEFINED EMOTION_RADAR_FIRMWARE_FILE AND NOT "${EMOTION_RADAR_FIRMWARE_FILE}" STREQUAL "")
        if(IS_ABSOLUTE "${EMOTION_RADAR_FIRMWARE_FILE}")
            set(radar_firmware_src "${EMOTION_RADAR_FIRMWARE_FILE}")
        else()
            set(radar_firmware_src "${CMAKE_SOURCE_DIR}/${EMOTION_RADAR_FIRMWARE_FILE}")
        endif()
        if(NOT EXISTS "${radar_firmware_src}")
            message(FATAL_ERROR
                "EMOTION_RADAR_FIRMWARE_FILE does not exist: ${radar_firmware_src}")
        endif()
        set(radar_firmware_staged "${CMAKE_CURRENT_BINARY_DIR}/radar.bin")
        configure_file("${radar_firmware_src}" "${radar_firmware_staged}" COPYONLY)
        list(APPEND radar_firmware_embed EMBED_FILES "${radar_firmware_staged}")
        if(NOT CMAKE_BUILD_EARLY_EXPANSION)
            message(STATUS "emotion_radar: embedding override firmware ${radar_firmware_src}")
        endif()
    else()
        if(NOT EXISTS "${radar_firmware_src}")
            message(FATAL_ERROR
                "CONFIG_EMOTION_RADAR_EMBEDDED_FIRMWARE requires "
                "emotion_radar/firmware/radar.bin")
        endif()
        list(APPEND radar_firmware_embed EMBED_FILES "firmware/radar.bin")
    endif()
endif()

set(radar_srcs "emotion_radar.cpp" "emotion_radar_spi.cpp")
if(NOT CMAKE_BUILD_EARLY_EXPANSION AND CONFIG_EMOTION_RADAR_PEOPLE_COUNTER)
    list(APPEND radar_srcs "emotion_radar_counter.cpp")
endif()

idf_component_register(
    SRCS ${radar_srcs}
    INCLUDE_DIRS "."
    REQUIRES board_pins esp_driver_gpio esp_driver_spi esp_driver_uart esp_system esp_timer freertos heap log emotion_event_bus emotion_nvs psram_ringbuf
    ${radar_firmware_embed}
)
