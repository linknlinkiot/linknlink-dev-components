# 递归收集 ESPHome 核心、内置组件及第三方依赖源码
file(GLOB_RECURSE ESPHOME_SRCS
    "esphome/core/*.c"
    "esphome/core/*.cpp"
    "esphome/components/*.c"
    "esphome/components/*.cpp"
    "esphome/libdeps/*.c"
    "esphome/libdeps/*.cpp"
)

# 保持与原工程一致的源码裁剪规则，剔除未启用或冲突的模块与测试文件
list(FILTER ESPHOME_SRCS EXCLUDE REGEX ".*/examples/.*")
list(FILTER ESPHOME_SRCS EXCLUDE REGEX ".*/tests/.*")
list(FILTER ESPHOME_SRCS EXCLUDE REGEX ".*/esphome/components/logger/select/.*")
list(FILTER ESPHOME_SRCS EXCLUDE REGEX ".*/esphome/components/api/user_services\\.cpp$")
list(FILTER ESPHOME_SRCS EXCLUDE REGEX ".*/esphome/components/i2s_audio/speaker/.*")
list(FILTER ESPHOME_SRCS EXCLUDE REGEX ".*/esphome/components/audio/audio_decoder\\.cpp$")
list(FILTER ESPHOME_SRCS EXCLUDE REGEX ".*/esphome/components/audio/audio_reader\\.cpp$")
list(FILTER ESPHOME_SRCS EXCLUDE REGEX ".*/esphome/components/audio/audio_resampler\\.cpp$")

if(NOT CONFIG_BT_ENABLED)
    list(FILTER ESPHOME_SRCS EXCLUDE REGEX ".*/esphome/components/ble_device_base/.*")
    list(FILTER ESPHOME_SRCS EXCLUDE REGEX ".*/esphome/components/bluetooth_connection/.*")
    list(FILTER ESPHOME_SRCS EXCLUDE REGEX ".*/esphome/components/bluetooth_proxy/.*")
    list(FILTER ESPHOME_SRCS EXCLUDE REGEX ".*/esphome/components/esp32_ble/.*")
    list(FILTER ESPHOME_SRCS EXCLUDE REGEX ".*/esphome/components/esp32_ble_client/.*")
    list(FILTER ESPHOME_SRCS EXCLUDE REGEX ".*/esphome/components/esp32_ble_server/.*")
    list(FILTER ESPHOME_SRCS EXCLUDE REGEX ".*/esphome/components/esp32_ble_tracker/.*")
    list(FILTER ESPHOME_SRCS EXCLUDE REGEX ".*/esphome/components/improv_ble/.*")
endif()

set(ESPHOME_BT_REQUIRES)
if(CONFIG_BT_ENABLED)
    list(APPEND ESPHOME_BT_REQUIRES bt)
endif()

# 导出头文件目录：完整保留原工程 libsodium / noise-c / Improv 的多级包含路径
set(ESPHOME_INCLUDE_DIRS
    "."
    "esphome"
    "esphome/libdeps/libsodium/libsodium/src/libsodium"
    "esphome/libdeps/libsodium/libsodium/src/libsodium/include"
    "esphome/libdeps/libsodium/libsodium/src/libsodium/include/sodium"
    "esphome/libdeps/libsodium/libsodium/src/libsodium/include/sodium/private"
    "esphome/libdeps/libsodium/port_include"
    "esphome/libdeps/libsodium/port_include/sodium"
    "esphome/libdeps/noise-c/include"
    "esphome/libdeps/noise-c/include/noise"
    "esphome/libdeps/noise-c/include/noise/protocol"
    "esphome/libdeps/noise-c/src"
    "esphome/libdeps/noise-c/src/protocol"
    "esphome/libdeps/Improv/src"
)

idf_component_register(
    SRCS ${ESPHOME_SRCS}
    INCLUDE_DIRS ${ESPHOME_INCLUDE_DIRS}
    LDFRAGMENTS "linker.lf"
    REQUIRES
        bblanchon__arduinojson
        espressif__cjson
        espressif__mdns
        zorxx__multipart-parser
        espressif__esp-tflite-micro
        espressif__esp-nn
        esphome__esp-micro-speech-features
        driver
        esp_timer
        esp_wifi
        esp_netif
        esp_event
        esp_http_server
        esp_http_client
        esp_https_ota
        app_update
        esp_partition
        nvs_flash
        ${ESPHOME_BT_REQUIRES}
        lwip
        mbedtls
        esp_hal_security
        efuse
        esp_coex
        esp_usb_cdc_rom_console
        esp-tls
        wpa_supplicant
        esp_adc
        esp_driver_rmt
        esp_driver_gptimer
        esp_driver_uart
        esp_driver_gpio
        esp_driver_i2c
        esp_driver_i2s
        esp_driver_ledc
        esp_driver_usb_serial_jtag
        esp_hw_support
        esp_pm
        esp_mm
        esp_psram
        esp_ringbuf
        spi_flash
        vfs
        fatfs
        sdmmc
        openthread
)

# 板卡型号与项目名（支持宿主工程或外部 -DLINKNLINK_BOARD=... / -DLINKNLINK_PROJECT_NAME=... 覆盖）
if(NOT DEFINED LINKNLINK_BOARD OR LINKNLINK_BOARD STREQUAL "")
    set(LINKNLINK_BOARD "lnl_Bridge")
endif()
if(NOT DEFINED LINKNLINK_PROJECT_NAME OR LINKNLINK_PROJECT_NAME STREQUAL "")
    set(LINKNLINK_PROJECT_NAME "Linknlink.lnl_Bridge")
endif()
if(NOT DEFINED LINKNLINK_VERSION_PREFIX OR LINKNLINK_VERSION_PREFIX STREQUAL "")
    set(LINKNLINK_VERSION_PREFIX "lnl_Bridge")
endif()

# 动态生成固件构建时间戳版本号（支持外部传入 -DLINKNLINK_ZG=... 覆盖）
if(NOT DEFINED LINKNLINK_ZG OR LINKNLINK_ZG STREQUAL "")
    string(TIMESTAMP BUILD_VERSION_TIMESTAMP "%Y.%m.%d.%H%M")
    set(LINKNLINK_ZG "${LINKNLINK_VERSION_PREFIX}-${BUILD_VERSION_TIMESTAMP}")
endif()
message(STATUS "ESPHome Runtime Board: ${LINKNLINK_BOARD}, Project: ${LINKNLINK_PROJECT_NAME}, Version: ${LINKNLINK_ZG}")

# PUBLIC 传递 ESPHome 运行时宏定义，确保包含 esphome.h 的业务组件获得一致的编译视图
target_compile_definitions(${COMPONENT_LIB} PUBLIC
    "ESPHOME_LOG_LEVEL=ESPHOME_LOG_LEVEL_DEBUG"
    "USE_ESP32"
    "USE_ESP32_FRAMEWORK_ESP_IDF"
    "USE_ESP32_VARIANT_ESP32S3"
    "USE_ESP_IDF"
    "ESPHOME_BOARD=\"${LINKNLINK_BOARD}\""
    "ESPHOME_PROJECT_NAME=\"${LINKNLINK_PROJECT_NAME}\""
    "ESPHOME_PROJECT_VERSION=\"${LINKNLINK_ZG}\""
    "ESPHOME_PROJECT_VERSION_30=\"${LINKNLINK_ZG}\""
    "USE_LWIP_FAST_SELECT"
    "CONFIGURED=1"
    "HAVE_WEAK_SYMBOLS=1"
    "HAVE_INLINE_ASM=1"
    "ESP_NN"
    "TF_LITE_DISABLE_X86_NEON"
    "TF_LITE_STATIC_MEMORY"
)

target_compile_options(${COMPONENT_LIB} PUBLIC
    -Wno-nonnull-compare
    -Wno-unused-but-set-variable
    -Wno-unused-variable
    -Wno-format
    -Wno-unknown-pragmas
    -Wno-unused-function
    -Wno-type-limits
)
