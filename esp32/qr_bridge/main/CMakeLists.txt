set(F407_SRC "${CMAKE_CURRENT_LIST_DIR}/../../../firmware/f407_4motor/src")
idf_component_register(SRCS "app_main.c" "ble.c" "scan.c" "qr_decode.c" "logstore.c" "${F407_SRC}/task_code.c"
                       INCLUDE_DIRS "." "${F407_SRC}"
                       REQUIRES bt nvs_flash driver esp_psram esp32-camera quirc)
option(QR_BLE_DEBUG "Enable the BLE UART bridge for RoutePad (historical option name)" OFF)
if(QR_BLE_DEBUG)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE QR_BLE_DEBUG=1)
else()
    target_compile_definitions(${COMPONENT_LIB} PRIVATE QR_BLE_DEBUG=0)
endif()
