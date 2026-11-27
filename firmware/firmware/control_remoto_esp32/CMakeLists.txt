# Control remoto táctil (ESP32-2424S012C) para la cámara pan/tilt con ROS 2 + micro-ROS
cmake_minimum_required(VERSION 3.16)

# Configuración: sdkconfig.defaults (en el repo) + sdkconfig.wifi (tu WiFi y la IP
# de la Pi; NO se sube al repo, ver sdkconfig.wifi.ejemplo)
set(SDKCONFIG_DEFAULTS "sdkconfig.defaults")
if(EXISTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.wifi")
    list(APPEND SDKCONFIG_DEFAULTS "sdkconfig.wifi")
else()
    message(WARNING "Falta sdkconfig.wifi: copia sdkconfig.wifi.ejemplo a sdkconfig.wifi "
                    "y pon tu WiFi y la IP de la Raspberry (o usa idf.py menuconfig).")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(control_remoto_esp32)
