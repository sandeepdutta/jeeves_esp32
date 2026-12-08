# Commander firmware: ESP32-32E 4.0" display module (lcdwiki E32R40T / E32N40T)
cmake_minimum_required(VERSION 3.16)

# Wi-Fi credentials live in the git-ignored sdkconfig.local (see
# sdkconfig.local.example). Defaults only seed a freshly generated sdkconfig.
set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults")
if(EXISTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.local")
    list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.local")
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(commander)
