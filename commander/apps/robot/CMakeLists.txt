# Jeeves Commander robot app. Shared drivers: ../../components/jeeves_board.
cmake_minimum_required(VERSION 3.16)

set(COMMANDER_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
# micro-ROS: our own checkout of the fork (built for the ESP32; the one in
# /workspaces is built for base_esp32's ESP32-S3). Robot app only.
set(EXTRA_COMPONENT_DIRS "${COMMANDER_ROOT}/components"
                         "${COMMANDER_ROOT}/third_party/micro_ros_espidf_component")

# Shared defaults; Wi-Fi credentials live in the git-ignored
# commander/sdkconfig.local (see sdkconfig.local.example), used by both apps.
set(SDKCONFIG_DEFAULTS "${COMMANDER_ROOT}/sdkconfig.defaults")
if(EXISTS "${COMMANDER_ROOT}/sdkconfig.local")
    list(APPEND SDKCONFIG_DEFAULTS "${COMMANDER_ROOT}/sdkconfig.local")
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(jeeves_robot)
