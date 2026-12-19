# Jeeves Commander robot app. Shared drivers: ../../components/jeeves_board.
cmake_minimum_required(VERSION 3.16)

set(COMMANDER_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
# micro-ROS: the shared checkout of the fork in /workspaces (also used by
# base_esp32). This app's build of it (ESP32, UDP transport) goes in
# micro_ros_build/ here. Robot app only.
set(EXTRA_COMPONENT_DIRS "${COMMANDER_ROOT}/components"
                         "${COMMANDER_ROOT}/../micro_ros_espidf_component")

# Shared defaults; Wi-Fi credentials live in the git-ignored
# commander/sdkconfig.local (see sdkconfig.local.example), used by both apps.
set(SDKCONFIG_DEFAULTS "${COMMANDER_ROOT}/sdkconfig.defaults")
if(EXISTS "${COMMANDER_ROOT}/sdkconfig.local")
    list(APPEND SDKCONFIG_DEFAULTS "${COMMANDER_ROOT}/sdkconfig.local")
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(jeeves_robot)
