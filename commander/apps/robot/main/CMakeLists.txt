idf_component_register(
    SRCS "main.c" "robot_ui.c" "teleop.c" "ros_link.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES jeeves_board esp_driver_gpio micro_ros_espidf_component
)
