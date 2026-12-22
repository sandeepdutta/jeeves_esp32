idf_component_register(
    SRCS "robot_image.c" "robot_status.c" "robot_locations.c" "main.c" "robot_ui.c" "teleop.c" "ros_link.c" "voice.c" "robot_image.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES jeeves_board esp_driver_gpio micro_ros_espidf_component lwip esp_timer esp_netif
)
