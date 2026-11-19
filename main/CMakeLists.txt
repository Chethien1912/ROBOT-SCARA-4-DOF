idf_component_register(
    SRCS "main.c" "json_api.c" "traj_exec.c"
    INCLUDE_DIRS "."
    REQUIRES rs485_bus ezservo_protocol foward_kinematic inverse_kinematic json esp_driver_uart trajectory esp_timer
)
