idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES rs485_bus ezservo_protocol foward_kinematic inverse_kinematic trajectory traj_exec esp_driver_uart
)
