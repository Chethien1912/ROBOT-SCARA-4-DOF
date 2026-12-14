idf_component_register(
    SRCS "traj_exec.c"
    INCLUDE_DIRS "include"
    REQUIRES trajectory foward_kinematic inverse_kinematic
    PRIV_REQUIRES ezservo_protocol esp_timer log freertos
)
