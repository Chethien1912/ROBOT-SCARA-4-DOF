idf_component_register(
    SRCS "traj.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_common foward_kinematic inverse_kinematic
)

target_link_libraries(${COMPONENT_LIB} PUBLIC m)
