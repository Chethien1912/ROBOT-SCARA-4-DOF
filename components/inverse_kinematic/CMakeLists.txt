idf_component_register(
    SRCS "robot_ik.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_common foward_kinematic
)

target_link_libraries(${COMPONENT_LIB} PUBLIC m)