idf_component_register(
    SRCS "traj.c"
    INCLUDE_DIRS "include"
    REQUIRES foward_kinematic inverse_kinematic
)