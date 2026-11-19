idf_component_register(
    SRCS
        "ezservo_checksum.c"
        "ezservo_frame.c"
        "ezservo_transport.c"
        "ezservo_servo.c"
        "ezservo_motion.c"
        "ezservo_status.c"
        "ezservo_param.c"
    INCLUDE_DIRS "include"
    REQUIRES rs485_bus esp_timer log
)