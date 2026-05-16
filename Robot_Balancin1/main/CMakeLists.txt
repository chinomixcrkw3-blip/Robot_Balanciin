idf_component_register(SRCS "control_balancin.c" "mpu6050.c" "motores.c" "Robot_Balancin1.c"
                    INCLUDE_DIRS "."
                    REQUIRES driver esp_timer)
