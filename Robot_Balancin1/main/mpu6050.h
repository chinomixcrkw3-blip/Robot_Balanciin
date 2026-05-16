#ifndef MPU6050_H
#define MPU6050_H

#include "esp_err.h"

typedef struct
{
    float roll;
    float pitch;
    float yaw;

    float gx_dps;
    float gy_dps;
    float gz_dps;

    float ax_g;
    float ay_g;
    float az_g;
} mpu6050_datos_t;

esp_err_t mpu6050_iniciar(void);
esp_err_t mpu6050_actualizar(void);
void mpu6050_obtener_datos(mpu6050_datos_t *datos);

#endif