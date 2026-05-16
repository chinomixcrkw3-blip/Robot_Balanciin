#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "mpu6050.h"
#include "motores.h"
#include "control_balancin.h"

static const char *TAG = "ROBOT_MAIN";

void app_main(void)
{
    ESP_ERROR_CHECK(mpu6050_iniciar());
    ESP_ERROR_CHECK(motores_iniciar());

    control_balancin_config_t config = {
        .kp = 26.0f,
        .ki = 0.0f,
        .kd = 1.8f,

        .setpoint_pitch_deg = 0.0f,

        .limite_integral = 20.0f,
        .limite_salida = 1023.0f,

        .angulo_max_seguro_deg = 25.0f,

        .pwm_minimo = 220,
        .pwm_maximo = 1023,

        .salida_muerta = 25.0f,

        .invertir_salida = false,
    };

    control_balancin_iniciar(&config);

    control_balancin_establecer_habilitado(true);
    motores_detener();

    mpu6050_datos_t imu = {0};
    control_balancin_estado_t estado = {0};

    int64_t t_loop_anterior_us = esp_timer_get_time();
    int contador_log = 0;

    ESP_LOGI(TAG, "Robot balancin iniciado");

    while (1)
    {
        int64_t t_loop_actual_us = esp_timer_get_time();
        float dt_s = (float)(t_loop_actual_us - t_loop_anterior_us) / 1000000.0f;
        t_loop_anterior_us = t_loop_actual_us;

        if (dt_s <= 0.0f || dt_s > 0.05f)
        {
            dt_s = 0.002f;
        }

        esp_err_t err = mpu6050_actualizar();
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "Error MPU6050: %s", esp_err_to_name(err));
            motores_detener();
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        mpu6050_obtener_datos(&imu);

        int vel_izq = 0;
        int vel_der = 0;

        bool control_activo = control_balancin_actualizar(&imu, dt_s, &vel_izq, &vel_der);

        if (control_activo)
        {
            motores_establecer(vel_izq, vel_der);
        }
        else
        {
            motores_detener();
        }

        control_balancin_obtener_estado(&estado);

        contador_log++;
        if (contador_log >= 250)
        {
            contador_log = 0;

            printf("pitch=%.2f gy=%.2f sp=%.2f kp=%.2f ki=%.3f kd=%.2f pwm=%d en=%d dt=%.4f\n",
                   imu.pitch,
                   imu.gy_dps,
                   config.setpoint_pitch_deg,
                   config.kp,
                   config.ki,
                   config.kd,
                   estado.salida_pwm,
                   control_balancin_habilitado() ? 1 : 0,
                   dt_s);
        }
    }
}