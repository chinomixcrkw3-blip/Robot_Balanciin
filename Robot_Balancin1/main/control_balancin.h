#ifndef CONTROL_BALANCIN_H
#define CONTROL_BALANCIN_H

#include <stdbool.h>
#include "mpu6050.h"

typedef struct
{
    float kp;
    float ki;
    float kd;

    float setpoint_pitch_deg;

    float limite_integral;
    float limite_salida;

    float angulo_max_seguro_deg;

    int pwm_minimo;
    int pwm_maximo;

    float salida_muerta;

    bool invertir_salida;
} control_balancin_config_t;

typedef struct
{
    float error;
    float integral;
    float derivada;
    float salida_pid;
    int salida_pwm;
    bool habilitado;
} control_balancin_estado_t;

void control_balancin_iniciar(const control_balancin_config_t *config);
void control_balancin_reiniciar(void);

bool control_balancin_actualizar(const mpu6050_datos_t *imu,
                                 float dt_s,
                                 int *velocidad_izq,
                                 int *velocidad_der);

void control_balancin_obtener_estado(control_balancin_estado_t *estado);

void control_balancin_establecer_parametros(float kp, float ki, float kd, float setpoint_pitch_deg);
void control_balancin_establecer_habilitado(bool habilitado);
bool control_balancin_habilitado(void);

#endif