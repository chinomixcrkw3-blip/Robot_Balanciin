#include "control_balancin.h"

#include <string.h>
#include <math.h>

typedef struct
{
    control_balancin_config_t config;
    control_balancin_estado_t estado;
    bool habilitado_externo;
} control_balancin_interno_t;

static control_balancin_interno_t ctrl = {0};

static float limitar_float(float valor, float minimo, float maximo)
{
    if (valor < minimo) return minimo;
    if (valor > maximo) return maximo;
    return valor;
}

static int limitar_int(int valor, int minimo, int maximo)
{
    if (valor < minimo) return minimo;
    if (valor > maximo) return maximo;
    return valor;
}

static void resetear_estado(void)
{
    ctrl.estado.error = 0.0f;
    ctrl.estado.integral = 0.0f;
    ctrl.estado.derivada = 0.0f;
    ctrl.estado.salida_pid = 0.0f;
    ctrl.estado.salida_pwm = 0;
    ctrl.estado.habilitado = false;
}

static int convertir_salida_a_pwm(float salida)
{
    float ua = fabsf(salida);

    if (ua <= ctrl.config.salida_muerta)
    {
        return 0;
    }

    float rango_control = ctrl.config.limite_salida - ctrl.config.salida_muerta;
    if (rango_control <= 1e-6f)
    {
        return 0;
    }

    float pwm_f = (float)ctrl.config.pwm_minimo +
                  ((ua - ctrl.config.salida_muerta) *
                  ((float)(ctrl.config.pwm_maximo - ctrl.config.pwm_minimo)) /
                  rango_control);

    if (pwm_f < (float)ctrl.config.pwm_minimo)
    {
        pwm_f = (float)ctrl.config.pwm_minimo;
    }

    if (pwm_f > (float)ctrl.config.pwm_maximo)
    {
        pwm_f = (float)ctrl.config.pwm_maximo;
    }

    int pwm = (int)(pwm_f + 0.5f);

    if (salida < 0.0f)
    {
        pwm = -pwm;
    }

    return limitar_int(pwm, -ctrl.config.pwm_maximo, ctrl.config.pwm_maximo);
}

void control_balancin_iniciar(const control_balancin_config_t *config)
{
    if (config != NULL)
    {
        memcpy(&ctrl.config, config, sizeof(control_balancin_config_t));
    }

    ctrl.habilitado_externo = false;
    resetear_estado();
}

void control_balancin_reiniciar(void)
{
    resetear_estado();
}

void control_balancin_establecer_parametros(float kp, float ki, float kd, float setpoint_pitch_deg)
{
    ctrl.config.kp = kp;
    ctrl.config.ki = ki;
    ctrl.config.kd = kd;
    ctrl.config.setpoint_pitch_deg = setpoint_pitch_deg;
}

void control_balancin_establecer_habilitado(bool habilitado)
{
    if (ctrl.habilitado_externo != habilitado)
    {
        ctrl.habilitado_externo = habilitado;
        resetear_estado();
    }
}

bool control_balancin_habilitado(void)
{
    return ctrl.habilitado_externo;
}

bool control_balancin_actualizar(const mpu6050_datos_t *imu,
                                 float dt_s,
                                 int *velocidad_izq,
                                 int *velocidad_der)
{
    if (imu == NULL || velocidad_izq == NULL || velocidad_der == NULL)
    {
        return false;
    }

    if (dt_s <= 0.0f || dt_s > 0.05f)
    {
        dt_s = 0.002f;
    }

    if (!ctrl.habilitado_externo)
    {
        resetear_estado();
        *velocidad_izq = 0;
        *velocidad_der = 0;
        return false;
    }

    float pitch = imu->pitch;
    float velocidad_pitch_dps = imu->gy_dps;

    if (fabsf(pitch) > ctrl.config.angulo_max_seguro_deg)
    {
        resetear_estado();
        *velocidad_izq = 0;
        *velocidad_der = 0;
        return false;
    }

    ctrl.estado.habilitado = true;

    float error = ctrl.config.setpoint_pitch_deg - pitch;

    ctrl.estado.integral += error * dt_s;
    ctrl.estado.integral = limitar_float(ctrl.estado.integral,
                                         -ctrl.config.limite_integral,
                                          ctrl.config.limite_integral);

    float derivada = -velocidad_pitch_dps;

    float salida = (ctrl.config.kp * error) +
                   (ctrl.config.ki * ctrl.estado.integral) +
                   (ctrl.config.kd * derivada);

    salida = limitar_float(salida,
                           -ctrl.config.limite_salida,
                            ctrl.config.limite_salida);

    if (ctrl.config.invertir_salida)
    {
        salida = -salida;
    }

    int pwm = convertir_salida_a_pwm(salida);

    *velocidad_izq = pwm;
    *velocidad_der = pwm;

    ctrl.estado.error = error;
    ctrl.estado.derivada = derivada;
    ctrl.estado.salida_pid = salida;
    ctrl.estado.salida_pwm = pwm;

    return true;
}

void control_balancin_obtener_estado(control_balancin_estado_t *estado)
{
    if (estado == NULL) return;
    memcpy(estado, &ctrl.estado, sizeof(control_balancin_estado_t));
}