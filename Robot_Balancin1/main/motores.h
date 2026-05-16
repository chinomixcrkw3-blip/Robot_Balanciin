#ifndef MOTORES_H
#define MOTORES_H

#include "esp_err.h"

#define MOTORES_PWM_MAX     1023
#define MOTORES_PWM_MIN     0

esp_err_t motores_iniciar(void);
void motores_establecer(int velocidad_izq, int velocidad_der);
void motores_detener(void);

#endif