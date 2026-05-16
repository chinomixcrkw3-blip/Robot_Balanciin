#include "motores.h"

#include <stdlib.h>

#include "driver/gpio.h"
#include "driver/ledc.h"

// =====================================================
// PINES PARA L298N
// =====================================================

// Motor izquierdo
#define PIN_MOTOR_IZQ_EN    GPIO_NUM_4
#define PIN_MOTOR_IZQ_IN1   GPIO_NUM_5
#define PIN_MOTOR_IZQ_IN2   GPIO_NUM_6

// Motor derecho
#define PIN_MOTOR_DER_EN    GPIO_NUM_7
#define PIN_MOTOR_DER_IN3   GPIO_NUM_15
#define PIN_MOTOR_DER_IN4   GPIO_NUM_16

// Si un motor gira al revés, cambia 0 por 1
#define INVERTIR_MOTOR_IZQ  0 // <<
#define INVERTIR_MOTOR_DER  0 // <<

#define PWM_FRECUENCIA_HZ   20000
#define PWM_RESOLUCION      LEDC_TIMER_10_BIT

#define CANAL_PWM_IZQ       LEDC_CHANNEL_0
#define CANAL_PWM_DER       LEDC_CHANNEL_1
#define TIMER_PWM           LEDC_TIMER_0
#define MODO_PWM            LEDC_LOW_SPEED_MODE

static int limitar_pwm(int valor)
{
    if (valor > MOTORES_PWM_MAX) return MOTORES_PWM_MAX;
    if (valor < -MOTORES_PWM_MAX) return -MOTORES_PWM_MAX;
    return valor;
}

static void aplicar_direccion_motor_izq(int velocidad)
{
    if (velocidad > 0)
    {
        gpio_set_level(PIN_MOTOR_IZQ_IN1, 1);
        gpio_set_level(PIN_MOTOR_IZQ_IN2, 0);
    }
    else if (velocidad < 0)
    {
        gpio_set_level(PIN_MOTOR_IZQ_IN1, 0);
        gpio_set_level(PIN_MOTOR_IZQ_IN2, 1);
    }
    else
    {
        gpio_set_level(PIN_MOTOR_IZQ_IN1, 0);
        gpio_set_level(PIN_MOTOR_IZQ_IN2, 0);
    }
}

static void aplicar_direccion_motor_der(int velocidad)
{
    if (velocidad > 0)
    {
        gpio_set_level(PIN_MOTOR_DER_IN3, 1);
        gpio_set_level(PIN_MOTOR_DER_IN4, 0);
    }
    else if (velocidad < 0)
    {
        gpio_set_level(PIN_MOTOR_DER_IN3, 0);
        gpio_set_level(PIN_MOTOR_DER_IN4, 1);
    }
    else
    {
        gpio_set_level(PIN_MOTOR_DER_IN3, 0);
        gpio_set_level(PIN_MOTOR_DER_IN4, 0);
    }
}

esp_err_t motores_iniciar(void)
{
    gpio_config_t cfg_gpio = {
        .pin_bit_mask = (1ULL << PIN_MOTOR_IZQ_IN1) |
                        (1ULL << PIN_MOTOR_IZQ_IN2) |
                        (1ULL << PIN_MOTOR_DER_IN3) |
                        (1ULL << PIN_MOTOR_DER_IN4),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    esp_err_t err = gpio_config(&cfg_gpio);
    if (err != ESP_OK) return err;

    ledc_timer_config_t cfg_timer = {
        .speed_mode = MODO_PWM,
        .duty_resolution = PWM_RESOLUCION,
        .timer_num = TIMER_PWM,
        .freq_hz = PWM_FRECUENCIA_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };

    err = ledc_timer_config(&cfg_timer);
    if (err != ESP_OK) return err;

    ledc_channel_config_t cfg_canal_izq = {
        .gpio_num = PIN_MOTOR_IZQ_EN,
        .speed_mode = MODO_PWM,
        .channel = CANAL_PWM_IZQ,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = TIMER_PWM,
        .duty = 0,
        .hpoint = 0,
    };

    err = ledc_channel_config(&cfg_canal_izq);
    if (err != ESP_OK) return err;

    ledc_channel_config_t cfg_canal_der = {
        .gpio_num = PIN_MOTOR_DER_EN,
        .speed_mode = MODO_PWM,
        .channel = CANAL_PWM_DER,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = TIMER_PWM,
        .duty = 0,
        .hpoint = 0,
    };

    err = ledc_channel_config(&cfg_canal_der);
    if (err != ESP_OK) return err;

    motores_detener();
    return ESP_OK;
}

void motores_establecer(int velocidad_izq, int velocidad_der)
{
    velocidad_izq = limitar_pwm(velocidad_izq);
    velocidad_der = limitar_pwm(velocidad_der);

    if (INVERTIR_MOTOR_IZQ)
    {
        velocidad_izq = -velocidad_izq;
    }

    if (INVERTIR_MOTOR_DER)
    {
        velocidad_der = -velocidad_der;
    }

    aplicar_direccion_motor_izq(velocidad_izq);
    aplicar_direccion_motor_der(velocidad_der);

    int duty_izq = abs(velocidad_izq);
    int duty_der = abs(velocidad_der);

    ledc_set_duty(MODO_PWM, CANAL_PWM_IZQ, duty_izq);
    ledc_update_duty(MODO_PWM, CANAL_PWM_IZQ);

    ledc_set_duty(MODO_PWM, CANAL_PWM_DER, duty_der);
    ledc_update_duty(MODO_PWM, CANAL_PWM_DER);
}

void motores_detener(void)
{
    gpio_set_level(PIN_MOTOR_IZQ_IN1, 0);
    gpio_set_level(PIN_MOTOR_IZQ_IN2, 0);
    gpio_set_level(PIN_MOTOR_DER_IN3, 0);
    gpio_set_level(PIN_MOTOR_DER_IN4, 0);

    ledc_set_duty(MODO_PWM, CANAL_PWM_IZQ, 0);
    ledc_update_duty(MODO_PWM, CANAL_PWM_IZQ);

    ledc_set_duty(MODO_PWM, CANAL_PWM_DER, 0);
    ledc_update_duty(MODO_PWM, CANAL_PWM_DER);
}