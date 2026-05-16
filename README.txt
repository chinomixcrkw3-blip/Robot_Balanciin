ROBOT BALANCÍN CON ESP32-S3 + MPU6050 + L298N
=============================================

Descripción
-----------
Este proyecto implementa un robot balancín de 2 ruedas usando un ESP32-S3, un sensor MPU6050 y un puente H L298N.
El robot utiliza el ángulo PITCH del MPU6050 para mantener el equilibrio y controlar ambos motores DC.

Actualmente esta versión utiliza:
- 1 solo ESP32-S3
- MPU6050 por I2C
- 2 motorreductores DC
- L298N para manejo de motores
- control PID básico mejorado con:
  - zona muerta
  - rampa de salida
  - límite de seguridad por ángulo
  - integración con dt

Componentes
-----------
- ESP32-S3
- MPU6050
- Puente H L298N
- 2 micromotorreductores DC
- 2 llantas
- fuente o batería para motores
- cables jumper

Estructura del proyecto
-----------------------
main/
├── CMakeLists.txt
├── Robot_Balancin1.c
├── mpu6050.c
├── mpu6050.h
├── motores.c
├── motores.h
├── control_balancin.c
└── control_balancin.h

Conexiones físicas
------------------

1) MPU6050 -> ESP32-S3
- VCC  -> 3.3V
- GND  -> GND
- SDA  -> GPIO8
- SCL  -> GPIO9
- AD0  -> GND

Nota:
Con AD0 a GND, la dirección I2C del MPU6050 es 0x68.

2) L298N -> ESP32-S3

Motor izquierdo:
- ENA -> GPIO4
- IN1 -> GPIO5
- IN2 -> GPIO6

Motor derecho:
- ENB -> GPIO7
- IN3 -> GPIO15
- IN4 -> GPIO16

3) Motores -> L298N
- Motor izquierdo -> OUT1 y OUT2
- Motor derecho   -> OUT3 y OUT4

4) Alimentación
- GND del ESP32-S3 conectado al GND del L298N
- GND de la batería de motores también al mismo GND común
- Alimentación de motores al L298N
- NO alimentar los motores directamente desde el ESP32

Importante:
Todos los GND deben estar en común.

Cómo compilar y cargar
----------------------
1. Abrir el proyecto en ESP-IDF
2. Seleccionar el target correcto:
   idf.py set-target esp32s3

3. Compilar:
   idf.py build

4. Flashear:
   idf.py flash

5. Abrir monitor serial:
   idf.py monitor

Dónde cambiar las ganancias KP, KI y KD
---------------------------------------
Las constantes principales del control se configuran en:

Archivo:
main/Robot_Balancin1.c

Bloque:
control_balancin_config_t config = {
    .kp = 26.0f,
    .ki = 0.0f,
    .kd = 1.8f,
    ...
};

Ahí puedes cambiar:
- kp
- ki
- kd

Ejemplo:
.kp = 28.0f,
.ki = 0.0f,
.kd = 2.2f,

Qué hace cada parámetro
-----------------------
KP:
Corrige el error del ángulo.
- Si está muy bajo, el robot responde lento y se cae.
- Si está muy alto, el robot oscila demasiado.

KI:
Corrige errores pequeños sostenidos en el tiempo.
- Se recomienda empezar con 0.0
- Cuando el robot ya casi se estabiliza, se puede probar con un valor pequeño.

KD:
Ayuda a amortiguar el movimiento usando la velocidad angular.
- Si está muy bajo, el robot rebota o se pasa del punto.
- Si está muy alto, el sistema se vuelve torpe o demasiado frenado.

Otras configuraciones importantes
---------------------------------

1) Setpoint de balance
Archivo:
main/Robot_Balancin1.c

Parámetro:
.setpoint_pitch_deg = 0.0f,

Explicación:
Es el ángulo objetivo de equilibrio.
En la práctica puede que el robot no se estabilice exactamente en 0.0°.
Puedes probar valores como:
- -1.0
- 0.5
- 1.2

Ejemplo:
.setpoint_pitch_deg = 0.8f,

2) Límite de seguridad por ángulo
Archivo:
main/Robot_Balancin1.c

Parámetro:
.angulo_max_seguro_deg = 25.0f,

Explicación:
Si el robot se inclina más que ese valor, el control se desactiva y los motores se detienen.
Sirve para evitar que el robot salga disparado cuando ya se cayó.

3) PWM mínimo
Archivo:
main/Robot_Balancin1.c

Parámetro:
.pwm_minimo = 220,

Explicación:
Es el PWM mínimo real con el que el motor empieza a moverse.
Si el valor es muy bajo, el motor no responde.
Si es muy alto, el control puede volverse brusco.

4) PWM máximo
Archivo:
main/Robot_Balancin1.c

Parámetro:
.pwm_maximo = 1023,

Explicación:
Es el máximo PWM permitido hacia el motor.
En resolución de 10 bits, 1023 es el valor máximo.

5) Límite de salida del controlador
Archivo:
main/Robot_Balancin1.c

Parámetro:
.limite_salida = 1023.0f,

Explicación:
Es el límite matemático de la salida del control antes de convertirla a PWM.

6) Límite integral
Archivo:
main/Robot_Balancin1.c

Parámetro:
.limite_integral = 20.0f,

Explicación:
Evita que la integral crezca demasiado y cause inestabilidad.

7) Zona muerta de salida
Archivo:
main/Robot_Balancin1.c

Parámetro:
.salida_muerta = 25.0f,

Explicación:
Si la salida del controlador es muy pequeña, manda 0 al motor en vez de un empuje débil.
Esto ayuda a evitar vibración o correcciones inútiles cerca del punto de equilibrio.

8) Invertir salida del control
Archivo:
main/Robot_Balancin1.c

Parámetro:
.invertir_salida = false,

Explicación:
Si el robot al inclinarse hacia adelante corrige en el sentido incorrecto, cambia a:
.invertir_salida = true,

Cómo invertir el sentido de un motor
------------------------------------
Si un motor gira al revés respecto al otro, modifica esto en:

Archivo:
main/motores.c

#define INVERTIR_MOTOR_IZQ  0
#define INVERTIR_MOTOR_DER  0

Cambia 0 por 1 en el motor que necesites invertir.

Ejemplo:
#define INVERTIR_MOTOR_IZQ  1

Frecuencia PWM
--------------
Archivo:
main/motores.c

#define PWM_FRECUENCIA_HZ   20000

Explicación:
La frecuencia PWM está configurada a 20 kHz.

Resolución PWM
--------------
Archivo:
main/motores.c

#define PWM_RESOLUCION      LEDC_TIMER_10_BIT

Explicación:
Esto da un rango de PWM de 0 a 1023.

Ángulo utilizado para el control
--------------------------------
Este proyecto usa:
- PITCH

Es decir, el ángulo que cambia cuando el robot se inclina hacia adelante o hacia atrás.

Recomendaciones de ajuste
-------------------------
1. Empezar con:
- KI = 0.0
- ajustar primero KP y KD

2. Si el robot responde lento:
- subir KP

3. Si el robot oscila demasiado:
- subir KD
- o bajar KP

4. Si el robot no logra mover los motores:
- subir pwm_minimo

5. Si el robot corrige en sentido equivocado:
- cambiar invertir_salida a true
- o revisar el sentido de los motores

Valores de arranque sugeridos
-----------------------------
.kp = 26.0f
.ki = 0.0f
.kd = 1.8f
.setpoint_pitch_deg = 0.0f
.pwm_minimo = 220
.pwm_maximo = 1023
.salida_muerta = 25.0f
.angulo_max_seguro_deg = 25.0f

Notas importantes
-----------------
- El L298N funciona para pruebas, pero no es el mejor driver para un robot balancín pequeño.
- Si el robot sigue siendo difícil de estabilizar, un TB6612FNG puede dar mejor respuesta.
- El MPU6050 debe estar firmemente sujeto al chasis.
- La batería y la distribución de masa afectan mucho el setpoint real.
- Es recomendable hacer pruebas sosteniendo el robot con la mano antes de dejarlo libre.
