#include "mpu6050.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"

#include "driver/i2c_master.h"

// =====================================================
// CONFIGURACIÓN GENERAL
// =====================================================

#define I2C_PORT                I2C_NUM_0
#define PIN_I2C_SDA             GPIO_NUM_8
#define PIN_I2C_SCL             GPIO_NUM_9
#define I2C_FREQ_HZ             400000

#define MPU6050_ADDR            0x68
#define MUESTREO_US             2000   // 500 Hz

#define RAD_A_DEG               (57.2957795131f)
#define DEG_A_RAD               (0.01745329252f)

// Sensibilidades
#define ACCEL_SENS_2G           16384.0f
#define GYRO_SENS_250DPS        131.0f

// Ganancias del filtro Mahony
#define MAHONY_KP               2.5f
#define MAHONY_KI               0.05f

// Validez del acelerómetro
#define ACC_NORMA_MIN_G         0.75f
#define ACC_NORMA_MAX_G         1.25f

static const char *TAG = "MPU6050";

// =====================================================
// REGISTROS MPU6050
// =====================================================

#define REG_SMPLRT_DIV          0x19
#define REG_CONFIG              0x1A
#define REG_GYRO_CONFIG         0x1B
#define REG_ACCEL_CONFIG        0x1C
#define REG_ACCEL_XOUT_H        0x3B
#define REG_PWR_MGMT_1          0x6B
#define REG_PWR_MGMT_2          0x6C
#define REG_WHO_AM_I            0x75

// =====================================================
// ESTRUCTURAS INTERNAS
// =====================================================

typedef struct
{
    int16_t ax;
    int16_t ay;
    int16_t az;
    int16_t temp;
    int16_t gx;
    int16_t gy;
    int16_t gz;
} imu_crudo_t;

typedef struct
{
    float x;
    float y;
    float z;
} vec3_t;

typedef struct
{
    float w;
    float x;
    float y;
    float z;
} quat_t;

// =====================================================
// VARIABLES GLOBALES
// =====================================================

static i2c_master_bus_handle_t bus_i2c = NULL;
static i2c_master_dev_handle_t dev_mpu = NULL;

static quat_t q = {1.0f, 0.0f, 0.0f, 0.0f};
static vec3_t sesgo_gyro_dps = {0.0f, 0.0f, 0.0f};
static vec3_t integral_error = {0.0f, 0.0f, 0.0f};

static mpu6050_datos_t datos_actuales = {0};

static int64_t t_anterior_us = 0;
static int64_t t_siguiente_us = 0;

// =====================================================
// UTILIDADES
// =====================================================

static inline float limitar(float valor, float minimo, float maximo)
{
    if (valor < minimo) return minimo;
    if (valor > maximo) return maximo;
    return valor;
}

static void normalizar_quaternion(quat_t *qq)
{
    float norma = sqrtf(qq->w * qq->w +
                        qq->x * qq->x +
                        qq->y * qq->y +
                        qq->z * qq->z);

    if (norma <= 0.0f)
    {
        qq->w = 1.0f;
        qq->x = 0.0f;
        qq->y = 0.0f;
        qq->z = 0.0f;
        return;
    }

    float inv = 1.0f / norma;
    qq->w *= inv;
    qq->x *= inv;
    qq->y *= inv;
    qq->z *= inv;
}

static quat_t euler_a_quaternion(float roll, float pitch, float yaw)
{
    quat_t qq;

    float cr = cosf(roll * 0.5f);
    float sr = sinf(roll * 0.5f);
    float cp = cosf(pitch * 0.5f);
    float sp = sinf(pitch * 0.5f);
    float cy = cosf(yaw * 0.5f);
    float sy = sinf(yaw * 0.5f);

    qq.w = cr * cp * cy + sr * sp * sy;
    qq.x = sr * cp * cy - cr * sp * sy;
    qq.y = cr * sp * cy + sr * cp * sy;
    qq.z = cr * cp * sy - sr * sp * cy;

    normalizar_quaternion(&qq);
    return qq;
}

static void quaternion_a_euler_deg(const quat_t *qq, float *roll_deg, float *pitch_deg, float *yaw_deg)
{
    float sinr_cosp = 2.0f * (qq->w * qq->x + qq->y * qq->z);
    float cosr_cosp = 1.0f - 2.0f * (qq->x * qq->x + qq->y * qq->y);
    float roll = atan2f(sinr_cosp, cosr_cosp);

    float sinp = 2.0f * (qq->w * qq->y - qq->z * qq->x);
    sinp = limitar(sinp, -1.0f, 1.0f);
    float pitch = asinf(sinp);

    float siny_cosp = 2.0f * (qq->w * qq->z + qq->x * qq->y);
    float cosy_cosp = 1.0f - 2.0f * (qq->y * qq->y + qq->z * qq->z);
    float yaw = atan2f(siny_cosp, cosy_cosp);

    *roll_deg  = roll  * RAD_A_DEG;
    *pitch_deg = pitch * RAD_A_DEG;
    *yaw_deg   = yaw   * RAD_A_DEG;
}

// =====================================================
// I2C + MPU6050
// =====================================================

static esp_err_t mpu_escribir_reg(uint8_t reg, uint8_t valor)
{
    uint8_t datos[2] = {reg, valor};
    return i2c_master_transmit(dev_mpu, datos, sizeof(datos), -1);
}

static esp_err_t mpu_leer_regs(uint8_t reg, uint8_t *buffer, size_t len)
{
    return i2c_master_transmit_receive(dev_mpu, &reg, 1, buffer, len, -1);
}

static esp_err_t mpu_leer_crudo(imu_crudo_t *m)
{
    uint8_t datos[14];
    esp_err_t err = mpu_leer_regs(REG_ACCEL_XOUT_H, datos, sizeof(datos));
    if (err != ESP_OK)
    {
        return err;
    }

    m->ax   = (int16_t)((datos[0]  << 8) | datos[1]);
    m->ay   = (int16_t)((datos[2]  << 8) | datos[3]);
    m->az   = (int16_t)((datos[4]  << 8) | datos[5]);
    m->temp = (int16_t)((datos[6]  << 8) | datos[7]);
    m->gx   = (int16_t)((datos[8]  << 8) | datos[9]);
    m->gy   = (int16_t)((datos[10] << 8) | datos[11]);
    m->gz   = (int16_t)((datos[12] << 8) | datos[13]);

    return ESP_OK;
}

static esp_err_t iniciar_i2c(void)
{
    i2c_master_bus_config_t cfg_bus = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_PORT,
        .scl_io_num = PIN_I2C_SCL,
        .sda_io_num = PIN_I2C_SDA,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t err = i2c_new_master_bus(&cfg_bus, &bus_i2c);
    if (err != ESP_OK) return err;

    i2c_device_config_t cfg_dev = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_ADDR,
        .scl_speed_hz = I2C_FREQ_HZ,
    };

    err = i2c_master_bus_add_device(bus_i2c, &cfg_dev, &dev_mpu);
    return err;
}

static esp_err_t iniciar_mpu6050(void)
{
    uint8_t who = 0;
    esp_err_t err;

    err = mpu_leer_regs(REG_WHO_AM_I, &who, 1);
    if (err != ESP_OK) return err;

    ESP_LOGI(TAG, "WHO_AM_I = 0x%02X", who);

    err = mpu_escribir_reg(REG_PWR_MGMT_1, 0x80);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(100));

    err = mpu_escribir_reg(REG_PWR_MGMT_1, 0x01);
    if (err != ESP_OK) return err;

    err = mpu_escribir_reg(REG_PWR_MGMT_2, 0x00);
    if (err != ESP_OK) return err;

    // DLPF = 2
    err = mpu_escribir_reg(REG_CONFIG, 0x02);
    if (err != ESP_OK) return err;

    // 1 kHz / (1 + 1) = 500 Hz
    err = mpu_escribir_reg(REG_SMPLRT_DIV, 0x01);
    if (err != ESP_OK) return err;

    err = mpu_escribir_reg(REG_GYRO_CONFIG, 0x00);
    if (err != ESP_OK) return err;

    err = mpu_escribir_reg(REG_ACCEL_CONFIG, 0x00);
    if (err != ESP_OK) return err;

    vTaskDelay(pdMS_TO_TICKS(100));
    return ESP_OK;
}

// =====================================================
// CALIBRACIÓN
// =====================================================

static esp_err_t calibrar_gyro_e_inicializar_actitud(void)
{
    const int muestras = 600;

    double suma_gx = 0.0;
    double suma_gy = 0.0;
    double suma_gz = 0.0;

    double suma_ax = 0.0;
    double suma_ay = 0.0;
    double suma_az = 0.0;

    imu_crudo_t m;
    esp_err_t err;

    ESP_LOGI(TAG, "Calibrando... deja el sensor completamente quieto.");
    vTaskDelay(pdMS_TO_TICKS(1000));

    for (int i = 0; i < muestras; i++)
    {
        err = mpu_leer_crudo(&m);
        if (err != ESP_OK) return err;

        suma_gx += ((float)m.gx / GYRO_SENS_250DPS);
        suma_gy += ((float)m.gy / GYRO_SENS_250DPS);
        suma_gz += ((float)m.gz / GYRO_SENS_250DPS);

        suma_ax += ((float)m.ax / ACCEL_SENS_2G);
        suma_ay += ((float)m.ay / ACCEL_SENS_2G);
        suma_az += ((float)m.az / ACCEL_SENS_2G);

        esp_rom_delay_us(5000);
    }

    sesgo_gyro_dps.x = (float)(suma_gx / muestras);
    sesgo_gyro_dps.y = (float)(suma_gy / muestras);
    sesgo_gyro_dps.z = (float)(suma_gz / muestras);

    float ax = (float)(suma_ax / muestras);
    float ay = (float)(suma_ay / muestras);
    float az = (float)(suma_az / muestras);

    float roll0  = atan2f(ay, az);
    float pitch0 = atan2f(-ax, sqrtf(ay * ay + az * az));
    float yaw0   = 0.0f;

    q = euler_a_quaternion(roll0, pitch0, yaw0);

    ESP_LOGI(TAG, "Sesgo gyro [dps] -> X: %.4f  Y: %.4f  Z: %.4f",
             sesgo_gyro_dps.x, sesgo_gyro_dps.y, sesgo_gyro_dps.z);

    ESP_LOGI(TAG, "Actitud inicial -> roll: %.2f  pitch: %.2f",
             roll0 * RAD_A_DEG, pitch0 * RAD_A_DEG);

    return ESP_OK;
}

// =====================================================
// FILTRO MAHONY
// =====================================================

static void actualizar_mahony(float gx, float gy, float gz,
                              float ax, float ay, float az,
                              float dt)
{
    bool accel_valido = false;
    float norma_a = sqrtf(ax * ax + ay * ay + az * az);

    if (norma_a > 1e-6f &&
        norma_a > ACC_NORMA_MIN_G &&
        norma_a < ACC_NORMA_MAX_G)
    {
        float inv = 1.0f / norma_a;
        ax *= inv;
        ay *= inv;
        az *= inv;
        accel_valido = true;
    }

    if (accel_valido)
    {
        float vx = 2.0f * (q.x * q.z - q.w * q.y);
        float vy = 2.0f * (q.w * q.x + q.y * q.z);
        float vz = q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z;

        float ex = (ay * vz - az * vy);
        float ey = (az * vx - ax * vz);
        float ez = (ax * vy - ay * vx);

        integral_error.x += MAHONY_KI * ex * dt;
        integral_error.y += MAHONY_KI * ey * dt;
        integral_error.z += MAHONY_KI * ez * dt;

        integral_error.x = limitar(integral_error.x, -0.5f, 0.5f);
        integral_error.y = limitar(integral_error.y, -0.5f, 0.5f);
        integral_error.z = limitar(integral_error.z, -0.5f, 0.5f);

        gx += MAHONY_KP * ex + integral_error.x;
        gy += MAHONY_KP * ey + integral_error.y;
        gz += MAHONY_KP * ez + integral_error.z;
    }

    float mitad_dt = 0.5f * dt;

    float qw = q.w;
    float qx = q.x;
    float qy = q.y;
    float qz = q.z;

    q.w += (-qx * gx - qy * gy - qz * gz) * mitad_dt;
    q.x += ( qw * gx + qy * gz - qz * gy) * mitad_dt;
    q.y += ( qw * gy - qx * gz + qz * gx) * mitad_dt;
    q.z += ( qw * gz + qx * gy - qy * gx) * mitad_dt;

    normalizar_quaternion(&q);
}


esp_err_t mpu6050_iniciar(void)
{
    esp_err_t err;

    err = iniciar_i2c();
    if (err != ESP_OK) return err;

    err = iniciar_mpu6050();
    if (err != ESP_OK) return err;

    err = calibrar_gyro_e_inicializar_actitud();
    if (err != ESP_OK) return err;

    t_anterior_us = esp_timer_get_time();
    t_siguiente_us = t_anterior_us + MUESTREO_US;

    return ESP_OK;
}

esp_err_t mpu6050_actualizar(void)
{
    imu_crudo_t m;
    esp_err_t err;

    int64_t t_actual = esp_timer_get_time();
    float dt = (float)(t_actual - t_anterior_us) / 1000000.0f;
    t_anterior_us = t_actual;

    if (dt <= 0.0f || dt > 0.05f)
    {
        dt = (float)MUESTREO_US / 1000000.0f;
    }

    err = mpu_leer_crudo(&m);
    if (err != ESP_OK)
    {
        return err;
    }

    float ax = (float)m.ax / ACCEL_SENS_2G;
    float ay = (float)m.ay / ACCEL_SENS_2G;
    float az = (float)m.az / ACCEL_SENS_2G;

    float gx_dps = ((float)m.gx / GYRO_SENS_250DPS) - sesgo_gyro_dps.x;
    float gy_dps = ((float)m.gy / GYRO_SENS_250DPS) - sesgo_gyro_dps.y;
    float gz_dps = ((float)m.gz / GYRO_SENS_250DPS) - sesgo_gyro_dps.z;

    float gx = gx_dps * DEG_A_RAD;
    float gy = gy_dps * DEG_A_RAD;
    float gz = gz_dps * DEG_A_RAD;

    actualizar_mahony(gx, gy, gz, ax, ay, az, dt);

    quaternion_a_euler_deg(&q,
                           &datos_actuales.roll,
                           &datos_actuales.pitch,
                           &datos_actuales.yaw);

    datos_actuales.gx_dps = gx_dps;
    datos_actuales.gy_dps = gy_dps;
    datos_actuales.gz_dps = gz_dps;

    datos_actuales.ax_g = ax;
    datos_actuales.ay_g = ay;
    datos_actuales.az_g = az;

    int64_t espera = t_siguiente_us - esp_timer_get_time();
    if (espera > 0)
    {
        esp_rom_delay_us((uint32_t)espera);
        t_siguiente_us += MUESTREO_US;
    }
    else
    {
        t_siguiente_us = esp_timer_get_time() + MUESTREO_US;
    }

    return ESP_OK;
}

void mpu6050_obtener_datos(mpu6050_datos_t *datos)
{
    if (datos == NULL) return;
    memcpy(datos, &datos_actuales, sizeof(mpu6050_datos_t));
}