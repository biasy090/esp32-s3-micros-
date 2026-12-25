#include "imu_hal.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/i2c.h"

#define TAG "IMU_HAL"

//==================== 硬件引脚与 I2C 配置 ====================
#define I2C_MASTER_NUM      I2C_NUM_0
#define I2C_SDA_PIN         GPIO_NUM_40
#define I2C_SCL_PIN         GPIO_NUM_39
#define I2C_FREQ_HZ         400000
#define I2C_TIMEOUT_MS      50

//==================== ICM42670P 地址与身份 ====================
#define ICM_ADDR            0x68
#define ICM_WHO_AM_I_REG    0x75
#define ICM_WHO_AM_I_VAL    0x67

//==================== 寄存器（User Bank 0，按数据手册）====================
#define REG_PWR_MGMT0       0x1F
#define REG_GYRO_CONFIG0    0x20
#define REG_ACCEL_CONFIG0   0x21
#define REG_DATA_START      0x0B    // ACCEL_DATA_X1，陀螺数据在 0x11

// FS_SEL 位于 bit6:5，ODR 位于 bit3:0
#define ACCEL_FS_4G         0x02    // 00=±16g 01=±8g 10=±4g 11=±2g
#define GYRO_FS_2000DPS     0x00    // 00=±2000 01=±1000 10=±500 11=±250 dps
#define ODR_400HZ           0x07    // 0101=1600 0110=800 0111=400 1000=200 1001=100

#define ACCEL_SCALE         (4.0f / 32768.0f)
#define GYRO_SCALE          (2000.0f / 32768.0f)

//==================== 安装朝向（芯片坐标 → 车体坐标）====================
// 车体坐标系统一定义为：x 向前、y 向左、z 向上（右手系）
// 旋转角 IMU_MOUNT_ROT_Z_DEG 定义在 imu_hal.h

static void rot_z_to_body(float *x, float *y)
{
#if IMU_MOUNT_ROT_Z_DEG == 0
    (void)x; (void)y;
#elif IMU_MOUNT_ROT_Z_DEG == 90
    float bx = -*y;
    float by = *x;
    *x = bx; *y = by;
#elif IMU_MOUNT_ROT_Z_DEG == 180
    *x = -*x; *y = -*y;
#elif IMU_MOUNT_ROT_Z_DEG == 270
    float bx = *y;
    float by = -*x;
    *x = bx; *y = by;
#else
#error "IMU_MOUNT_ROT_Z_DEG 只支持 0/90/180/270"
#endif
}

static uint32_t s_error_count = 0;

//==================== I2C 底层 ====================
static esp_err_t i2c_write_reg(uint8_t reg, uint8_t data)
{
    uint8_t buf[2] = {reg, data};
    return i2c_master_write_to_device(I2C_MASTER_NUM, ICM_ADDR, buf, 2,
                                      pdMS_TO_TICKS(I2C_TIMEOUT_MS));
}

static esp_err_t i2c_read_reg(uint8_t reg, uint8_t *data, uint16_t len)
{
    return i2c_master_write_read_device(I2C_MASTER_NUM, ICM_ADDR, &reg, 1,
                                        data, len, pdMS_TO_TICKS(I2C_TIMEOUT_MS));
}

static esp_err_t i2c_bus_init(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_SDA_PIN,
        .scl_io_num = I2C_SCL_PIN,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_FREQ_HZ,
    };
    ESP_RETURN_ON_ERROR(i2c_param_config(I2C_MASTER_NUM, &conf), TAG, "i2c param config fail");
    ESP_RETURN_ON_ERROR(i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0), TAG, "i2c driver install fail");
    return ESP_OK;
}

//==================== 初始化 ====================
esp_err_t imu_hal_init(void)
{
    ESP_RETURN_ON_ERROR(i2c_bus_init(), TAG, "i2c bus init fail");

    uint8_t who = 0;
    ESP_RETURN_ON_ERROR(i2c_read_reg(ICM_WHO_AM_I_REG, &who, 1), TAG, "read whoami fail");
    if (who != ICM_WHO_AM_I_VAL) {
        ESP_LOGE(TAG, "WHO_AM_I mismatch: 0x%02X (expect 0x%02X)", who, ICM_WHO_AM_I_VAL);
        return ESP_ERR_INVALID_RESPONSE;
    }
    ESP_LOGI(TAG, "ICM42670P ok, WHO_AM_I=0x%02X", who);

    // GYRO: LN 模式, ACCEL: LN 模式
    ESP_RETURN_ON_ERROR(i2c_write_reg(REG_PWR_MGMT0, 0x0F), TAG, "power mode fail");
    vTaskDelay(pdMS_TO_TICKS(10));

    ESP_RETURN_ON_ERROR(i2c_write_reg(REG_GYRO_CONFIG0,
        (GYRO_FS_2000DPS << 5) | ODR_400HZ), TAG, "gyro config fail");
    ESP_RETURN_ON_ERROR(i2c_write_reg(REG_ACCEL_CONFIG0,
        (ACCEL_FS_4G << 5) | ODR_400HZ), TAG, "accel config fail");

    vTaskDelay(pdMS_TO_TICKS(50));   // 陀螺约需 45ms 稳定

    ESP_LOGI(TAG, "IMU configured: accel ±4g, gyro ±2000dps, ODR 400Hz");
    return ESP_OK;
}

//==================== 单帧读取 ====================
esp_err_t imu_hal_read(imu_sample_t *out)
{
    if (out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t buf[12];
    esp_err_t err = i2c_read_reg(REG_DATA_START, buf, sizeof(buf));
    if (err != ESP_OK) {
        s_error_count++;
        return err;
    }

    // 加速度 6 字节（0x0B~0x10）
    int16_t ax = (int16_t)((buf[0] << 8) | buf[1]);
    int16_t ay = (int16_t)((buf[2] << 8) | buf[3]);
    int16_t az = (int16_t)((buf[4] << 8) | buf[5]);
    // 陀螺 6 字节（0x11~0x16）
    int16_t gx = (int16_t)((buf[6] << 8) | buf[7]);
    int16_t gy = (int16_t)((buf[8] << 8) | buf[9]);
    int16_t gz = (int16_t)((buf[10] << 8) | buf[11]);

    out->ax = ax * ACCEL_SCALE;
    out->ay = ay * ACCEL_SCALE;
    out->az = az * ACCEL_SCALE;
    out->gx = gx * GYRO_SCALE;
    out->gy = gy * GYRO_SCALE;
    out->gz = gz * GYRO_SCALE;

    // 芯片坐标 → 车体坐标（安装朝向是硬件事实，统一在 HAL 出口修正）
    rot_z_to_body(&out->ax, &out->ay);
    rot_z_to_body(&out->gx, &out->gy);

    out->ts_us = esp_timer_get_time();   // 读取完成时刻，供上层算真实 dt

    return ESP_OK;
}

uint32_t imu_hal_error_count(void)
{
    return s_error_count;
}
