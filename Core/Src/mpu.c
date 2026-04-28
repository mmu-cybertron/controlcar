/*
 * mpu.c
 *
 *  Created on: Jan 16, 2026
 *      Author: Loshaputraa
 *
 * [修改记录]
 *  - SampleRate 2000 → 500，校准时间从 2s 缩到 0.5s
 *  - 新增 MPU6050_Get_GyroRate_Deg()，暴露角速度供 PID 融合使用
 *  - printf 改为 HAL_UART_Transmit，避免裸机重定向问题
 *  - z_rate_dps 改为 static，外部可通过函数取值
 */

#include "mpu.h"
#include <string.h>
#include <stdio.h>

/* ===== 外部 UART 句柄（来自 main.c）===== */
extern UART_HandleTypeDef huart6;

/* ===== 私有辅助函数 ===== */
static inline void mpu_print(const char *s)
{
    HAL_UART_Transmit(&huart6, (const uint8_t *)s, (uint16_t)strlen(s), 100U);
}

/* ===== 私有常量 ===== */
#define SAMPLE_RATE          500       /* 校准采样次数，500次×1ms = 0.5秒 */
#define GYRO_Z_THRESHOLD     0.50f     /* 角速度死区，低于此值视为静止（deg/s） */

/* ===== 私有变量 ===== */
static uint16_t mpu_addr = (0x68U << 1);  /* 初始化时会自动更新 */

static uint8_t  data;
static float    CalibrationZ;             /* 校准偏置（deg/s） */
static int      RateCalibrationNumber;

static uint8_t  GyroZ_Buffer[2];
static int16_t  GyroZ_Raw;

static float    angleZ      = 0.0f;       /* 累积角度（deg），用于路口转向判断 */
static float    angleZ_prev = 0.0f;
static float    gyroRate    = 0.0f;       /* 当前角速度（deg/s），用于 PID 融合 */

static uint32_t prevTime    = 0U;

/* Debug 观测变量 */
volatile float  angleZ_dbg  = 0.0f;      /* Live Expression 直接看这个 */
volatile float  gyroRate_dbg = 0.0f;     /* 角速度 debug */

/* ===== 函数实现 ===== */

HAL_StatusTypeDef MPU6050_Init(void)
{
    HAL_StatusTypeDef ret;
    char buf[64];

    /* 1. 自动探测 I2C 地址：先试 0x68，再试 0x69 */
    uint16_t try1 = (0x68U << 1);
    uint16_t try2 = (0x69U << 1);

    ret = HAL_I2C_IsDeviceReady(&hi2c2, try1, 1, 100);
    if (ret == HAL_OK) {
        mpu_addr = try1;
    } else {
        ret = HAL_I2C_IsDeviceReady(&hi2c2, try2, 1, 100);
        if (ret == HAL_OK) {
            mpu_addr = try2;
        } else {
            mpu_print("MPU6050: not found at 0x68 or 0x69\r\n");
            return ret;
        }
    }

    snprintf(buf, sizeof(buf), "MPU6050: found at 0x%02X\r\n", mpu_addr >> 1);
    mpu_print(buf);

    /* 2. 寄存器配置 */

    /* 唤醒：清除 SLEEP 位 */
    data = DATA_PWR_MGMT_1;
    ret = HAL_I2C_Mem_Write(&hi2c2, mpu_addr, PWR_MGMT_1, 1, &data, 1, 100);
    if (ret != HAL_OK) { mpu_print("MPU6050: PWR_MGMT write failed\r\n"); return ret; }

    /* 数字低通滤波器：DLPF_CFG = 3，截止频率约 44Hz，抑制高频噪声 */
    data = DLPF_CFG;
    ret = HAL_I2C_Mem_Write(&hi2c2, mpu_addr, DLPF, 1, &data, 1, 100);
    if (ret != HAL_OK) { mpu_print("MPU6050: DLPF write failed\r\n"); return ret; }

    /* 陀螺仪量程：FS_SEL = 1，即 ±500 deg/s，LSB = 65.5 LSB/(deg/s) */
    data = FS_SEL_1;
    ret = HAL_I2C_Mem_Write(&hi2c2, mpu_addr, GYRO_CONFIG, 1, &data, 1, 100);
    if (ret != HAL_OK) { mpu_print("MPU6050: GYRO_CONFIG write failed\r\n"); return ret; }

    /* 3. Z 轴零偏校准（采样期间小车必须静止！）*/
    mpu_print("MPU6050: calibrating Z... keep still\r\n");
    CalibrationZ = 0.0f;

    for (RateCalibrationNumber = 0; RateCalibrationNumber < SAMPLE_RATE; RateCalibrationNumber++)
    {
        ret = HAL_I2C_Mem_Read(&hi2c2, mpu_addr, GYRO_ZOUT, 1, GyroZ_Buffer, 2, 10);
        if (ret == HAL_OK) {
            GyroZ_Raw     = (int16_t)((GyroZ_Buffer[0] << 8) | GyroZ_Buffer[1]);
            CalibrationZ += (float)GyroZ_Raw / 65.5f;
        }
        HAL_Delay(1);
    }

    CalibrationZ /= (float)SAMPLE_RATE;

    snprintf(buf, sizeof(buf), "MPU6050: CalibZ = %.4f deg/s\r\n", CalibrationZ);
    mpu_print(buf);

    /* 4. 初始化状态变量 */
    angleZ      = 0.0f;
    angleZ_prev = 0.0f;
    gyroRate    = 0.0f;
    prevTime    = HAL_GetTick();

    mpu_print("MPU6050: ready\r\n");
    return HAL_OK;
}

/* -------------------------------------------------------------------------
 * MPU6050_GYRO_READ
 * 每个控制周期调用一次，更新角速度和累积角度
 * 返回值：累积角度（deg），一般不直接用，通过下面的 Get 函数取值
 * ---------------------------------------------------------------------- */
float MPU6050_GYRO_READ(void)
{
    if (HAL_I2C_Mem_Read(&hi2c2, mpu_addr, GYRO_ZOUT, 1, GyroZ_Buffer, 2, 100) != HAL_OK) {
        /* 读取失败：保持上一次的值，不更新 */
        return angleZ;
    }

    GyroZ_Raw = (int16_t)((GyroZ_Buffer[0] << 8) | GyroZ_Buffer[1]);

    /* 计算 dt */
    uint32_t now = HAL_GetTick();
    float dt = (now - prevTime) / 1000.0f;
    if (dt <= 0.0f || dt > 0.1f) dt = 0.005f;  /* 钳位：防止断点/长暂停导致 dt 异常 */
    prevTime = now;

    /* 去偏置，应用死区 */
    float z_rate = ((float)GyroZ_Raw / 65.5f) - CalibrationZ;
    if (z_rate < GYRO_Z_THRESHOLD && z_rate > -GYRO_Z_THRESHOLD) {
        z_rate = 0.0f;
    }

    /* 更新角速度和累积角度 */
    gyroRate    = z_rate;
    angleZ      = angleZ_prev + z_rate * dt;
    angleZ_prev = angleZ;

    /* 更新 debug 变量 */
    angleZ_dbg   = angleZ;
    gyroRate_dbg = gyroRate;

    return angleZ;
}

/* -------------------------------------------------------------------------
 * 对外接口
 * ---------------------------------------------------------------------- */

/* 当前角速度（deg/s）→ 用于 PID 融合
 * 正值 = 逆时针旋转，负值 = 顺时针旋转（取决于安装方向）
 * 调参时先观察 gyroRate_dbg，确认正负方向再设置 Kg */
float MPU6050_Get_GyroRate_Deg(void)
{
    return gyroRate;
}

/* 累积角度（deg）→ 用于路口转向判断（Phase 3）
 * 例：检测到路口后，记录当前角度，转到 +90° 时停止 */
float MPU6050_Get_GyroZ_Deg(void)
{
    return angleZ;
}

/* 累积角度（rad）→ 备用 */
float MPU6050_Get_GyroZ_Rad(void)
{
    return angleZ * 0.0174532925f;
}

/* 重置累积角度为 0，路口转向完成后调用 */
void MPU6050_ResetAngle(void)
{
    angleZ      = 0.0f;
    angleZ_prev = 0.0f;
    angleZ_dbg  = 0.0f;
}
