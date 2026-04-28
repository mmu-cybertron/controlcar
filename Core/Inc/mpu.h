/*
 * mpu.h
 *
 * [修改记录]
 *  - 新增 MPU6050_Get_GyroRate_Deg()：返回角速度，用于 PID 融合
 *  - 新增 MPU6050_ResetAngle()：重置累积角度，路口转向后调用
 *  - 保留原有函数，向后兼容
 */

#ifndef INC_MPU_H_
#define INC_MPU_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* I2C 句柄来自 main.c */
extern I2C_HandleTypeDef hi2c2;

/* ===== MPU6050 寄存器地址 ===== */
#define PWR_MGMT_1      0x6B
#define DLPF            0x1A
#define GYRO_CONFIG     0x1B
#define GYRO_ZOUT       0x47    /* Z 轴陀螺仪高字节，读 2 字节得完整值 */

/* ===== 寄存器配置值 ===== */
#define DATA_PWR_MGMT_1 0x00    /* 清除 SLEEP 位，唤醒芯片 */
#define DLPF_CFG        0x03    /* 低通滤波：截止频率 ~44Hz */
#define FS_SEL_1        0x08    /* 陀螺仪量程 ±500 deg/s，LSB = 65.5 */

/* ===== 原始数据结构体（备用）===== */
typedef struct {
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
    int16_t temp;
} mpu6050_raw_t;

/* ===== Debug 变量（可在 Live Expression 直接观察）===== */
extern volatile float angleZ_dbg;     /* 累积角度（deg） */
extern volatile float gyroRate_dbg;   /* 当前角速度（deg/s） */

/* ===== API ===== */

/* 初始化 + 自动探测地址 + Z 轴校准（调用时小车必须静止）*/
HAL_StatusTypeDef MPU6050_Init(void);

/* 每个控制周期调用一次，更新内部角速度和角度 */
float MPU6050_GYRO_READ(void);

/* ── 取值函数 ── */

/* 当前角速度（deg/s）→ PID 融合用
 * 建议在 main.c 的 while(1) 里，每次 PID 计算前调用 MPU6050_GYRO_READ()
 * 然后用这个函数取角速度加进误差 */
float MPU6050_Get_GyroRate_Deg(void);

/* 累积角度（deg）→ 路口转向判断用（Phase 3）*/
float MPU6050_Get_GyroZ_Deg(void);

/* 累积角度（rad）→ 备用 */
float MPU6050_Get_GyroZ_Rad(void);

/* 重置累积角度为 0（路口转向完成后调用）*/
void MPU6050_ResetAngle(void);

#ifdef __cplusplus
}
#endif

#endif /* INC_MPU_H_ */
