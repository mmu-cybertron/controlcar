#include "MDD10A.h"

/* =========================================================================
 * 内部宏定义
 * 作用：在调用 SetSpeed 之前自动应用“极性修正”。
 * pol 是我们在头文件中定义的 +1 或 -1。
 * 这样即便电机线接反了，在这里相乘后，传给 SetSpeed 的速度正负号就会自动反转，
 * 从而修正 DIR 引脚的状态。
 * ========================================================================= */
#define SET(motor, pol, spd) MDD10A_SetSpeed((motor), (int32_t)(pol) * (spd))

/* =========================================================================
 * 底层驱动函数
 * ========================================================================= */

// 初始化电机：设置引脚并启动 PWM 信号输出
void MDD10A_Init(MDD10A_Motor_t *motor, TIM_HandleTypeDef *htim, uint32_t channel,
                 GPIO_TypeDef *dir_port, uint16_t dir_pin)
{
    motor->htim     = htim;
    motor->channel  = channel;
    motor->dir_port = dir_port;
    motor->dir_pin  = dir_pin;
    HAL_TIM_PWM_Start(motor->htim, motor->channel); // 启动定时器的 PWM 功能
}

// 设置速度的核心函数：处理 DIR 引脚和 PWM 占空比
void MDD10A_SetSpeed(MDD10A_Motor_t *motor, int32_t speed)
{
    Motor_Dir_t dir = MOTOR_FWD; // 默认方向为正向

    // 如果速度为负数，切换 DIR 引脚状态并取绝对值给 PWM
    if (speed < 0) {
        dir = MOTOR_REV;
        speed = -speed;
    }

    // 软件限速：不能超过我们在头文件中定义的 MOTOR_PWM_MAX (300)
    if (speed > (int32_t)MOTOR_PWM_MAX) {
        speed = MOTOR_PWM_MAX;
    }

    // 写入方向引脚（这就是你问的 DIR 切换电流方向的地方）
    HAL_GPIO_WritePin(motor->dir_port, motor->dir_pin, (GPIO_PinState)dir);

    // 写入 PWM 占空比寄存器（控制速度快慢）
    __HAL_TIM_SET_COMPARE(motor->htim, motor->channel, (uint32_t)speed);
}

// 停止电机：直接把 PWM 设为 0
void MDD10A_Stop(MDD10A_Motor_t *motor)
{
    __HAL_TIM_SET_COMPARE(motor->htim, motor->channel, 0);
}

/* =========================================================================
 * 8 种运动函数逻辑（麦克纳姆轮矩阵）
 * 布局：
 * 前方 (FRONT)
 * M3(左前)  M4(右前)
 * M1(左后)  M2(右后)
 * 后方 (BACK)
 * ========================================================================= */

/* 前进：所有轮子都向前转 */
void Robot_Forward(MDD10A_Motor_t *m1, MDD10A_Motor_t *m2,
                   MDD10A_Motor_t *m3, MDD10A_Motor_t *m4, int32_t speed)
{
    SET(m3, MOTOR_POL_M3,  speed); // 左前 FWD
    SET(m4, MOTOR_POL_M4,  speed); // 右前 FWD
    SET(m1, MOTOR_POL_M1,  speed); // 左后 FWD
    SET(m2, MOTOR_POL_M2,  speed); // 右后 FWD
}

void Robot_Reverse(MDD10A_Motor_t *m1, MDD10A_Motor_t *m2,
                   MDD10A_Motor_t *m3, MDD10A_Motor_t *m4, int32_t speed)
{
    SET(m3, MOTOR_POL_M3,  -speed); // 左前 FWD
    SET(m4, MOTOR_POL_M4,  -speed); // 右前 FWD
    SET(m1, MOTOR_POL_M1,  -speed); // 左后 FWD
    SET(m2, MOTOR_POL_M2,  -speed); // 右后 FWD
}

/* 向右平移：麦克纳姆轮的特殊斜向力抵消，产生纯横向动力 */
void Robot_SlideRight(MDD10A_Motor_t *m1, MDD10A_Motor_t *m2,
                      MDD10A_Motor_t *m3, MDD10A_Motor_t *m4, int32_t speed)
{
    SET(m3, MOTOR_POL_M3, speed);   // 左前正转
    SET(m4, MOTOR_POL_M4, -speed);  // 右前反转
    SET(m1, MOTOR_POL_M1, -speed);  // 左后反转
    SET(m2, MOTOR_POL_M2, speed);   // 右后正转
}

/* 顺时针自转 (Rotate CW)：左侧电机全部前进，右侧电机全部后退 */
void Robot_RotateCW(MDD10A_Motor_t *m1, MDD10A_Motor_t *m2,
                    MDD10A_Motor_t *m3, MDD10A_Motor_t *m4, int32_t speed)
{
	SET(m3, MOTOR_POL_M3,  speed);  // 左侧前进
	SET(m4, MOTOR_POL_M4, -speed);  // 右侧后退
	SET(m1, MOTOR_POL_M1,  speed);  // 左侧前进
	SET(m2, MOTOR_POL_M2, -speed);  // 右侧后退
}

/* 停止整个机器人：让四个电机全部停止 */
void Robot_Stop(MDD10A_Motor_t *m1, MDD10A_Motor_t *m2,
                MDD10A_Motor_t *m3, MDD10A_Motor_t *m4)
{
    MDD10A_Stop(m1);
    MDD10A_Stop(m2);
    MDD10A_Stop(m3);
    MDD10A_Stop(m4);
}
// ... 后续 TurnRight/Left 逻辑同理，通过控制部分电机转动，实现绕点转弯 ...
/* --- 放在 MDD10A.c 的最末尾 --- */

/* 1. 左转自转：左侧电机反转，右侧电机正转 */
void Robot_TurnLeft(MDD10A_Motor_t *m1, MDD10A_Motor_t *m2,
                    MDD10A_Motor_t *m3, MDD10A_Motor_t *m4, int32_t speed)
{
    // 这里调用你已有的 MDD10A_SetSpeed 函数
    // 假设 m3,m1 是左侧；m4,m2 是右侧 (根据你 main.c 里的布局)
    MDD10A_SetSpeed(m3, speed); // 左前
    MDD10A_SetSpeed(m1, speed); // 左后
    MDD10A_SetSpeed(m4,  -speed); // 右前
    MDD10A_SetSpeed(m2,  -speed); // 右后
}

/* 2. 右转自转：左侧电机正转，右侧电机反转 */
void Robot_TurnRight(MDD10A_Motor_t *m1, MDD10A_Motor_t *m2,
                     MDD10A_Motor_t *m3, MDD10A_Motor_t *m4, int32_t speed)
{
    MDD10A_SetSpeed(m3,  -speed); // 左前
    MDD10A_SetSpeed(m1,  -speed); // 左后
    MDD10A_SetSpeed(m4, +speed); // 右前
    MDD10A_SetSpeed(m2, +speed); // 右后
}
