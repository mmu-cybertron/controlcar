#ifndef INC_MDD10A_H_
#define INC_MDD10A_H_

#include "main.h"

/* --- MDD10A 硬件引脚映射 --- */

// J25 插座 (控制电机 1 和 2)
#define M1_PWM_PIN        GPIO_PIN_10
#define M1_PWM_PORT       GPIOA       // 对应定时器 TIM1_CH3
#define M1_DIR_PIN        GPIO_PIN_4
#define M1_DIR_PORT       GPIOB

#define M2_PWM_PIN        GPIO_PIN_11
#define M2_PWM_PORT       GPIOA       // 对应定时器 TIM1_CH4
#define M2_DIR_PIN        GPIO_PIN_14
#define M2_DIR_PORT       GPIOB

// J7 插座 (控制电机 3 和 4)
#define M3_PWM_PIN        GPIO_PIN_8
#define M3_PWM_PORT       GPIOA       // 对应定时器 TIM1_CH1
#define M3_DIR_PIN        GPIO_PIN_5
#define M3_DIR_PORT       GPIOB

#define M4_PWM_PIN        GPIO_PIN_9
#define M4_PWM_PORT       GPIOA       // 对应定时器 TIM1_CH2
#define M4_DIR_PIN        GPIO_PIN_13
#define M4_DIR_PORT       GPIOB

/* --- 参数配置 --- */
#define MOTOR_PWM_MAX     300U        // 最大占空比限制（保护电机，不让它全速狂飙）

/* --- 极性修正 (Polarity Correction) ---
 * 如果某个电机接线反了，导致该前进时它后退，
 * 只需要把这里的 1 改成 -1，不需要去改复杂的运动逻辑代码。 */
#define MOTOR_POL_M1      -1     /* 右后轮 */
#define MOTOR_POL_M2      -1     /* 左后轮 */
#define MOTOR_POL_M3      -1     /* 右前轮 */
#define MOTOR_POL_M4      -1     /* 左前轮 */

// 电机方向枚举
typedef enum {
    MOTOR_FWD = 0, // 正转
    MOTOR_REV = 1  // 反转
} Motor_Dir_t;

// 电机句柄结构体：把一个电机的所有控制信息包在一起
typedef struct {
    TIM_HandleTypeDef *htim;     // 使用哪个定时器产生 PWM
    uint32_t           channel;  // 定时器的哪个通道
    GPIO_TypeDef      *dir_port; // 方向引脚的端口 (A, B...)
    uint16_t           dir_pin;  // 方向引脚的编号 (0, 1...)
} MDD10A_Motor_t;

/* --- 底层驱动函数 --- */
void MDD10A_Init    (MDD10A_Motor_t *motor, TIM_HandleTypeDef *htim, uint32_t channel,
                     GPIO_TypeDef *dir_port, uint16_t dir_pin);
void MDD10A_SetSpeed(MDD10A_Motor_t *motor, int32_t speed); // 设置单个电机速度
void MDD10A_Stop    (MDD10A_Motor_t *motor);                 // 停止单个电机

/* --- 8 种运动控制函数 (核心逻辑) ---
 * m1=右后  m2=左后
 * m3=右前  m4=左前
 * speed: 0 到 300 (受 MOTOR_PWM_MAX 限制) */
void Robot_Forward  (MDD10A_Motor_t *m1, MDD10A_Motor_t *m2,
                     MDD10A_Motor_t *m3, MDD10A_Motor_t *m4, int32_t speed); // 前进

void Robot_Reverse  (MDD10A_Motor_t *m1, MDD10A_Motor_t *m2,
                     MDD10A_Motor_t *m3, MDD10A_Motor_t *m4, int32_t speed); // 后退

void Robot_SlideRight(MDD10A_Motor_t *m1, MDD10A_Motor_t *m2,
                      MDD10A_Motor_t *m3, MDD10A_Motor_t *m4, int32_t speed); // 向右平移（麦克纳姆轮专用）

void Robot_SlideLeft(MDD10A_Motor_t *m1, MDD10A_Motor_t *m2,
                     MDD10A_Motor_t *m3, MDD10A_Motor_t *m4, int32_t speed); // 向左平移

void Robot_RotateCW (MDD10A_Motor_t *m1, MDD10A_Motor_t *m2,
                     MDD10A_Motor_t *m3, MDD10A_Motor_t *m4, int32_t speed); // 顺时针原地自转

void Robot_RotateCCW(MDD10A_Motor_t *m1, MDD10A_Motor_t *m2,
                     MDD10A_Motor_t *m3, MDD10A_Motor_t *m4, int32_t speed); // 逆时针原地自转

void Robot_TurnRight(MDD10A_Motor_t *m1, MDD10A_Motor_t *m2,
                     MDD10A_Motor_t *m3, MDD10A_Motor_t *m4, int32_t speed); // 差速右转

void Robot_TurnLeft (MDD10A_Motor_t *m1, MDD10A_Motor_t *m2,
                     MDD10A_Motor_t *m3, MDD10A_Motor_t *m4, int32_t speed); // 差速左转

void Robot_Stop     (MDD10A_Motor_t *m1, MDD10A_Motor_t *m2,
                     MDD10A_Motor_t *m3, MDD10A_Motor_t *m4); // 全体停止

#endif /* INC_MDD10A_H_ */
