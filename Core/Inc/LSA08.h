/*
 * LSA08.h - 8路红外线阵传感器驱动 (适配 STM32F401RET6)
 * 功能：检测黑线位置、识别十字/T字路口、自动恢复串口通信
 */

#ifndef LSA08_H_
#define LSA08_H_

#include "main.h"      /* 包含 HAL 库和基础定义 */
#include <stdint.h>    /* 确保 uint8_t 等类型可用 */

/* --- 基础配置 --- */
#define LSA08_RXBUF_SIZE        10U   /* 串口接收缓冲区大小 */
#define LSA08_DEFAULT_ADDRESS   0x02U /* 传感器默认 I2C/UART 地址 */
#define LSA08_FORWARD_CHECK_MS  50U   /* 路口识别时的“移动确认”时间 */

/* --- LSA08 串口命令定义 --- */
#define LSA08_CMD_CALIBRATE     0x43U   /* 'C' – 开始校准 */
#define LSA08_CMD_LINE_MODE     0x4CU   /* 'L' – 设置模式：深色线(1) 或 浅色线(0) */
#define LSA08_CMD_THRESHOLD     0x54U   /* 'T' – 设置阈值 (0-7) */
#define LSA08_CMD_UART_MODE     0x44U   /* 'D' – 串口输出模式：0-直接输出, 1-地址+数据 */

/* --- 硬件引脚映射 (根据你的工程需求修改) --- */
#define LSA08_UEN_PIN           GPIO_PIN_12
#define LSA08_UEN_PORT          GPIOB
#define LSA08_JPULSE_PIN        GPIO_PIN_8
#define LSA08_JPULSE_PORT       GPIOC

/* --- 路口识别的状态机 --- */
typedef enum
{
    LSA08_STATE_FOLLOW_LINE = 0,      /* 正常巡线状态 */
    LSA08_STATE_CHECK_T_OR_PLUS,      /* 怀疑遇到了 T字 或 十字路口 */
    LSA08_STATE_IDENTIFY_JUNCTION     /* 正在分析路口类型 */
} LSA08_LineState_t;

/* --- 路口类型判断结果 --- */
typedef enum
{
    LSA08_JCT_NONE = 0,    /* 正常直线/曲线 */
    LSA08_JCT_PLUS,        /* 十字路口 (+) */
    LSA08_JCT_T,           /* T字路口 (T) */
    LSA08_JCT_LEFT,        /* 左转弯路口 */
    LSA08_JCT_RIGHT,       /* 右转弯路口 */
    LSA08_JCT_STRAIGHT     /* 纯直行 */
} LSA08_JunctionType_t;

/* --- LSA08 控制结构体 --- */
typedef struct
{
    UART_HandleTypeDef     *huart;        /* 指向使用的 UART 句柄 (如 &huart6) */
    uint8_t                 address;      /* 传感器地址 */

    /* 实时位置数据 */
    volatile uint8_t        last_mask;    /* 8路原始状态 (掩码) */
    volatile uint8_t        last_position;/* 计算后的位置 (0-70)，255表示掉线 */

    /* 路口识别相关变量 */
    volatile uint32_t       junction_count;
    uint32_t                junction_ts;   /* 触发路口的时间戳 */
    uint8_t                 impact_mask;   /* 刚入路口时的掩码 */
    LSA08_LineState_t       state;
    LSA08_JunctionType_t    last_junction;

    /* DMA 接收缓冲区指针 */
    uint8_t                *rx_buf;
    uint16_t                rx_size;
} LSA08_HandleTypeDef;

/* --- 公共函数原型 --- */

/**
 * @brief 初始化 LSA08 结构体并绑定串口
 */
void LSA08_Init(LSA08_HandleTypeDef *hlsa, UART_HandleTypeDef *huart, uint8_t addr);

/**
 * @brief 开启 DMA 接收模式 (解决 main.c 的报错)
 */
void LSA08_DMA_Start(LSA08_HandleTypeDef *hlsa, uint8_t *buffer, uint16_t size);

/**
 * @brief 设置传感器输出模式 (解决 main.c 的报错)
 */
void LSA08_SetUARTMode(LSA08_HandleTypeDef *hlsa, uint8_t mode);

/**
 * @brief 计算掩码中激活的传感器数量 (用于路口判断)
 */
uint8_t LSA08_CountActive(uint8_t mask);

/**
 * @brief 【最常用】读取位置：返回 0-70 的数字，255 表示没看到线
 */
uint8_t LSA08_ReadPosition(LSA08_HandleTypeDef *hlsa);

/**
 * @brief 将 8 位原始数据转换成 0-70 的加权位置
 */
uint8_t LSA08_MaskToPosition(uint8_t mask);

/**
 * @brief 更新路口判断状态机 (在 while(1) 中调用)
 */
void LSA08_UpdateStateMachine(LSA08_HandleTypeDef *hlsa);

/**
 * @brief 处理路口逻辑 (如计数、转向)
 */
void LSA08_JunctionHandler(LSA08_HandleTypeDef *hlsa);

/* --- 配置指令函数 --- */
HAL_StatusTypeDef LSA08_SetLineMode(LSA08_HandleTypeDef *hlsa, uint8_t mode);
HAL_StatusTypeDef LSA08_SetThreshold(LSA08_HandleTypeDef *hlsa, uint8_t threshold);
HAL_StatusTypeDef LSA08_Calibration(LSA08_HandleTypeDef *hlsa);

#endif /* LSA08_H_ */
