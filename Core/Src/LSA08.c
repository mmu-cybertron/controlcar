/* =========================================================================
 * LSA08.c - 8路红外线阵传感器驱动实现
 * ========================================================================= */

#include "LSA08.h"
#include <string.h>

/* --- 内部私有函数实现 --- */
static LSA08_JunctionType_t LSA08_ClassifyDirection(uint8_t mask)
{
    // 如果左边传感器(MSB)触发，返回左转；如果右边(LSB)触发，返回右转
    if (mask & 0x80) return LSA08_JCT_LEFT;
    if (mask & 0x01) return LSA08_JCT_RIGHT;
    return LSA08_JCT_STRAIGHT;
}

/* =========================================================================
 * 1. 基础初始化与配置
 * ========================================================================= */

void LSA08_Init(LSA08_HandleTypeDef *hlsa, UART_HandleTypeDef *huart, uint8_t addr)
{
    memset(hlsa, 0, sizeof(LSA08_HandleTypeDef));
    hlsa->huart = huart;
    hlsa->address = addr;
    hlsa->state = LSA08_STATE_FOLLOW_LINE;
    hlsa->last_position = 255U;
}

void LSA08_DMA_Start(LSA08_HandleTypeDef *hlsa, uint8_t *buffer, uint16_t size)
{
    hlsa->rx_buf = buffer;
    hlsa->rx_size = size;
    HAL_UART_Receive_DMA(hlsa->huart, buffer, size);
}

void LSA08_SetUARTMode(LSA08_HandleTypeDef *hlsa, uint8_t mode)
{
    uint8_t cmd[3] = {hlsa->address, LSA08_CMD_UART_MODE, mode};
    HAL_UART_Transmit(hlsa->huart, cmd, 3, 100);
}

HAL_StatusTypeDef LSA08_Calibration(LSA08_HandleTypeDef *hlsa)
{
    uint8_t cmd[2] = {hlsa->address, LSA08_CMD_CALIBRATE};
    return HAL_UART_Transmit(hlsa->huart, cmd, 2, 100);
}

/* =========================================================================
 * 2. 核心算法与数据读取
 * ========================================================================= */

uint8_t LSA08_MaskToPosition(uint8_t mask)
{
    if (mask == 0) return 255U;

    static const uint8_t sensor_pos[8] = {0, 10, 20, 30, 40, 50, 60, 70};
    uint16_t sum    = 0U;
    uint8_t  active = 0U;

    for (int i = 0; i < 8; i++)
    {
        if (mask & (uint8_t)(1U << (7 - i)))
        {
            sum += sensor_pos[i];
            active++;
        }
    }
    return (uint8_t)(sum / active);
}

uint8_t LSA08_ReadPosition(LSA08_HandleTypeDef *hlsa)
{
    if (hlsa->rx_buf != NULL)
    {
        // UART Mode 1 下数据通常在第二个字节 [Addr][Data]
        uint8_t raw = hlsa->rx_buf[1];
        hlsa->last_mask     = raw;
        hlsa->last_position = LSA08_MaskToPosition(raw);
    }
    return hlsa->last_position;
}

/* =========================================================================
 * 3. 路口识别与状态管理
 * ========================================================================= */

void LSA08_JunctionHandler(LSA08_HandleTypeDef *hlsa)
{
    if (hlsa->state == LSA08_STATE_FOLLOW_LINE)
    {
        hlsa->junction_ts = HAL_GetTick();
        hlsa->impact_mask = hlsa->last_mask;
        hlsa->state = LSA08_STATE_CHECK_T_OR_PLUS;
        hlsa->junction_count++;
    }
}

void LSA08_UpdateStateMachine(LSA08_HandleTypeDef *hlsa)
{
    if (hlsa->state == LSA08_STATE_CHECK_T_OR_PLUS)
    {
        if ((HAL_GetTick() - hlsa->junction_ts) >= LSA08_FORWARD_CHECK_MS)
        {
            uint8_t active_now = LSA08_CountActive(hlsa->last_mask);
            LSA08_JunctionType_t base = (active_now > 0U) ? LSA08_JCT_PLUS : LSA08_JCT_T;
            LSA08_JunctionType_t dir  = LSA08_ClassifyDirection(hlsa->impact_mask);

            hlsa->last_junction = (dir != LSA08_JCT_STRAIGHT) ? dir : base;
            hlsa->state = LSA08_STATE_IDENTIFY_JUNCTION;
        }
    }
}

void LSA08_ClearJunctions(LSA08_HandleTypeDef *hlsa)
{
    hlsa->last_junction = LSA08_JCT_NONE;
    hlsa->state = LSA08_STATE_FOLLOW_LINE;
}

uint8_t LSA08_CountActive(uint8_t mask)
{
    uint8_t count = 0;
    for (int i = 0; i < 8; i++) {
        if (mask & (1U << i)) count++;
    }
    return count;
}
