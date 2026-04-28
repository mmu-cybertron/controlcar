#include "LSA08.h"

/* 内部私有工具函数 */
static LSA08_JunctionType_t LSA08_ClassifyDirection(uint8_t mask) {
    if (mask & 0x01) return LSA08_JCT_LEFT;
    if (mask & 0x80) return LSA08_JCT_RIGHT;
    return LSA08_JCT_STRAIGHT;
}

/* --- 初始化与通信 --- */
void LSA08_Init(LSA08_HandleTypeDef *hlsa, UART_HandleTypeDef *huart, uint8_t addr) {
    memset(hlsa, 0, sizeof(LSA08_HandleTypeDef));
    hlsa->huart = huart;
    hlsa->address = addr;
}

void LSA08_DMA_Start(LSA08_HandleTypeDef *hlsa, uint8_t *buffer, uint16_t size) {
    hlsa->rx_buf = buffer;
    hlsa->rx_size = size;
    HAL_UART_Receive_DMA(hlsa->huart, buffer, size);
}

void LSA08_SetUARTMode(LSA08_HandleTypeDef *hlsa, uint8_t mode) {
    uint8_t cmd[3] = {hlsa->address, LSA08_CMD_UART_MODE, mode};
    HAL_UART_Transmit(hlsa->huart, cmd, 3, 100);
}

HAL_StatusTypeDef LSA08_Calibration(LSA08_HandleTypeDef *hlsa) {
    uint8_t cmd[2] = {hlsa->address, LSA08_CMD_CALIBRATE};
    return HAL_UART_Transmit(hlsa->huart, cmd, 2, 100);
}

/* --- 核心算法 --- */
uint8_t LSA08_MaskToPosition(uint8_t mask) {
    static const uint8_t sensor_pos[8] = {0, 10, 20, 30, 40, 50, 60, 70};
    uint16_t sum = 0;
    uint8_t active = 0;

    for (int i = 0; i < 8; i++) {
        if (mask & (1U << (7 - i))) { // 这里的 7-i 取决于你传感器的安装方向
            sum += sensor_pos[i];
            active++;
        }
    }
    return (active == 0) ? 255 : (uint8_t)(sum / active);
}

uint8_t LSA08_ReadPosition(LSA08_HandleTypeDef *hlsa) {
    // 假设 DMA 已经把数据放到了 hlsa->rx_buf[0]
    // 在实际复杂的 DMA 循环中，你可能需要解析协议头，这里简化处理：
    if (hlsa->rx_buf[0] != 0x00 || hlsa->rx_buf[0] != 0xFF) {
        hlsa->last_mask = hlsa->rx_buf[0];
        hlsa->last_position = LSA08_MaskToPosition(hlsa->last_mask);
    }
    return hlsa->last_position;
}

uint8_t LSA08_CountActive(uint8_t mask) {
    uint8_t count = 0;
    for (int i = 0; i < 8; i++) if (mask & (1U << i)) count++;
    return count;
}

void LSA08_UpdateStateMachine(LSA08_HandleTypeDef *hlsa) {
    if (hlsa->state == LSA08_STATE_CHECK_T_OR_PLUS) {
        if ((HAL_GetTick() - hlsa->junction_ts) >= LSA08_FORWARD_CHECK_MS) {
            uint8_t active_now = LSA08_CountActive(hlsa->last_mask);
            LSA08_JunctionType_t base = (active_now > 0) ? LSA08_JCT_PLUS : LSA08_JCT_T;
            LSA08_JunctionType_t dir = LSA08_ClassifyDirection(hlsa->impact_mask);
            hlsa->last_junction = (dir != LSA08_JCT_STRAIGHT) ? dir : base;
            hlsa->state = LSA08_STATE_FOLLOW_LINE;
        }
    }
}
