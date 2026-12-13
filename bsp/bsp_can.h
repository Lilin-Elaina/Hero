#ifndef __BSP_CAN_H
#define __BSP_CAN_H

#include "main.h"

void FDCAN2_Start(void);
void FDCAN1_Start(void);

/* ---- 统一收发接口：上层（modules）不再直接碰 HAL_FDCAN ----
 * bus：1 = FDCAN1（pitch 6020 + 摩擦轮），2 = FDCAN2（底盘四轮 + yaw 6020） */
HAL_StatusTypeDef BSP_CAN_Send(uint8_t bus, uint32_t id, const uint8_t *data);

void BSP_CAN_Stop(uint8_t bus);

/* 用于存相同类型的函数地址的指针
 * bsp 只派发 8 字节数据帧。bus 是接收总线号，id 是报文 ID，data 指向 8 字节负载。 */
typedef void (*BSP_CAN_RxHandler)(uint8_t bus, uint32_t id, const uint8_t *data);

void BSP_CAN_RegisterRx(uint8_t bus, BSP_CAN_RxHandler handler);

#endif
