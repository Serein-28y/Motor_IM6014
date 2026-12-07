#ifndef IM6014_BUS_H
#define IM6014_BUS_H

#include "im6014_drv.h"
#include "im6014_protocol.h"
#include "rs485_uart.h"
#include <stdbool.h>
#include <stdint.h>

#define IM6014_BUS_MAX_MOTORS            8U
#define IM6014_BUS_DEFAULT_RX_TIMEOUT_US 400U

/* 总线轮询事务状态 */
typedef enum
{
    IM6014_BUS_IDLE = 0, /* 空闲，等待下一轮 Trigger_Round */
    IM6014_BUS_WAIT_RX   /* 已发出一帧，等待当前电机回包或超时 */
} IM6014_BusState_t;

/* 单条总线上挂载的电机槽位与通信计数 */
typedef struct
{
    IM6014_Drv_t *motor;
    uint32_t      rx_ok_cnt;   /* 正常收包并校验通过次数 */
    uint32_t      timeout_cnt; /* 单帧回包超时次数 */
    uint32_t      err_cnt;     /* 校验/ID不匹配/硬件发送错误次数 */
} IM6014_BusSlot_t;

/* 单路 IM6014 RS485 总线实例 */
typedef struct
{
    Rs485_Bus_t      *rs485;
    IM6014_BusSlot_t  slots[IM6014_BUS_MAX_MOTORS];
    uint8_t           slot_cnt;
    uint8_t           cur_idx;
    IM6014_BusState_t state;
    bool              round_pending;
    uint32_t          round_overrun_cnt;
    uint32_t          tx_start_us;
    uint32_t          rx_timeout_us;
    uint8_t           tx_buf[IM6014_TX_FRAME_SIZE];
    uint8_t           rx_buf[IM6014_RX_FRAME_SIZE];
} IM6014_Bus_t;

/**
 * @brief 初始化 IM6014 总线调度实例并绑定底层 RS485 句柄。
 *
 * @param bus           总线调度实例指针。
 * @param rs485         已初始化的底层 RS485 总线句柄。
 * @param rx_timeout_us 单台电机回包超时时间 (us)，传 0 时使用默认值 400U。
 * @return true  初始化成功。
 * @return false 参数为空。
 */
bool IM6014_Bus_Init(IM6014_Bus_t *bus, Rs485_Bus_t *rs485, uint32_t rx_timeout_us);

/**
 * @brief 将一台 IM6014 电机注册挂载到指定总线的轮询名单中。
 *
 * @param bus   总线调度实例指针。
 * @param motor 已初始化的电机实例指针。
 * @return true  注册成功。
 * @return false 参数无效、槽位已满、ID 越界或该电机/ID 已存在于本总线。
 */
bool IM6014_Bus_Register_Motor(IM6014_Bus_t *bus, IM6014_Drv_t *motor);

/**
 * @brief 触发新一轮总线全轮询（通常在 1 ms 控制周期更新目标值后调用一次）。
 */
void IM6014_Bus_Trigger_Round(IM6014_Bus_t *bus);

/**
 * @brief 非阻塞推进总线收发状态机（在主循环中高频调用）。
 *
 * @param bus    总线调度实例指针。
 * @param now_us 当前微秒时间戳（来自 Time_Get_Us）。
 * @param now_ms 当前毫秒时间戳（来自 Time_Get_Ms）。
 */
void IM6014_Bus_Poll(IM6014_Bus_t *bus, uint32_t now_us, uint32_t now_ms);

#endif /* IM6014_BUS_H */
