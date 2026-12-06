#ifndef TIME_BASE_H
#define TIME_BASE_H

#include <stdint.h>

/**
 * @brief 初始化基于 Cortex-M7 DWT->CYCCNT 的微秒时间基准。
 *
 * @note  必须在 SystemClock_Config() 之后调用，以便依据 SystemCoreClock 换算微秒刻度。
 */
void Time_Init(void);

/**
 * @brief 获取系统累计微秒时间戳（基于 64 位周期累加，消除 8.95 秒溢出跳变）。
 *
 * @note  需在小于单个 32 位 CYCCNT 回绕周期（480 MHz 下约 8.95 秒）的间隔内被周期调用。
 *
 * @return uint32_t 累计微秒数（uint32_t 约 71.5 分钟自然回绕）。
 */
uint32_t Time_Get_Us(void);

/**
 * @brief 获取系统毫秒时间戳（直接封装 HAL_GetTick）。
 *
 * @return uint32_t 毫秒计数。
 */
uint32_t Time_Get_Ms(void);

#endif /* TIME_BASE_H */
