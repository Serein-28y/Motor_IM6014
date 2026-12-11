#include "time_base.h"
#include "stm32h7xx_hal.h"
#include <stdbool.h>

static bool     s_initialized  = false;
static uint32_t s_ticks_per_us = 480U;
static uint32_t s_last_cyccnt  = 0U;
static uint64_t s_total_cycles = 0U;

void Time_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;//使能
    DWT->LAR          = 0xC5ACCE55U; /* Cortex-M7 需写入密钥解锁 DWT 访问 */
    DWT->CYCCNT       = 0U;//计数器清零
    DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;//开启周期计数器

    s_ticks_per_us = SystemCoreClock / 1000000U;
    if (s_ticks_per_us == 0U)
    {
        s_ticks_per_us = 1U;
    }

    s_last_cyccnt  = DWT->CYCCNT;
    s_total_cycles = 0U;
    s_initialized  = true;
}

uint32_t Time_Get_Us(void)
{
    if (!s_initialized)
    {
        return 0U;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    uint32_t now_cnt = DWT->CYCCNT;
    uint32_t delta   = now_cnt - s_last_cyccnt; /* 32 位无符号差值跨溢出点依然精确 */
    s_last_cyccnt    = now_cnt;
    s_total_cycles  += (uint64_t)delta;
    uint64_t total   = s_total_cycles;

    if (primask == 0U)
    {
        __enable_irq();
    }

    return (uint32_t)(total / (uint64_t)s_ticks_per_us);
}

uint32_t Time_Get_Ms(void)
{
    return HAL_GetTick();
}
