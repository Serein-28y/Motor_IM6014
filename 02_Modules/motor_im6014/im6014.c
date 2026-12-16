#include "im6014.h"
#include "crc.h"
#include <math.h>
#include <string.h>

static IM6014_Instance *motors[IM6014_MAX_MOTORS]; // 已注册电机实例指针表
static uint8_t          motor_cnt     = 0U;        // 已注册电机数量
static uint8_t          send_idx      = 0U;        // 当前轮到第几台 (== motor_cnt 表示本轮已发完)
static volatile bool    rx_ok_flag    = false;     // 接收回调解包完成标志位
static uint32_t         send_tick_ms  = 0U;        // 当前这台发出的 HAL_GetTick 时刻 (ms)


/* DMA1 无法访问 DTCMRAM，必须固定放在 RAM_D1 (.dma_buffer)，32 字节对齐 */
__attribute__((section(".dma_buffer"), aligned(32)))
static uint8_t tx_buf[32];

__attribute__((section(".dma_buffer"), aligned(32)))
static uint8_t rx_buf[32];


/* ==================== 内部辅助函数 ==================== */



/**
* 浮点区间限幅
*/
static float Clamp_Float(float val, float min_val, float max_val)
{
    if (val < min_val)
    {
        return min_val;
    }
    if (val > max_val)
    {
        return max_val;
    }
    return val;
}

/**
* 浮点安全限幅并转 int16_t（超限截断，NaN 归零）
*/
static int16_t Float_To_I16(float val, int16_t min_i16, int16_t max_i16)
{
    if (val >= (float)max_i16)
    {
        return max_i16;
    }
    if (val <= (float)min_i16)
    {
        return min_i16;
    }
    if (!isfinite(val))
    {
        return 0;
    }
    return (int16_t)val;
}

/**
* 双精度浮点安全限幅并转 int32_t（防止多圈位置大数掉精度或溢出）
*/
static int32_t Double_To_I32(double val)
{
    if (val >= 2147483647.0)
    {
        return INT32_MAX;
    }
    if (val <= -2147483648.0)
    {
        return INT32_MIN;
    }
    if (!isfinite(val))
    {
        return 0;
    }
    return (int32_t)val;
}

/**
* 调用 STM32H7 硬件 CRC 计算 CRC32-MPEG2
* 参数：data 起始字节指针，word_cnt 32 位字个数（发帧 16B 传 4，收帧 20B 传 5）
* 返回：计算得到的 32 位 CRC 校验码
*/
static uint32_t Calc_Crc32(const uint8_t *data, uint8_t word_cnt)
{
    uint32_t buf[5];

    /* 拷贝到 4 字节对齐的局部数组（反馈帧跳过 2 字节帧头，原始地址未 4 字节对齐） */
    memcpy(buf, data, (size_t)word_cnt * 4U);

    /*关中断临界区，防止在进行发送校验时与错误接收时CRC校验的冲突，导致 CRC 计算错误*/
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t crc = HAL_CRC_Calculate(&hcrc, buf, word_cnt);
    __set_PRIMASK(primask);
    return crc;
}




/* ==================== 对电机的发送以及接收进行统一的调度处理 ==================== */



/**
* 将用户设置参数数据打包到缓冲区内
* 其中，打包包含的处理：将电机控制目标经安全兜底、软件限幅、极性/零偏与刻度换算，打包为 20 字节发送帧
* 参数：motor 电机实例指针，out_buf 输出发送缓冲（至少 20 字节）
*/
static void Pack_Motor(const IM6014_Instance *motor, uint8_t *out_buf)
{
    IM6014_TxFrame_t frame = {0};

    /* 填帧头、ID 与超时位（若电机已触发硬件超时锁定，发 0 清除锁定） */
    frame.head[0] = IM6014_TX_HEAD0;
    frame.head[1] = IM6014_TX_HEAD1;
    frame.id      = motor->id;
    frame.timeout = motor->fbk.timeout ? 0U : (motor->timeout ? 1U : 0U);

    /* 未使能或目标出现 NaN/Inf 异常值时，强制发送停机泄力帧 */
    bool target_ok = isfinite(motor->pos) && isfinite(motor->spd) && isfinite(motor->tor) &&
                     isfinite(motor->kp)  && isfinite(motor->kd);
    if (!motor->enable || !target_ok)
    {
        frame.status = 0U;
        frame.CRC32  = Calc_Crc32((const uint8_t *)&frame, 4U); // 发送帧含帧头，算前 16B (4 字)
        memcpy(out_buf, &frame, IM6014_TX_FRAME_SIZE);
        return;
    }

    /* 软件限幅（对应配置项为 0 时表示不限幅） */
    float pos_cmd = motor->pos;
    float spd_cmd = motor->spd;
    float tor_cmd = motor->tor;
    float kp_cmd  = (motor->kp < 0.0f) ? 0.0f : motor->kp;
    float kd_cmd  = (motor->kd < 0.0f) ? 0.0f : motor->kd;

    if (kp_cmd > 0.0f && motor->pos_min < motor->pos_max)
    {
        pos_cmd = Clamp_Float(pos_cmd, motor->pos_min, motor->pos_max);
    }
    if (motor->spd_max > 0.0f)
    {
        spd_cmd = Clamp_Float(spd_cmd, -motor->spd_max, motor->spd_max);
    }
    if (motor->tor_max > 0.0f)
    {
        tor_cmd = Clamp_Float(tor_cmd, -motor->tor_max, motor->tor_max);
    }
    if (motor->kp_max > 0.0f && kp_cmd > motor->kp_max)
    {
        kp_cmd = motor->kp_max;
    }
    if (motor->kd_max > 0.0f && kd_cmd > motor->kd_max)
    {
        kd_cmd = motor->kd_max;
    }

    /* 关节系 -> 电机输出端原生系 -> 转子端定点整数换算 */
    const float dir_f    = (float)motor->dir;
    const float ratio_sq = IM6014_GEAR_RATIO * IM6014_GEAR_RATIO;
    const float two_pi   = 2.0f * IM6014_PI;
    float motor_pos      = (kp_cmd > 0.0f) ? (pos_cmd * dir_f + motor->zero) : 0.0f;

    frame.status  = 1U;
    frame.k_pos   = Float_To_I16(kp_cmd / ratio_sq * IM6014_KP_SCALE, 0, INT16_MAX);
    frame.k_spd   = Float_To_I16(kd_cmd / ratio_sq * IM6014_KD_SCALE, 0, INT16_MAX);
    frame.tor_des = Float_To_I16(tor_cmd * dir_f / IM6014_GEAR_RATIO * IM6014_TOR_SCALE, INT16_MIN, INT16_MAX);
    frame.spd_des = Float_To_I16(spd_cmd * dir_f * IM6014_GEAR_RATIO * IM6014_SPD_SCALE / two_pi, INT16_MIN, INT16_MAX);
    frame.pos_des = Double_To_I32((double)motor_pos * (double)IM6014_GEAR_RATIO * (double)IM6014_POS_SCALE / (2.0 * (double)IM6014_PI));

    /* 计算含帧头的 16 字节硬件 CRC32，并拷入 DMA 发送缓冲 */
    frame.CRC32 = Calc_Crc32((const uint8_t *)&frame, 4U);
    memcpy(out_buf, &frame, IM6014_TX_FRAME_SIZE);
}


/**
* 
* 校验 26 字节反馈帧，按串口与 ID 定位电机实例并更新关节系反馈数据
* 参数：huart 收到回包的串口句柄，in_buf 接收缓冲，rx_len 实际收到字节数
*/
static void Unpack_Frame(const UART_HandleTypeDef *huart, const uint8_t *in_buf, uint16_t rx_len)
{
    /* 校验帧长与帧头 */
    if (rx_len != IM6014_RX_FRAME_SIZE || in_buf[0] != IM6014_RX_HEAD0 || in_buf[1] != IM6014_RX_HEAD1)
    {
        return;
    }

    /* 拷贝帧并校验不含帧头的 20 字节硬件 CRC32（从 in_buf[2] 起算 5 字） */
    IM6014_RxFrame_t frame;
    memcpy(&frame, in_buf, IM6014_RX_FRAME_SIZE);
    if (frame.CRC32 != Calc_Crc32(&in_buf[2], 5U))
    {
        return;
    }

    /* 在已登记列表里找到同串口且 ID 匹配的电机实例 */
    IM6014_Instance *motor = NULL;
    for (uint8_t i = 0U; i < motor_cnt; ++i)
    {
        if (motors[i]->huart == huart && motors[i]->id == frame.id)
        {
            motor = motors[i];
            break;
        }
    }
    if (motor == NULL)
    {
        return;
    }

    /* 转子端定点 -> 电机输出端 -> 关节系反向换算并写入反馈 */
    const float  dir_f  = (float)motor->dir;
    const float  two_pi = 2.0f * IM6014_PI;
    double raw_pos      = (double)frame.pos / (double)IM6014_POS_SCALE * (2.0 * (double)IM6014_PI) / (double)IM6014_GEAR_RATIO;

    motor->fbk.pos        = (float)((raw_pos - (double)motor->zero) * (double)dir_f);
    motor->fbk.spd        = ((float)frame.speed / IM6014_SPD_SCALE * two_pi / IM6014_GEAR_RATIO) * dir_f;
    motor->fbk.tor        = ((float)frame.torque / IM6014_TOR_SCALE * IM6014_GEAR_RATIO) * dir_f;
    motor->fbk.vol        = (float)frame.vol / IM6014_VOL_SCALE;
    motor->fbk.temp_drv   = frame.temp1;
    motor->fbk.temp_mos   = frame.temp2;
    motor->fbk.err        = frame.MError;
    motor->fbk.warn       = frame.MWarning;
    motor->fbk.timeout    = (frame.timeout != 0U);
    motor->fbk.online     = true;
    motor->fbk.last_rx_ms = HAL_GetTick();

    /* 电机报硬件故障或触发内部超时保护时，自动断使能防失控 */
    if (motor->fbk.err != 0U || motor->fbk.timeout)
    {
        IM6014_Disable(motor);
    }
}

/**
* 非阻塞发送单台电机，接收标志位置假，先挂起DMA接收再发 发送DMA
* motor 待发送的电机实例指针
*/
static void Send_One(IM6014_Instance *motor)
{
    /* 检查 50ms 通信离线保护 */
    if (motor->fbk.online && (HAL_GetTick() - motor->fbk.last_rx_ms >= IM6014_OFFLINE_MS))
    {
        motor->fbk.online = false;
        IM6014_Disable(motor);
    }

    /* 若串口还残留未完成的收发状态，先干净中止 */
    if (motor->huart->gState != HAL_UART_STATE_READY || motor->huart->RxState != HAL_UART_STATE_READY)
    {
        (void)HAL_UART_Abort(motor->huart);
    }

    /* 打包控制帧并清零回包完成标志 */
    Pack_Motor(motor, tx_buf);
    rx_ok_flag = false;

    /* 先挂起 DMA 空闲接收并关掉半传输中断，再启动 DMA 发送 */
    (void)HAL_UARTEx_ReceiveToIdle_DMA(motor->huart, rx_buf, IM6014_RX_FRAME_SIZE);
    if (motor->huart->hdmarx != NULL)
    {
        __HAL_DMA_DISABLE_IT(motor->huart->hdmarx, DMA_IT_HT); // 防止收到一半(13字节)误进回调
    }
    (void)HAL_UART_Transmit_DMA(motor->huart, tx_buf, IM6014_TX_FRAME_SIZE);

    /* 记下发出时刻，用于 2ms 超时保护 */
    send_tick_ms = HAL_GetTick();
}


/**
* 启动本轮发送：从第 0 台电机开始发出，放在 1ms 周期任务末尾调一次(设置好电机控制模式以及参数后调用)
*/
void IM6014_Start_Send(void)
{
    if (motor_cnt == 0U || send_idx < motor_cnt)
    {
        return; // 无电机或上一轮尚未结束
    }

    send_idx = 0U;
    Send_One(motors[0]);
}

/**
* 主循环非阻塞推进发送：看到回包标志位(接收中断回调中置标志位为真)（或 2ms 超时保护）后立刻发出下一台电机
*/
void IM6014_Poll_Send(void)
{
    /* 本轮所有电机均已发完，直接返回等下一个 1ms */
    if (send_idx >= motor_cnt)
    {
        return;
    }

    /* 既没收到回包标志，也没到 2ms 超时保护：不阻塞主循环直接返回 */
    bool is_timeout = ((HAL_GetTick() - send_tick_ms) >= IM6014_RX_TIMEOUT_MS);
    if (!rx_ok_flag && !is_timeout)
    {
        return;
    }

    /* 若是因超时未回包走到这里，先把当前电机的残留接收清干净 */
    if (!rx_ok_flag)
    {
        (void)HAL_UART_Abort(motors[send_idx]->huart);
    }

    /* 推进到下一台电机；若还有未发的则立即发出 */
    send_idx++;
    if (send_idx < motor_cnt)
    {
        Send_One(motors[send_idx]);
    }
}


/**
* 串口收到回包时调用：校验解包写入对应电机实例，并置标志位通知主循环发下一台
* 参数：huart 触发回调的串口句柄，size DMA 实际收到的字节数
*/
void IM6014_Rx_Callback(UART_HandleTypeDef *huart, uint16_t size)
{
    /* 过滤发送尚未结束时的总线毛刺 */
    if (huart == NULL || huart->gState != HAL_UART_STATE_READY)
    {
        return;
    }

    /* 校验并按回包里的 ID 更新对应电机反馈，完成后置标志位 */
    Unpack_Frame(huart, rx_buf, size);
    rx_ok_flag = true;
}


/* ==================== 电机控制外部调用接口 ==================== */



/**
* 电机实例初始化，并登记到对应串口的电机列表（首次调用会自动清零 DMA 缓冲区）
* 参数：huart 绑定的串口句柄，motor 待初始化的电机实例
* 返回：true 初始化成功，false 参数非法或超出最大挂载数量
*/
bool IM6014_Init(UART_HandleTypeDef *huart,IM6014_Instance *motor)
{
   /* 参数合法性检查 */
    if (huart == NULL || motor == NULL || motor->id > IM6014_MAX_ID || motor_cnt >= IM6014_MAX_MOTORS)
    {
        return false;
    }

    /* 首次调用：清零位于 RAM_D1 的 .dma_buffer（NOLOAD 段上电不自动清零） */
    if (motor_cnt == 0U)
    {
        memset(tx_buf, 0, sizeof(tx_buf));
        memset(rx_buf, 0, sizeof(rx_buf));
    }

    /* 绑定串口、规范化方向，清空运行目标与反馈状态 */
    motor->huart  = huart;
    motor->dir    = (motor->dir < 0) ? -1 : 1;
    motor->enable = false;
    motor->pos    = 0.0f;
    motor->spd    = 0.0f;
    motor->tor    = 0.0f;
    motor->kp     = 0.0f;
    motor->kd     = 0.0f;
    memset(&motor->fbk, 0, sizeof(motor->fbk));

    /* 登记进模块内部列表，初始状态设为空闲（send_idx == motor_cnt） */
    motors[motor_cnt++] = motor;
    send_idx            = motor_cnt;
    return true;
}



/**
* 使能电机进入 FOC 闭环模式（先清空残留控制目标，防止使能瞬间突变）
* 参数：motor 电机实例指针
*/
void IM6014_Enable(IM6014_Instance *motor)
{
    if (motor == NULL)
    {
        return;
    }

    motor->pos    = 0.0f;
    motor->spd    = 0.0f;
    motor->tor    = 0.0f;
    motor->kp     = 0.0f;
    motor->kd     = 0.0f;
    motor->enable = true;
}


/**
* 失能电机，切回停机泄力模式并清空控制目标
*/
void IM6014_Disable(IM6014_Instance *motor)
{
    if (motor == NULL)
    {
        return;
    }

    motor->enable = false;
    motor->pos    = 0.0f;
    motor->spd    = 0.0f;
    motor->tor    = 0.0f;
    motor->kp     = 0.0f;
    motor->kd     = 0.0f;
}

/**
* 设置 MIT 力位混合控制目标（仅在电机使能后生效，均为关节输出端物理量）
* 输出力矩公式：T = tor + kp * (pos - 当前位置) + kd * (spd - 当前速度)
* 参数：pos 目标位置(rad)，spd 目标速度(rad/s)，tor 前馈力矩(Nm)，kp 位置刚度，kd 速度阻尼
*/
void IM6014_Set_Mit(IM6014_Instance *motor, float pos, float spd, float tor, float kp, float kd)
{
    if (motor == NULL || !motor->enable)
    {
        return;
    }

    motor->pos = pos;
    motor->spd = spd;
    motor->tor = tor;
    motor->kp  = kp;
    motor->kd  = kd;
}


/**
* 设置速度控制目标（基于 MIT 模式令 kp = 0、力矩 = 0，靠速度误差乘阻尼 kd 跟踪目标速度）
* 参数：spd 目标速度(rad/s)，kd 速度阻尼系数
*/
void IM6014_Set_Speed(IM6014_Instance *motor, float spd, float kd)
{
    IM6014_Set_Mit(motor, 0.0f, spd, 0.0f, 0.0f, kd);
}


/**
* 设置位置 PD 控制目标（基于 MIT 模式令目标速度 = 0、前馈力矩 = 0，靠 kp 拉向目标位置、kd 抑制超调抖动）
* 参数：pos 目标位置(rad)，kp 位置刚度系数，kd 速度阻尼系数
*/
void IM6014_Set_Pos(IM6014_Instance *motor, float pos, float kp, float kd)
{
    IM6014_Set_Mit(motor, pos, 0.0f, 0.0f, kp, kd);
}


/**
* 设置纯前馈力矩控制目标（基于 MIT 模式令 kp = 0、kd = 0，电机直接按给定力矩输出）
* 参数：tor 目标前馈力矩(Nm)
*/
void IM6014_Set_Torque(IM6014_Instance *motor, float tor)
{
    IM6014_Set_Mit(motor, 0.0f, 0.0f, tor, 0.0f, 0.0f);
}



/* ==================== 状态与反馈查询接口 ==================== */



/**
* 获取电机完整反馈数据包（整包拷贝快照到 out_fbk）
* 参数：motor 电机实例指针，out_fbk 接收反馈数据的结构体指针
*/
void IM6014_Get_Fbk(const IM6014_Instance *motor, IM6014_Fbk_t *out_fbk)
{
    if (out_fbk == NULL)
    {
        return;
    }

    if (motor == NULL)
    {
        memset(out_fbk, 0, sizeof(*out_fbk));
        return;
    }

    *out_fbk = motor->fbk;
}




