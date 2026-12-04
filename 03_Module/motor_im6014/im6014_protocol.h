#ifndef IM6014_PROTOCOL_H
#define IM6014_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#define IM6014_TX_FRAME_SIZE 20U
#define IM6014_RX_FRAME_SIZE 26U
/*帧头：Tx：参与CRC校验 Rx：不参与CRC校验*/
#define IM6014_TX_HEAD0      0xFEU
#define IM6014_TX_HEAD1      0xEEU
#define IM6014_RX_HEAD0      0xFCU
#define IM6014_RX_HEAD1      0xEEU

#define IM6014_PI            3.14159265358979323846f
#define IM6014_GEAR_RATIO    (38.0f / 3.0f)

#pragma pack(push, 1)/*允许横跨字的边界，不插入空字节与串口数据流对应*/

/* 控制命令原始帧（20 字节，head 参与 CRC32） */
typedef struct
{
    uint8_t  head[2];     /* 0xFE, 0xEE */
    uint8_t  id      : 4; /* 电机 ID: 0~14，15 为广播（无返回） */
    uint8_t  status  : 3; /* 工作模式: 0 停机, 1 FOC, 2~7 保留 */
    uint8_t  timeout : 1; /* 超时保护: 0 关闭, 1 开启（超 1s 未收指令进停机） */
    uint8_t  res;         /* 保留 */
    int16_t  tor_des;     /* 转子前馈扭矩: -32768~32767, 2560 = 1 Nm */
    int16_t  spd_des;     /* 转子目标速度: -32768~32767, 64/(2π) = 1 rad/s */
    int32_t  pos_des;     /* 转子目标位置: -2147483648~2147483647, 32768/(2π) = 1 rad */
    int16_t  k_pos;       /* 转子位置刚度: 0~32767, 12800 = 1 */
    int16_t  k_spd;       /* 转子速度刚度: 0~32767, 51200 = 1 */
    uint32_t CRC32;       /* CRC32-MPEG2（校验字节 0~15） */
} IM6014_TxFrame_t;

/* 电机反馈原始帧（26 字节，head 不参与 CRC32，无 NoUse[2]） */
typedef struct
{
    uint8_t  head[2];      /* 0xFC, 0xEE */
    uint8_t  id       : 4; /* 电机 ID: 0~14，15 保留 */
    uint8_t  status   : 3; /* 工作模式: 0 停机(上电默认), 1 FOC, 2~7 保留 */
    uint8_t  timeout  : 1; /* 0 正常, 1 触发超时保护（需控制位发 0 清除） */
    int8_t   temp1;        /* 驱动温度: -100~127 °C (-128~-101 保留) */
    uint8_t  temp2;        /* 绕组温度: 0~255 °C */
    uint8_t  vol;          /* 电机端电压: 0~255, 2 表示 1 V (0~127.5 V) */
    int16_t  torque;       /* 当前转子扭矩: -32768~32767, 2560 = 1 Nm */
    int16_t  speed;        /* 当前转子速度: -32768~32767, 64/(2π) = 1 rad/s */
    int32_t  pos;          /* 当前转子位置: -2147483648~2147483647, 32768/(2π) = 1 rad */
    uint32_t MError;       /* 错误码: 0 正常，按位表示（触发后自动停机） */
    uint16_t RES1     : 13;/* 保留 */
    uint16_t MWarning : 3; /* 警告码: 0 正常，按位表示 */
    uint16_t RES2;         /* 保留 */
    uint32_t CRC32;        /* CRC32-MPEG2（校验字节 2~21 共 20 字节） */
} IM6014_RxFrame_t;

#pragma pack(pop)/*恢复默认对齐规则*/

_Static_assert(sizeof(IM6014_TxFrame_t) == IM6014_TX_FRAME_SIZE, "IM6014_TxFrame_t must be 20 bytes");
_Static_assert(sizeof(IM6014_RxFrame_t) == IM6014_RX_FRAME_SIZE, "IM6014_RxFrame_t must be 26 bytes");

/* 用户下发控制参数（输出端物理量） */
typedef struct
{
    uint8_t id;          /* 电机 ID: 0~14 (15 为广播) */
    uint8_t mode;        /* 0: 停机, 1: FOC 闭环 */
    uint8_t timeout;     /* 0: 关闭超时保护, 1: 开启 */
    float   output_tor;  /* 输出端力矩 (Nm) */
    float   output_spd;  /* 输出端速度 (rad/s) */
    float   output_pos;  /* 输出端位置 (rad) */
    float   kp;          /* 输出端位置刚度 (0 ~ 410.725243) */
    float   kd;          /* 输出端速度阻尼 (0 ~ 102.681311) */
} IM6014_Cmd_t;

/* 解码后的电机反馈参数（输出端物理量） */
typedef struct
{
    uint8_t  id;           /* 电机 ID */
    uint8_t  mode;         /* 当前模式: 0 停机, 1 FOC */
    uint8_t  timeout;      /* 0: 正常, 1: 触发超时保护 */
    int8_t   temp_driver;  /* 驱动温度 (°C) */
    uint8_t  temp_winding; /* 绕组温度 (°C) */
    float    vol;          /* 电机端电压 (V) */
    uint32_t m_error;      /* 错误码 */
    uint16_t m_warning;    /* 警告码 */
    float    output_tor;   /* 输出端实际力矩 (Nm) */
    float    output_spd;   /* 输出端实际速度 (rad/s) */
    float    output_pos;   /* 输出端实际位置 (rad) */
    bool     valid;        /* true: 本次接收校验通过, false: 长度/帧头/CRC 错误 */
} IM6014_Fbk_t;

/**
 * @brief 将用户控制参数打包为 20 字节协议帧（含 CRC32-MPEG2）。
 *
 * @param cmd    输入控制指令（输出端物理量）。
 * @param tx_buf 输出发送缓冲区（至少 IM6014_TX_FRAME_SIZE 字节）。
 */
void IM6014_Pack_Cmd(const IM6014_Cmd_t *cmd, uint8_t *tx_buf);

/**
 * @brief 校验并解码 26 字节电机反馈帧为输出端物理量。
 *
 * @param rx_buf 接收字节缓冲区。
 * @param rx_len 实际接收字节数。
 * @param fbk    输出反馈结构体（校验失败时仅将 valid 置为 false，不覆盖历史物理量）。
 * @return true  帧长、帧头与 CRC32 均校验通过。
 * @return false 校验失败。
 */
bool IM6014_Unpack_Fbk(const uint8_t *rx_buf, uint16_t rx_len, IM6014_Fbk_t *fbk);

#endif /* IM6014_PROTOCOL_H */
