#ifndef IM6014_H
#define IM6014_H

#include "stm32h7xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

/* ==================== 工程可调配置宏 ==================== */
#define IM6014_MAX_BUS_NUM        2U      // 主控最多启用几路 RS485 串口驱动 IM6014
#define IM6014_MAX_MOTOR_PER_BUS  4U      // 单路 RS485 总线最多挂载几台电机
#define IM6014_MAX_MOTORS         (IM6014_MAX_BUS_NUM * IM6014_MAX_MOTOR_PER_BUS) // 系统最多注册电机总数
#define IM6014_RX_TIMEOUT_MS      2U      // 单台电机等待回包超时保护 (ms，至少 2ms 防 1ms 跳变边界误判)
#define IM6014_OFFLINE_MS         50U     // 连续多久未收到有效回包判定为离线并自动泄力 (ms)
/* ======================================================== */

/* ==================== 协议固定常数宏 ==================== */
#define IM6014_TX_FRAME_SIZE      20U     // 控制发送帧长度 (字节)
#define IM6014_RX_FRAME_SIZE      26U     // 反馈接收帧长度 (字节)
#define IM6014_TX_HEAD0           0xFEU   // 发送帧头第 0 字节
#define IM6014_TX_HEAD1           0xEEU   // 发送帧头第 1 字节
#define IM6014_RX_HEAD0           0xFCU   // 接收帧头第 0 字节
#define IM6014_RX_HEAD1           0xEEU   // 接收帧头第 1 字节
#define IM6014_MAX_ID             14U     // 单机有效 ID 上限 (0~14，15 为广播无回包)

#define IM6014_PI                 3.14159265358979323846f
#define IM6014_GEAR_RATIO         (38.0f / 3.0f) // 行星减速比 38/3
#define IM6014_TOR_SCALE          2560.0f // 转子扭矩刻度：2560 = 1 Nm
#define IM6014_SPD_SCALE          64.0f   // 转子速度刻度：64 / (2*pi) = 1 rad/s
#define IM6014_POS_SCALE          32768.0f// 转子位置刻度：32768 / (2*pi) = 1 rad
#define IM6014_KP_SCALE           12800.0f// 转子位置刚度刻度：12800 = 1
#define IM6014_KD_SCALE           51200.0f// 转子速度阻尼刻度：51200 = 1
#define IM6014_VOL_SCALE          2.0f    // 电压反馈刻度：2 = 1 V
/* ======================================================== */

/* ==================== 协议原始字节流结构体 ==================== */
#pragma pack(push, 1)

/* 发送控制原始帧（20 字节，含帧头参与 CRC32） */
typedef struct
{
    uint8_t  head[2];     // 0xFE, 0xEE
    uint8_t  id      : 4; // 电机 ID: 0~14
    uint8_t  status  : 3; // 工作模式: 0 停机泄力, 1 FOC 闭环
    uint8_t  timeout : 1; // 1s 超时保护: 0 关闭/清除, 1 开启
    uint8_t  res;         // 保留位
    int16_t  tor_des;     // 转子前馈力矩
    int16_t  spd_des;     // 转子目标速度
    int32_t  pos_des;     // 转子目标位置
    int16_t  k_pos;       // 转子位置刚度
    int16_t  k_spd;       // 转子速度阻尼
    uint32_t CRC32;       // CRC32-MPEG2（校验字节 0~15，共 4 个字）
} IM6014_TxFrame_t;

/* 电机反馈原始帧（26 字节，帧头不参与 CRC32） */
typedef struct
{
    uint8_t  head[2];      // 0xFC, 0xEE
    uint8_t  id       : 4; // 电机 ID
    uint8_t  status   : 3; // 当前模式
    uint8_t  timeout  : 1; // 0 正常, 1 触发超时保护
    int8_t   temp1;        // 驱动器温度 (°C)
    uint8_t  temp2;        // 绕组温度 (°C)
    uint8_t  vol;          // 端电压 (vol / 2.0 V)
    int16_t  torque;       // 当前转子力矩
    int16_t  speed;        // 当前转子速度
    int32_t  pos;          // 当前转子位置
    uint32_t MError;       // 错误码 (0 正常)
    uint16_t RES1     : 13;// 保留
    uint16_t MWarning : 3; // 警告码 (0 正常)
    uint16_t RES2;         // 保留
    uint32_t CRC32;        // CRC32-MPEG2（校验字节 2~21，共 5 个字）
} IM6014_RxFrame_t;

#pragma pack(pop)

_Static_assert(sizeof(IM6014_TxFrame_t) == IM6014_TX_FRAME_SIZE, "TxFrame size error");
_Static_assert(sizeof(IM6014_RxFrame_t) == IM6014_RX_FRAME_SIZE, "RxFrame size error");
/* ============================================================ */

/* 电机反馈数据包（所有反馈量打包在一起，嵌在 IM6014_Instance 中） */
typedef struct
{
    bool     online;           // 当前是否在线
    bool     timeout;          // 电机反馈是否触发了内部硬件 1s 超时保护
    float    pos;              // 关节实际位置 (rad)
    float    spd;              // 关节实际速度 (rad/s)
    float    tor;              // 关节实际力矩 (Nm)
    float    vol;              // 母线电压 (V)
    int8_t   temp_drv;         // 驱动温度 (°C)
    uint8_t  temp_mos;         // 绕组温度 (°C)
    uint32_t err;              // 电机硬件错误码 (0 正常)
    uint16_t warn;             // 电机硬件警告码 (0 正常)
    uint32_t last_rx_ms;       // 上次收到有效回包的时间戳 (ms)
} IM6014_Fbk_t;

/* 单台 IM6014 电机实例（一台物理电机一一对应一个实例） */
typedef struct
{
    /* 静态配置（定义实例时初始化填写） */
    UART_HandleTypeDef *huart; // 绑定的串口句柄（由 IM6014_Init 写入）
    uint8_t  id;               // 电机 ID (0 ~ 14)
    int8_t   dir;              // 安装方向 (+1 或 -1，填 0 默认按 +1 处理)
    float    zero;             // 软件零点偏置 (电机输出端原生系 rad)
    bool     timeout;          // 电机内部硬件 1s 超时保护开关 (false: 关闭, true: 开启)
    float    pos_min;          // 关节最小软限位 (rad，pos_min < pos_max 时生效)
    float    pos_max;          // 关节最大软限位 (rad)
    float    spd_max;          // 最大速度限幅 (rad/s，> 0 时生效)
    float    tor_max;          // 最大力矩限幅 (Nm，> 0 时生效)
    float    kp_max;           // 最大刚度限幅 (> 0 时生效)
    float    kd_max;           // 最大阻尼限幅 (> 0 时生效)

    /* 控制目标（上层调用接口写入） */
    bool     enable;           // true: FOC 闭环模式，false: 停机泄力模式
    float    pos;              // 关节目标位置 (rad)
    float    spd;              // 关节目标速度 (rad/s)
    float    tor;              // 关节前馈力矩 (Nm)
    float    kp;               // 关节位置刚度
    float    kd;               // 关节速度阻尼

    /* 反馈数据包（接收回调解包后自动更新） */
    IM6014_Fbk_t fbk;
} IM6014_Instance;


void IM6014_Start_Send(void);//从第0台电机开始发送
void IM6014_Poll_Send(void);//主程序推进发送，上一个电机接收完成接着发送下一个
void IM6014_Rx_Callback(UART_HandleTypeDef *huart, uint16_t size);//接收中断回调函数，接收完反馈帧置标志位给下一个电机

bool IM6014_Init(UART_HandleTypeDef *huart,IM6014_Instance *motor);
void IM6014_Enable(IM6014_Instance *motor);
void IM6014_Disable(IM6014_Instance *motor);
void IM6014_Set_Mit(IM6014_Instance *motor, float pos, float spd, float tor, float kp, float kd);
void IM6014_Set_Speed(IM6014_Instance *motor, float spd, float kd);
void IM6014_Set_Pos(IM6014_Instance *motor, float pos, float kp, float kd);
void IM6014_Set_Torque(IM6014_Instance *motor, float tor);

void IM6014_Get_Fbk(const IM6014_Instance *motor, IM6014_Fbk_t *out_fbk);





#endif /* IM6014_H */
