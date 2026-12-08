#ifndef IM6014_DRV_H
#define IM6014_DRV_H

#include "im6014_protocol.h"
#include <stdbool.h>
#include <stdint.h>

#define IM6014_DRV_MAX_ID 14U
#define IM6014_DRV_DEFAULT_OFFLINE_MS 50U /*50ms检测是否离线*/

/* 电机驱动状态（对应底层协议 status/mode） */
typedef enum
{
    IM6014_DRV_IDLE = 0, /* 失能泄力 (mode = 0) */
    IM6014_DRV_ENABLED,  /* FOC 使能 (mode = 1) */
    IM6014_DRV_FAULT,    /* 故障保护 (禁止直接使能) */
    IM6014_DRV_OFFLINE   /* 通信离线 (禁止直接使能) */
} IM6014_DrvState_t;

/* 目标控制模式 */
typedef enum
{
    IM6014_CTRL_STOP = 0, /* 纯零输出停止 */
    IM6014_CTRL_MIT,
    IM6014_CTRL_POS,
    IM6014_CTRL_SPD,
    IM6014_CTRL_TOR
} IM6014_CtrlMode_t;

/* 单台电机静态配置（限幅项默认填 0 表示不限幅） */
typedef struct
{
    uint8_t id;          /* 电机 ID: 0~14 */
    int8_t  dir;         /* 安装方向: +1 或 -1（非负默认 +1） */
    float   zero_offset; /* 软件零点偏置 (电机原生系 rad) */
    float   pos_min;     /* 关节最小软限位 (rad, pos_min < pos_max 时生效) */
    float   pos_max;     /* 关节最大软限位 (rad) */
    float   spd_max;     /* 最大速度限幅 (rad/s, > 0 时生效) */
    float   tor_max;     /* 最大力矩限幅 (Nm, > 0 时生效) */
    float   kp_max;      /* 最大刚度限幅 (> 0 时生效) */
    float   kd_max;      /* 最大阻尼限幅 (> 0 时生效) */
    bool    timeout;     /* 电机内部 1s 超时保护开关: false/0 关闭, true/1 开启 */
    uint32_t offline_timeout_ms;/* 通信离线超时时间 (ms) */
} IM6014_Config_t;

/* 单台电机运行实例 */
typedef struct
{
    IM6014_Config_t   cfg;
    IM6014_DrvState_t state;
    IM6014_CtrlMode_t ctrl_mode;

    /* 关节系目标控制量 */
    float target_pos;
    float target_spd;
    float target_tor;
    float target_kp;
    float target_kd;

    /* 关节系反馈量与原生反馈整包 */
    float        fbk_pos;
    float        fbk_spd;
    float        fbk_tor;
    IM6014_Fbk_t raw_fbk;

    bool     online;     /* 当前是否在线 */
    uint32_t last_rx_ms; /* 上次收到有效回包的时间戳 (ms) */
} IM6014_Drv_t;

/* 对外提供的关节系反馈整包 */
typedef struct
{
    float    pos;          /* 关节位置 (rad) */
    float    spd;          /* 关节速度 (rad/s) */
    float    tor;          /* 关节力矩 (Nm) */
    int8_t   temp_driver;  /* 驱动温度 (°C) */
    uint8_t  temp_winding; /* 绕组温度 (°C) */
    float    vol;          /* 母线电压 (V) */
    uint32_t m_error;      /* 硬件错误码 */
    uint16_t m_warning;    /* 硬件警告码 */
    bool     valid;        /* true: 已收到过有效反馈 */
} IM6014_DrvFbk_t;



/**
 * @brief 初始化单台 IM6014 电机实例，清零全部参数并载入配置。
 *
 * @param drv 电机实例指针。
 * @param cfg 静态配置指针。
 * @return true  初始化成功。
 * @return false 参数为空或电机 ID 超出 0~14。
 */
bool IM6014_Drv_Init(IM6014_Drv_t *drv, const IM6014_Config_t *cfg);

/**
 * @brief 使能电机进入 FOC 运行状态（mode = 1），仅允许从 IDLE 切入并清空残留目标。
 */
void IM6014_Drv_Enable(IM6014_Drv_t *drv);

/**
 * @brief 失能电机，清空输出并切回泄力状态（mode = 0）；不覆盖故障/离线状态。
 */
void IM6014_Drv_Disable(IM6014_Drv_t *drv);

/**
 * @brief 纯零输出停止：保持当前使能状态（非 mode = 0），仅将全部目标输出置零。
 */
void IM6014_Drv_Stop(IM6014_Drv_t *drv);

/**
 * @brief 设定 MIT 力位混合控制目标（关节坐标系，仅 ENABLED 状态生效）。
 */
void IM6014_Drv_Set_Mit(IM6014_Drv_t *drv, float pos, float spd, float tor, float kp, float kd);

/**
 * @brief 设定纯前馈力矩控制目标（关节坐标系，仅 ENABLED 状态生效）。
 */
void IM6014_Drv_Set_Torque(IM6014_Drv_t *drv, float tor);

/**
 * @brief 设定位置 PD 控制目标（关节坐标系，仅 ENABLED 状态生效）。
 */
void IM6014_Drv_Set_Pos(IM6014_Drv_t *drv, float pos, float kp, float kd);

/**
 * @brief 设定速度控制目标（关节坐标系，仅 ENABLED 状态生效）。
 */
void IM6014_Drv_Set_Speed(IM6014_Drv_t *drv, float spd, float kd);

/**
 * @brief 手动设置软件零点偏置（电机原生系 rad，仅非 ENABLED 状态允许）。
 *
 * @param drv    电机实例指针。
 * @param offset 零点偏置值（电机原生系 rad）。
 */
void IM6014_Drv_Set_Zero_Offset(IM6014_Drv_t *drv, float offset);

/* --- 状态与反馈查询接口（供上层控制调用） --- */
uint8_t IM6014_Drv_Get_Id(const IM6014_Drv_t *drv);
float   IM6014_Drv_Get_Pos(const IM6014_Drv_t *drv);
float   IM6014_Drv_Get_Spd(const IM6014_Drv_t *drv);
float   IM6014_Drv_Get_Tor(const IM6014_Drv_t *drv);
void    IM6014_Drv_Get_Fbk(const IM6014_Drv_t *drv, IM6014_DrvFbk_t *out_fbk);

/* --- 供 Bus 层收发调用（成对镜像接口） --- */

/**
 * @brief 将驱动状态与关节系目标经安全检查、限幅与极性/零偏换算，导出协议指令。
 */
void IM6014_Drv_Export_Cmd(const IM6014_Drv_t *drv, IM6014_Cmd_t *out_cmd);

/**
 * @brief 导入协议层解包后的反馈，经极性/零偏换算为关节系并更新实例。
 */
void IM6014_Drv_Import_Fbk(IM6014_Drv_t *drv, const IM6014_Fbk_t *fbk,uint32_t now_ms);

/**
 * @brief 电机离线/故障检测与状态更新以及直接提供外部检测的接口
 */
void IM6014_Drv_Watchdog_Tick(IM6014_Drv_t *drv,uint32_t now_ms);
bool IM6014_Drv_Is_Online(const IM6014_Drv_t *drv);
bool IM6014_Drv_Is_Fault(const IM6014_Drv_t *drv);

#endif /* IM6014_DRV_H */
