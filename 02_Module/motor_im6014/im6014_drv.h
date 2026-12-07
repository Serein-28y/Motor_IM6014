#ifndef IM6014_DRV_H
#define IM6014_DRV_H

#include "im6014_protocol.h"
#include <stdbool.h>
#include <stdint.h>

#define IM6014_DRV_DEFAULT_OFFLINE_MS 50U
#define IM6014_DRV_MAX_ID             14U

/* 电机驱动运行状态 */
typedef enum
{
    IM6014_DRV_IDLE = 0, /* 停机锁止 (mode = 0) */
    IM6014_DRV_ENABLED,  /* FOC 使能运行 (mode = 1) */
    IM6014_DRV_FAULT,    /* 硬件报错或超时保护锁存 (强制 mode = 0) */
    IM6014_DRV_OFFLINE   /* 通信看门狗判失联 (强制 mode = 0) */
} IM6014_DrvState_t;

/* 电机目标控制模式 */
typedef enum
{
    IM6014_CTRL_STOP = 0, /* 零输出停机 */
    IM6014_CTRL_MIT,      /* MIT 力位混合控制 */
    IM6014_CTRL_POS,      /* 位置 PD 控制 */
    IM6014_CTRL_SPD,      /* 速度控制 */
    IM6014_CTRL_TOR       /* 纯前馈力矩控制 */
} IM6014_CtrlMode_t;

/* 电机静态配置参数 */
typedef struct
{
    uint8_t  id;                 /* 电机总线 ID: 0~14 */
    int8_t   dir;                /* 极性方向: +1 或 -1 (非负默认 +1) */
    float    zero_offset;        /* 软件零点偏置 (电机原生系 rad) */
    float    pos_min;            /* 关节最小软限位 (rad, pos_min < pos_max 时生效) */
    float    pos_max;            /* 关节最大软限位 (rad) */
    float    spd_max;            /* 最大速度限幅 (rad/s, > 0 时生效) */
    float    tor_max;            /* 最大力矩限幅 (Nm, > 0 时生效) */
    float    kp_max;             /* 最大刚度限幅 (> 0 时生效) */
    float    kd_max;             /* 最大阻尼限幅 (> 0 时生效) */
    uint32_t offline_timeout_ms; /* 离线看门狗阈值 (ms, 0 时默认 50U) */
    bool     enable_hw_timeout;  /* 是否下发协议 timeout=1 开启电机内部 1s 超时保护 */
} IM6014_Config_t;

/* 单台 IM6014 电机运行实例 */
typedef struct
{
    IM6014_Config_t   cfg;
    IM6014_DrvState_t state;
    IM6014_CtrlMode_t ctrl_mode;

    /* 上层设定的关节系目标控制量 */
    float target_pos;
    float target_spd;
    float target_tor;
    float target_kp;
    float target_kd;

    /* 经过极性与零点偏置换算后的关节系反馈 */
    float        pos;
    float        spd;
    float        tor;
    IM6014_Fbk_t raw_fbk;

    bool     online;
    bool     has_rx_once;
    bool     clear_timeout_req;
    uint32_t last_rx_ms;
} IM6014_Drv_t;

/**
 * @brief 初始化单台 IM6014 电机实例。
 *
 * @param drv 电机实例指针。
 * @param cfg 静态配置指针。
 * @return true  初始化成功。
 * @return false 参数无效或电机 ID 超出 0~14 范围。
 */
bool IM6014_Drv_Init(IM6014_Drv_t *drv, const IM6014_Config_t *cfg);

/**
 * @brief 使能电机进入 FOC 运行状态（仅在线且无故障时允许）。
 */
void IM6014_Drv_Enable(IM6014_Drv_t *drv);

/**
 * @brief 失能电机，清零目标输出并切回停机状态。
 */
void IM6014_Drv_Disable(IM6014_Drv_t *drv);

/**
 * @brief 将当前收到过的电机实际位置标定为关节软件零点。
 *
 * @return true  标定成功。
 * @return false 参数无效或尚未收到过任何有效反馈。
 */
bool IM6014_Drv_Set_Zero(IM6014_Drv_t *drv);

/**
 * @brief 请求清除电机内部超时保护锁存（将持续下发 mode=0, timeout=0 直至反馈清零）。
 */
void IM6014_Drv_Clear_Timeout(IM6014_Drv_t *drv);

/**
 * @brief 设定 MIT 力位混合控制目标（关节坐标系）。
 */
void IM6014_Drv_Set_Mit(IM6014_Drv_t *drv, float pos, float spd, float tor, float kp, float kd);

/**
 * @brief 设定位置 PD 控制目标（关节坐标系）。
 */
void IM6014_Drv_Set_Pos(IM6014_Drv_t *drv, float pos, float kp, float kd);

/**
 * @brief 设定速度控制目标（关节坐标系）。
 */
void IM6014_Drv_Set_Speed(IM6014_Drv_t *drv, float spd, float kd);

/**
 * @brief 设定纯前馈力矩控制目标（关节坐标系）。
 */
void IM6014_Drv_Set_Torque(IM6014_Drv_t *drv, float tor);

/**
 * @brief 离线看门狗周期检查，超时未收包时判离线并强制撤回输出。
 */
void IM6014_Drv_Watchdog_Tick(IM6014_Drv_t *drv, uint32_t now_ms);

/* 状态与反馈查询接口 */
uint8_t             IM6014_Drv_Get_Id(const IM6014_Drv_t *drv);
bool                IM6014_Drv_Is_Online(const IM6014_Drv_t *drv);
bool                IM6014_Drv_Has_Fault(const IM6014_Drv_t *drv);
const IM6014_Fbk_t *IM6014_Drv_Get_Raw_Fbk(const IM6014_Drv_t *drv);

/**
 * @brief 由 im6014_bus 在发包前调用，生成带安全限幅与极性/零偏换算的协议指令。
 */
void IM6014_Drv_Build_Cmd(const IM6014_Drv_t *drv, IM6014_Cmd_t *out_cmd);

/**
 * @brief 由 im6014_bus 在收包校验通过后调用，更新反馈、喂狗并检测故障。
 */
void IM6014_Drv_On_Feedback(IM6014_Drv_t *drv, const IM6014_Fbk_t *fbk, uint32_t now_ms);

#endif /* IM6014_DRV_H */
