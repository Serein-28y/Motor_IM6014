#include "im6014_drv.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

/* 统一清空控制模式与全部目标输出 */
static void IM6014_Drv_Clear_Output(IM6014_Drv_t *drv)
{
    drv->ctrl_mode  = IM6014_CTRL_STOP;
    drv->target_pos = 0.0f;
    drv->target_spd = 0.0f;
    drv->target_tor = 0.0f;
    drv->target_kp  = 0.0f;
    drv->target_kd  = 0.0f;
}

/* 电机初始化 */
bool IM6014_Drv_Init(IM6014_Drv_t *drv, const IM6014_Config_t *cfg)
{
    if (drv == NULL || cfg == NULL || cfg->id > IM6014_DRV_MAX_ID)
    {
        return false;
    }
    
    memset(drv, 0, sizeof(*drv));
    drv->cfg     = *cfg;
    drv->cfg.dir = (cfg->dir < 0) ? -1 : 1;
    if(drv->cfg.offline_timeout_ms == 0)
    {
        drv->cfg.offline_timeout_ms = IM6014_DRV_DEFAULT_OFFLINE_MS;
    }
    drv->state   = IM6014_DRV_IDLE;
    IM6014_Drv_Clear_Output(drv);

    return true;
}

/* 电机进入 FOC 模式 */
void IM6014_Drv_Enable(IM6014_Drv_t *drv)
{
    if (drv == NULL)
    {
        return;
    }

    /* 仅允许从 IDLE 切入 ENABLED，自动拦截 FAULT/OFFLINE，且重复调用不会误清运行中的目标 */
    if (drv->online && drv->state == IM6014_DRV_IDLE)
    {
        IM6014_Drv_Clear_Output(drv);
        drv->state = IM6014_DRV_ENABLED;
    }
}

/* 退出 FOC 模式 */
void IM6014_Drv_Disable(IM6014_Drv_t *drv)
{
    if (drv == NULL)
    {
        return;
    }

    IM6014_Drv_Clear_Output(drv);
    if (drv->state == IM6014_DRV_ENABLED)
    {
        drv->state = IM6014_DRV_IDLE;
    }
}

/* 纯零输出停止（保持当前使能状态） */
void IM6014_Drv_Stop(IM6014_Drv_t *drv)
{
    if (drv == NULL)
    {
        return;
    }

    IM6014_Drv_Clear_Output(drv);
}

/* MIT 力位混合控制 */
void IM6014_Drv_Set_Mit(IM6014_Drv_t *drv, float pos, float spd, float tor, float kp, float kd)
{
    if (drv == NULL || drv->state != IM6014_DRV_ENABLED)
    {
        return;
    }

    drv->ctrl_mode  = IM6014_CTRL_MIT;
    drv->target_pos = pos;
    drv->target_spd = spd;
    drv->target_tor = tor;
    drv->target_kp  = kp;
    drv->target_kd  = kd;
}

/* 纯力矩控制 */
void IM6014_Drv_Set_Torque(IM6014_Drv_t *drv, float tor)
{
    if (drv == NULL || drv->state != IM6014_DRV_ENABLED)
    {
        return;
    }

    IM6014_Drv_Set_Mit(drv, 0.0f, 0.0f, tor, 0.0f, 0.0f);
    drv->ctrl_mode = IM6014_CTRL_TOR;
}

/* 位置控制 */
void IM6014_Drv_Set_Pos(IM6014_Drv_t *drv, float pos, float kp, float kd)
{
    if (drv == NULL || drv->state != IM6014_DRV_ENABLED)
    {
        return;
    }

    IM6014_Drv_Set_Mit(drv, pos, 0.0f, 0.0f, kp, kd);
    drv->ctrl_mode = IM6014_CTRL_POS;
}

/* 速度控制 */
void IM6014_Drv_Set_Speed(IM6014_Drv_t *drv, float spd, float kd)
{
    if (drv == NULL || drv->state != IM6014_DRV_ENABLED)
    {
        return;
    }

    IM6014_Drv_Set_Mit(drv, 0.0f, spd, 0.0f, 0.0f, kd);
    drv->ctrl_mode = IM6014_CTRL_SPD;
}

/* 区间限幅辅助函数 */
static float Clamp_Range(float val, float min_val, float max_val)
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

/* 手动设置软件零点偏置（电机原生系 rad，仅非 ENABLED 状态允许） */
void IM6014_Drv_Set_Zero_Offset(IM6014_Drv_t *drv, float offset)
{
    if (drv == NULL || !isfinite(offset) || drv->state == IM6014_DRV_ENABLED)
    {
        return;
    }

    drv->cfg.zero_offset = offset;
    
}

/* 导出带安全兜底、软件限幅与极性/零偏换算的协议指令 */
void IM6014_Drv_Export_Cmd(const IM6014_Drv_t *drv, IM6014_Cmd_t *out_cmd)
{
    if (drv == NULL || out_cmd == NULL)
    {
        return;
    }

    memset(out_cmd, 0, sizeof(*out_cmd));
    out_cmd->id      = drv->cfg.id;
    out_cmd->timeout = drv->cfg.timeout ? 1U : 0U;

    /* 非使能态（IDLE / FAULT / OFFLINE）强制下发停机泄力帧 */
    if (drv->state != IM6014_DRV_ENABLED)
    {
        out_cmd->mode = 0U;
        return;
    }

    /* 异常浮点（NaN / Inf）兜底保护：直接下发停机帧 */
    if (!isfinite(drv->target_pos) || !isfinite(drv->target_spd) ||
        !isfinite(drv->target_tor) || !isfinite(drv->target_kp) ||
        !isfinite(drv->target_kd))
    {
        out_cmd->mode = 0U;
        return;
    }

    /* 纯零输出停止：保持 mode = 1（不断 FOC），其余输出保持 memset 后的 0 */
    if (drv->ctrl_mode == IM6014_CTRL_STOP)
    {
        out_cmd->mode = 1U;
        return;
    }

    float pos_cmd = drv->target_pos;
    float spd_cmd = drv->target_spd;
    float tor_cmd = drv->target_tor;
    float kp_cmd  = (drv->target_kp < 0.0f) ? 0.0f : drv->target_kp;
    float kd_cmd  = (drv->target_kd < 0.0f) ? 0.0f : drv->target_kd;

    /* 软件限幅（cfg 对应项默认 0 时不生效） */
    if ((drv->ctrl_mode == IM6014_CTRL_MIT || drv->ctrl_mode == IM6014_CTRL_POS) &&
        (drv->cfg.pos_min < drv->cfg.pos_max))
    {
        pos_cmd = Clamp_Range(pos_cmd, drv->cfg.pos_min, drv->cfg.pos_max);
    }
    if (drv->cfg.spd_max > 0.0f)
    {
        spd_cmd = Clamp_Range(spd_cmd, -drv->cfg.spd_max, drv->cfg.spd_max);
    }
    if (drv->cfg.tor_max > 0.0f)
    {
        tor_cmd = Clamp_Range(tor_cmd, -drv->cfg.tor_max, drv->cfg.tor_max);
    }
    if (drv->cfg.kp_max > 0.0f && kp_cmd > drv->cfg.kp_max)
    {
        kp_cmd = drv->cfg.kp_max;
    }
    if (drv->cfg.kd_max > 0.0f && kd_cmd > drv->cfg.kd_max)
    {
        kd_cmd = drv->cfg.kd_max;
    }

    /* 关节系 -> 电机原生系换算 */
    const float dir_f   = (float)drv->cfg.dir;
    out_cmd->mode       = 1U;
    out_cmd->output_pos = (drv->ctrl_mode == IM6014_CTRL_MIT || drv->ctrl_mode == IM6014_CTRL_POS)
                              ? (pos_cmd * dir_f + drv->cfg.zero_offset)
                              : 0.0f;
    out_cmd->output_spd = spd_cmd * dir_f;
    out_cmd->output_tor = tor_cmd * dir_f;
    out_cmd->kp         = kp_cmd;
    out_cmd->kd         = kd_cmd;
}

/* 导入协议层解包后的反馈，换算为关节系并更新实例 */
void IM6014_Drv_Import_Fbk(IM6014_Drv_t *drv, const IM6014_Fbk_t *fbk,uint32_t now_ms)
{
    if (drv == NULL || fbk == NULL || !fbk->valid)
    {
        return;
    }

    const float dir_f = (float)drv->cfg.dir;
    drv->raw_fbk      = *fbk;
    drv->fbk_pos      = (fbk->output_pos - drv->cfg.zero_offset) * dir_f;
    drv->fbk_spd      = fbk->output_spd * dir_f;
    drv->fbk_tor      = fbk->output_tor * dir_f;
    drv->online       = true;
    drv->last_rx_ms  = now_ms;
/*从电机反馈回的数据中检测是否出现故障以及是否超时(由电机内部硬件检测出)*/
    if(fbk->m_error !=0 || fbk->timeout !=0)
    {
        drv->state = IM6014_DRV_FAULT;
        IM6014_Drv_Clear_Output(drv);
    }else if(drv->state == IM6014_DRV_FAULT || drv->state == IM6014_DRV_OFFLINE)
    {
        /* 恢复后退回 IDLE，不会自动暴走，等上层显式再调 Enable */
        drv->state = IM6014_DRV_IDLE;
    }
}

/* 获取电机 ID */
uint8_t IM6014_Drv_Get_Id(const IM6014_Drv_t *drv)
{
    return (drv != NULL) ? drv->cfg.id : 0U;
}

/* 获取关节系位置反馈 (rad) */
float IM6014_Drv_Get_Pos(const IM6014_Drv_t *drv)
{
    return (drv != NULL) ? drv->fbk_pos : 0.0f;
}

/* 获取关节系速度反馈 (rad/s) */
float IM6014_Drv_Get_Spd(const IM6014_Drv_t *drv)
{
    return (drv != NULL) ? drv->fbk_spd : 0.0f;
}

/* 获取关节系力矩反馈 (Nm) */
float IM6014_Drv_Get_Tor(const IM6014_Drv_t *drv)
{
    return (drv != NULL) ? drv->fbk_tor : 0.0f;
}

/* 获取关节系完整反馈快照 */
void IM6014_Drv_Get_Fbk(const IM6014_Drv_t *drv, IM6014_DrvFbk_t *out_fbk)
{
    if (out_fbk == NULL)
    {
        return;
    }

    memset(out_fbk, 0, sizeof(*out_fbk));
    if (drv == NULL)
    {
        return;
    }

    out_fbk->pos          = drv->fbk_pos;
    out_fbk->spd          = drv->fbk_spd;
    out_fbk->tor          = drv->fbk_tor;
    out_fbk->temp_driver  = drv->raw_fbk.temp_driver;
    out_fbk->temp_winding = drv->raw_fbk.temp_winding;
    out_fbk->vol          = drv->raw_fbk.vol;
    out_fbk->m_error      = drv->raw_fbk.m_error;
    out_fbk->m_warning    = drv->raw_fbk.m_warning;
    out_fbk->valid        = drv->raw_fbk.valid;
}
/*需要进行轮询检测：每1ms进行*/
void IM6014_Drv_Watchdog_Tick(IM6014_Drv_t *drv,uint32_t now_ms)
{
    if(drv == NULL|| drv->online == false)
    {
        return;
    }
    if(now_ms - drv->last_rx_ms >= drv->cfg.offline_timeout_ms)
    {
        drv->online = false;
        drv->state = IM6014_DRV_OFFLINE;
        IM6014_Drv_Clear_Output(drv);
    }
}

//由外部直接调用检测
/* 检查电机是否在线 */
bool IM6014_Drv_Is_Online(const IM6014_Drv_t *drv)
{
    return (drv != NULL) ? drv->online : false;
}
/* 检查电机是否故障 */
bool IM6014_Drv_Is_Fault(const IM6014_Drv_t *drv)
{
    return (drv != NULL) ? (drv->state == IM6014_DRV_FAULT) : false;
}