#include "im6014_drv.h"
#include <stddef.h>
#include <string.h>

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

static float Clamp_Sym(float val, float abs_max)
{
    if (abs_max <= 0.0f)
    {
        return val;
    }
    return Clamp_Range(val, -abs_max, abs_max);
}

static void IM6014_Drv_Reset_Targets(IM6014_Drv_t *drv)
{
    drv->ctrl_mode  = IM6014_CTRL_STOP;
    drv->target_pos = 0.0f;
    drv->target_spd = 0.0f;
    drv->target_tor = 0.0f;
    drv->target_kp  = 0.0f;
    drv->target_kd  = 0.0f;
}

bool IM6014_Drv_Init(IM6014_Drv_t *drv, const IM6014_Config_t *cfg)
{
    if (drv == NULL || cfg == NULL || cfg->id > IM6014_DRV_MAX_ID)
    {
        return false;
    }

    memset(drv, 0, sizeof(*drv));
    drv->cfg = *cfg;
    drv->cfg.dir = (cfg->dir < 0) ? -1 : 1;

    if (drv->cfg.offline_timeout_ms == 0U)
    {
        drv->cfg.offline_timeout_ms = IM6014_DRV_DEFAULT_OFFLINE_MS;
    }

    drv->state = IM6014_DRV_IDLE;
    IM6014_Drv_Reset_Targets(drv);

    return true;
}

void IM6014_Drv_Enable(IM6014_Drv_t *drv)
{
    if (drv == NULL)
    {
        return;
    }

    if (drv->online && drv->state != IM6014_DRV_FAULT)
    {
        drv->state = IM6014_DRV_ENABLED;
    }
}

void IM6014_Drv_Disable(IM6014_Drv_t *drv)
{
    if (drv == NULL)
    {
        return;
    }

    IM6014_Drv_Reset_Targets(drv);
    if (drv->state == IM6014_DRV_ENABLED)
    {
        drv->state = IM6014_DRV_IDLE;
    }
}

bool IM6014_Drv_Set_Zero(IM6014_Drv_t *drv)
{
    if (drv == NULL || !drv->has_rx_once)
    {
        return false;
    }

    drv->cfg.zero_offset = drv->raw_fbk.output_pos;
    drv->pos             = 0.0f;
    drv->target_pos      = 0.0f;
    return true;
}

void IM6014_Drv_Clear_Timeout(IM6014_Drv_t *drv)
{
    if (drv == NULL)
    {
        return;
    }

    IM6014_Drv_Reset_Targets(drv);
    drv->clear_timeout_req = true;
    if (drv->state == IM6014_DRV_ENABLED)
    {
        drv->state = IM6014_DRV_IDLE;
    }
}






void IM6014_Drv_Set_Mit(IM6014_Drv_t *drv, float pos, float spd, float tor, float kp, float kd)
{
    if (drv == NULL)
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

void IM6014_Drv_Set_Pos(IM6014_Drv_t *drv, float pos, float kp, float kd)
{
    IM6014_Drv_Set_Mit(drv, pos, 0.0f, 0.0f, kp, kd);
    if (drv != NULL)
    {
        drv->ctrl_mode = IM6014_CTRL_POS;
    }
}

void IM6014_Drv_Set_Speed(IM6014_Drv_t *drv, float spd, float kd)
{
    IM6014_Drv_Set_Mit(drv, 0.0f, spd, 0.0f, 0.0f, kd);
    if (drv != NULL)
    {
        drv->ctrl_mode = IM6014_CTRL_SPD;
    }
}

void IM6014_Drv_Set_Torque(IM6014_Drv_t *drv, float tor)
{
    IM6014_Drv_Set_Mit(drv, 0.0f, 0.0f, tor, 0.0f, 0.0f);
    if (drv != NULL)
    {
        drv->ctrl_mode = IM6014_CTRL_TOR;
    }
}




void IM6014_Drv_Watchdog_Tick(IM6014_Drv_t *drv, uint32_t now_ms)
{
    if (drv == NULL || !drv->online)
    {
        return;
    }

    if ((uint32_t)(now_ms - drv->last_rx_ms) >= drv->cfg.offline_timeout_ms)
    {
        drv->online = false;
        drv->state  = IM6014_DRV_OFFLINE;
        IM6014_Drv_Reset_Targets(drv);
    }
}

uint8_t IM6014_Drv_Get_Id(const IM6014_Drv_t *drv)
{
    return (drv != NULL) ? drv->cfg.id : 0U;
}



bool IM6014_Drv_Is_Online(const IM6014_Drv_t *drv)
{
    return (drv != NULL) ? drv->online : false;
}

bool IM6014_Drv_Has_Fault(const IM6014_Drv_t *drv)
{
    return (drv != NULL) ? (drv->state == IM6014_DRV_FAULT) : true;
}



const IM6014_Fbk_t *IM6014_Drv_Get_Raw_Fbk(const IM6014_Drv_t *drv)
{
    return (drv != NULL) ? &drv->raw_fbk : NULL;
}

void IM6014_Drv_Build_Cmd(const IM6014_Drv_t *drv, IM6014_Cmd_t *out_cmd)
{
    if (drv == NULL || out_cmd == NULL)
    {
        return;
    }

    memset(out_cmd, 0, sizeof(*out_cmd));
    out_cmd->id      = drv->cfg.id;
    out_cmd->timeout = (!drv->clear_timeout_req && drv->cfg.enable_hw_timeout) ? 1U : 0U;

    /* 未使能或正在清超时锁存时，强制下发停机保护帧 */
    if (drv->state != IM6014_DRV_ENABLED || drv->ctrl_mode == IM6014_CTRL_STOP || drv->clear_timeout_req)
    {
        out_cmd->mode = 0U;
        return;
    }

    float pos_cmd = drv->target_pos;
    float spd_cmd = drv->target_spd;
    float tor_cmd = drv->target_tor;
    float kp_cmd  = (drv->target_kp < 0.0f) ? 0.0f : drv->target_kp;
    float kd_cmd  = (drv->target_kd < 0.0f) ? 0.0f : drv->target_kd;

    if ((drv->ctrl_mode == IM6014_CTRL_MIT || drv->ctrl_mode == IM6014_CTRL_POS) &&
        (drv->cfg.pos_min < drv->cfg.pos_max))
    {
        pos_cmd = Clamp_Range(pos_cmd, drv->cfg.pos_min, drv->cfg.pos_max);
    }
    spd_cmd = Clamp_Sym(spd_cmd, drv->cfg.spd_max);
    tor_cmd = Clamp_Sym(tor_cmd, drv->cfg.tor_max);

    if (drv->cfg.kp_max > 0.0f && kp_cmd > drv->cfg.kp_max)
    {
        kp_cmd = drv->cfg.kp_max;
    }
    if (drv->cfg.kd_max > 0.0f && kd_cmd > drv->cfg.kd_max)
    {
        kd_cmd = drv->cfg.kd_max;
    }

    const float dir_f = (float)drv->cfg.dir;
    out_cmd->mode       = 1U;
    out_cmd->output_pos = (drv->ctrl_mode == IM6014_CTRL_MIT || drv->ctrl_mode == IM6014_CTRL_POS)
                              ? (pos_cmd * dir_f + drv->cfg.zero_offset)
                              : 0.0f;
    out_cmd->output_spd = spd_cmd * dir_f;
    out_cmd->output_tor = tor_cmd * dir_f;
    out_cmd->kp         = kp_cmd;
    out_cmd->kd         = kd_cmd;
}

void IM6014_Drv_On_Feedback(IM6014_Drv_t *drv, const IM6014_Fbk_t *fbk, uint32_t now_ms)
{
    if (drv == NULL || fbk == NULL || !fbk->valid)
    {
        return;
    }

    const float dir_f = (float)drv->cfg.dir;
    drv->raw_fbk      = *fbk;
    drv->pos          = (fbk->output_pos - drv->cfg.zero_offset) * dir_f;
    drv->spd          = fbk->output_spd * dir_f;
    drv->tor          = fbk->output_tor * dir_f;
    drv->online       = true;
    drv->has_rx_once  = true;
    drv->last_rx_ms   = now_ms;

    if (drv->clear_timeout_req && fbk->timeout == 0U)
    {
        drv->clear_timeout_req = false;
    }

    if (fbk->m_error != 0U || fbk->timeout != 0U)
    {
        drv->state = IM6014_DRV_FAULT;
        IM6014_Drv_Reset_Targets(drv);
    }
    else if (drv->state == IM6014_DRV_FAULT || drv->state == IM6014_DRV_OFFLINE)
    {
        /* 断线或故障恢复后退回 IDLE，等待上层显式再使能 */
        drv->state = IM6014_DRV_IDLE;
    }
}
