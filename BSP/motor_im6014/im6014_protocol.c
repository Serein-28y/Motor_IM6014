#include "im6014_protocol.h"
#include "im6014_crc32.h"
#include <string.h>

#define IM6014_TOR_SCALE 2560.0f
#define IM6014_SPD_SCALE 64.0f
#define IM6014_POS_SCALE 32768.0f
#define IM6014_KP_SCALE  12800.0f
#define IM6014_KD_SCALE  51200.0f
#define IM6014_VOL_SCALE 2.0f

/* 将 float 控制量安全限幅并转为 int16_t（超限截断，NaN 归零保护），供内部打包使用 */
static int16_t Float_To_I16_Clamped(float val, int16_t min_i16, int16_t max_i16)
{
    if (val >= (float)max_i16)
    {
        return max_i16;
    }
    if (val <= (float)min_i16)
    {
        return min_i16;
    }
    if (!(val > (float)min_i16 && val < (float)max_i16))
    {
        return 0; /* Guard against NaN */
    }
    return (int16_t)val;
}
/* 将 double 位置量安全限幅并转为 int32_t（防止大数掉精度/溢出，NaN 归零保护），供内部打包使用 */
static int32_t Double_To_I32_Clamped(double val)
{
    if (val >= 2147483647.0)
    {
        return INT32_MAX;
    }
    if (val <= -2147483648.0)
    {
        return INT32_MIN;
    }
    if (!(val > -2147483648.0 && val < 2147483647.0))
    {
        return 0; /* Guard against NaN */
    }
    return (int32_t)val;
}

void IM6014_Pack_Cmd(const IM6014_Cmd_t *cmd, uint8_t *tx_buf)
{
    if (cmd == NULL || tx_buf == NULL)
    {
        return;
    }

    IM6014_TxFrame_t frame = {0};

    const float ratio_sq = IM6014_GEAR_RATIO * IM6014_GEAR_RATIO;
    const float two_pi   = 2.0f * IM6014_PI;

    frame.head[0] = IM6014_TX_HEAD0;
    frame.head[1] = IM6014_TX_HEAD1;
    frame.id      = (cmd->id > 15U) ? 15U : cmd->id;
    frame.status  = (cmd->mode > 1U) ? 1U : cmd->mode;
    frame.timeout = (cmd->timeout > 1U) ? 1U : cmd->timeout;
    frame.res     = 0U;
    /*Kp和Kd与减速比是平方关系；tor，spd，pos需要经过减速比以及单位刻度换算成转子端整数数据*/
    frame.k_pos   = Float_To_I16_Clamped(cmd->kp / ratio_sq * IM6014_KP_SCALE, 0, INT16_MAX);
    frame.k_spd   = Float_To_I16_Clamped(cmd->kd / ratio_sq * IM6014_KD_SCALE, 0, INT16_MAX);
    frame.tor_des = Float_To_I16_Clamped(cmd->output_tor / IM6014_GEAR_RATIO * IM6014_TOR_SCALE, INT16_MIN, INT16_MAX);
    frame.spd_des = Float_To_I16_Clamped(cmd->output_spd * IM6014_GEAR_RATIO * IM6014_SPD_SCALE / two_pi, INT16_MIN, INT16_MAX);
    frame.pos_des = Double_To_I32_Clamped((double)cmd->output_pos * (double)IM6014_GEAR_RATIO * (double)IM6014_POS_SCALE / (2.0 * (double)IM6014_PI));

    frame.CRC32 = IM6014_CRC32_Calc((const uint8_t *)&frame, IM6014_TX_FRAME_SIZE - 4U);

    memcpy(tx_buf, &frame, IM6014_TX_FRAME_SIZE);/*将结构体按内存一一放入tx_buf中*/
}

bool IM6014_Unpack_Fbk(const uint8_t *rx_buf, uint16_t rx_len, IM6014_Fbk_t *fbk)
{
    if (fbk == NULL)
    {
        return false;
    }

    if (rx_buf == NULL || rx_len != IM6014_RX_FRAME_SIZE)
    {
        fbk->valid = false;
        return false;
    }

    if (rx_buf[0] != IM6014_RX_HEAD0 || rx_buf[1] != IM6014_RX_HEAD1)
    {
        fbk->valid = false;
        return false;
    }

    IM6014_RxFrame_t frame;
    memcpy(&frame, rx_buf, IM6014_RX_FRAME_SIZE);

    uint32_t calc_crc = IM6014_CRC32_Calc(&rx_buf[2], IM6014_RX_FRAME_SIZE - 6U);
    if (frame.CRC32 != calc_crc)
    {
        fbk->valid = false;
        return false;
    }

    const float two_pi = 2.0f * IM6014_PI;

    fbk->id           = frame.id;
    fbk->mode         = frame.status;
    fbk->timeout      = frame.timeout;
    fbk->temp_driver  = frame.temp1;
    fbk->temp_winding = frame.temp2;
    fbk->vol          = (float)frame.vol / IM6014_VOL_SCALE;
    fbk->m_error      = frame.MError;
    fbk->m_warning    = frame.MWarning;
    fbk->output_tor   = (float)frame.torque / IM6014_TOR_SCALE * IM6014_GEAR_RATIO;
    fbk->output_spd   = (float)frame.speed / IM6014_SPD_SCALE * two_pi / IM6014_GEAR_RATIO;
    fbk->output_pos   = (float)frame.pos / IM6014_POS_SCALE * two_pi / IM6014_GEAR_RATIO;
    fbk->valid        = true;

    return true;
}
