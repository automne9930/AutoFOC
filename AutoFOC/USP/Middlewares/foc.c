// =========================================================================
//  @file    foc.c
//  @brief   FOC 基础坐标变换与主运行逻辑实现
// =========================================================================
#include "foc.h"
#include <math.h>

/* 常量定义 ------------------------------------------------------------------*/
#define FOC_INV_SQRT3  0.57735026919f  /* 1 / sqrt(3) */

/* 内部函数 ------------------------------------------------------------------*/
// 一阶低通滤波器
static inline float lpf(float in, float last, float alpha)
{
    return alpha * in + (1.0f - alpha) * last;
}

/* 坐标变换实现 --------------------------------------------------------------*/
// Clarke 变换：(i_u, i_v) -> (i_alpha, i_beta)
void clarke(float i_u, float i_v, float *i_alpha, float *i_beta)
{
    *i_alpha = i_u;
    *i_beta  = (i_u + 2.0f * i_v) * FOC_INV_SQRT3;
}

// Park 变换：(i_alpha, i_beta) -> (i_d, i_q)
void park(float i_alpha, float i_beta, float sin_e, float cos_e, float *i_d, float *i_q)
{
    *i_d =  i_alpha * cos_e + i_beta * sin_e;
    *i_q = -i_alpha * sin_e + i_beta * cos_e;
}

// 反 Park 变换：(u_d, u_q) -> (u_alpha, u_beta)
void inv_park(float u_d, float u_q, float sin_e, float cos_e, float *u_alpha, float *u_beta)
{
    *u_alpha = u_d * cos_e - u_q * sin_e;
    *u_beta  = u_d * sin_e + u_q * cos_e;
}

// 机械角度 -> 电角度
float mech2elec(const foc_t *foc, float mech_angle_rad)
{
    // 电角度 =（机械角度-机械零点）*极对数
    float elec_angle_rad = foc->cfg.sensor_dir * (mech_angle_rad - foc->cfg.zero_angle_rad) * (float)foc->cfg.pole_pairs; 
    return elec_angle_rad;
}

/* FOC 主业务实现 ------------------------------------------------------------*/
// 初始化 FOC
void foc_init(foc_t *foc, const foc_config_t *cfg)
{
    foc->cfg       = *cfg;
    foc->mode      = FOC_DISABLE;
    foc->target_uq = 0.0f;
    foc->target_id = 0.0f;
    foc->target_iq = 0.0f;

    foc->mech_angle = 0.0f;
    foc->i_u        = 0.0f;
    foc->i_v        = 0.0f;

    foc->theta_e   = 0.0f;
    foc->i_alpha   = 0.0f;
    foc->i_beta    = 0.0f;
    foc->i_d       = 0.0f;
    foc->i_q       = 0.0f;
    foc->u_d       = 0.0f;
    foc->u_q       = 0.0f;
    foc->u_alpha   = 0.0f;
    foc->u_beta    = 0.0f;

    foc->svpwm.v_dc   = cfg->v_dc;
    foc->svpwm.d_u    = 0.0f;
    foc->svpwm.d_v    = 0.0f;
    foc->svpwm.d_w    = 0.0f;
    foc->svpwm.sector = 0;

    // 电流环 PID 限幅为内切圆最大相电压 v_dc / sqrt(3)
    float u_max = cfg->v_dc * FOC_INV_SQRT3;
    pid_init(&foc->pid_id, cfg->id_kp, cfg->id_ki, cfg->id_kd, -u_max, u_max);
    pid_init(&foc->pid_iq, cfg->iq_kp, cfg->iq_ki, cfg->iq_kd, -u_max, u_max);
}

// 切换 FOC 模式（清空 PID 历史积分，防止切换瞬间突跳）
void foc_set_mode(foc_t *foc, foc_mode_t mode)
{
    if (foc->mode != mode)
    {
        pid_reset(&foc->pid_id);
        pid_reset(&foc->pid_iq);
        foc->mode = mode;
    }
}

// 更新传感器输入数据（机械角度与 U/V 相电流）
void foc_update(foc_t *foc, float mech_angle_rad, float i_u, float i_v)
{
    foc->mech_angle = mech_angle_rad;
    foc->i_u        = i_u;
    foc->i_v        = i_v;
}

// FOC 主运行函数：使用结构体中已更新的机械角度与 U/V 相电流，解算三相占空比存入 foc->svpwm
void foc_run(foc_t *foc)
{
    // 1. 计算实时电角度，并共用一次 sin/cos
    float theta_e = mech2elec(foc, foc->mech_angle);
    float sin_e   = sinf(theta_e);
    float cos_e   = cosf(theta_e);
    foc->theta_e  = theta_e;

    // 2. Clarke + Park变换（读取实际值iu/iv → id/iq）
    float id_raw, iq_raw;
    clarke(foc->i_u, foc->i_v, &foc->i_alpha, &foc->i_beta);
    park(foc->i_alpha, foc->i_beta, sin_e, cos_e, &id_raw, &iq_raw);

    // 【对电流进行LPF一阶低通滤波】
    foc->i_d = lpf(id_raw, foc->i_d, foc->cfg.i_lpf_alpha);
    foc->i_q = lpf(iq_raw, foc->i_q, foc->cfg.i_lpf_alpha);

    // 3. 按当前模式计算旋转坐标系电压 (u_d, u_q)
    switch (foc->mode)
    {
        // [1]电压开环模式：直接输入foc中存储的目标uq
        case FOC_MODE_VOLTAGE:
            foc->u_d = 0.0f;
            foc->u_q = foc->target_uq;
            break;

        // [2]电流环模式：输入foc中存储的id、iq目标值进行闭环
        case FOC_MODE_CURRENT:
        {
            float dt_s = (float)foc->cfg.dt * 0.001f;   // 将ms切换为s
            foc->u_d = pid_calc(&foc->pid_id, foc->target_id, foc->i_d, dt_s);
            foc->u_q = pid_calc(&foc->pid_iq, foc->target_iq, foc->i_q, dt_s);
            break;
        }

        // [3]FOC失能模式：无输出
        case FOC_DISABLE:
        default:
            foc->u_d = 0.0f;
            foc->u_q = 0.0f;
            foc->svpwm.d_u = 0.0f;
            foc->svpwm.d_v = 0.0f;
            foc->svpwm.d_w = 0.0f;
            return;
    }

    // 4. 反 Park（输出ud/uq → uα/uβ）
    inv_park(foc->u_d, foc->u_q, sin_e, cos_e, &foc->u_alpha, &foc->u_beta);

    // 5. SVPWM输出三相占空比
    svpwm_calc(foc->u_alpha, foc->u_beta, foc->cfg.v_dc, &foc->svpwm);
}

// FOC电压环（单位：V），仅在 FOC_MODE_VOLTAGE 模式下运行
void foc_voltage_ring(foc_t *foc, float target_u)
{
    if (foc->mode != FOC_MODE_VOLTAGE) return;

    foc->target_uq = target_u;
    foc_run(foc);
}

// FOC电流环（单位：A），仅在 FOC_MODE_CURRENT 模式下运行
void foc_current_ring(foc_t *foc, float target_iq)
{
    if (foc->mode != FOC_MODE_CURRENT) return;

    foc->target_id = 0.0f;
    foc->target_iq = target_iq;
    foc_run(foc);
}
