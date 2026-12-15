// =========================================================================
//  @file    pid.c
//  @brief   通用位置式 PID 控制器实现
// =========================================================================
#include "pid.h"

/* 内部函数 ------------------------------------------------------------------*/
// 裁切上下限幅
static inline float clip(float val, float min, float max)
{
    if (val < min) return min;
    if (val > max) return max;
    return val;
}

/* 函数实现 ------------------------------------------------------------------*/
void pid_init(pid_t *pid, float kp, float ki, float kd, float out_min, float out_max)
{
    pid->kp       = kp;
    pid->ki       = ki;
    pid->kd       = kd;
    pid->out_min  = out_min;
    pid->out_max  = out_max;
    pid->integral = 0.0f;
    pid->current  = 0.0f;
    pid->target   = 0.0f;
    pid->error    = 0.0f;
    pid->last_error = 0.0f;
    pid->out      = 0.0f;
}

/* 在线修改增益（调参或 AutoFOC 自动整定时用） */
void pid_set_gains(pid_t *pid, float kp, float ki, float kd)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}

/* 清除历史积分与微分状态（切换模式或停机重启时调用，防止瞬间冲量） */
void pid_reset(pid_t *pid)
{
    pid->integral   = 0.0f;
    pid->error      = 0.0f;
    pid->last_error = 0.0f;
    pid->out        = 0.0f;
}

// pid计算函数
float pid_calc(pid_t *pid, float target, float current, float dt)
{
    // 误差项为【目标值-当前值】
    float error = target - current;

    // 将数据录入结构体
    pid->current    = current;
    pid->target     = target;
    pid->error      = error;    

    // 1、比例项：P = kp * error
    float P = pid->kp * error;

    // 2、积分项：I = ∫ki * error * dt
    pid->integral = clip(pid->integral + pid->ki * error * dt, pid->out_min, pid->out_max); // 自带积分饱和（和输出限幅的限幅值一致）
    float I = pid->integral;

    // 3、微分项：D = kd * error / dt
    float D = 0.0f;
    if (pid->kd != 0.0f && dt > 0.0f) D = pid->kd * (error - pid->last_error) / dt; // 如果kd=0则跳过D项计算

    // 4、保存本次error值
    pid->last_error = error;

    // 5、总PID输出+限幅
    pid->out = clip(P + I + D, pid->out_min, pid->out_max);
    return pid->out;
}
