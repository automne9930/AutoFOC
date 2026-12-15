// =========================================================================
//  @file    interanl.h
//  @brief   Application（业务层）的统筹
//  @author  Automne
//  @date    2026-12-14
//  
//  @note    -- Service_Communication.cpp：通讯配置
//           -- Service_Datapool.cpp：数据池
// =========================================================================

// inlcude------------------------------------------------------------------
#include "mt6701.h"
#include "drv8313.h"
#include "ina199.h"
#include "svpwm.h"

// Service_Communication.cpp：通讯配置----------------------------------------


// Service_Datapool.cpp：数据池----------------------------------------------
extern mt6701_t mt6701;    // 磁编码器
extern drv8313_t drv8313;  // UVW三相电流占空比输出 
extern ina199_t ina199;    // 三相电流采样
extern svpwm_t svpwm_info;      // SVPWM结构体

extern const float zero_angle_rad;  // 指向U相时的磁编码器读取角度
extern const float DC_voltage;             // 电机驱动的母线直流电压（单位：V）