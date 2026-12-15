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

// Service_Communication.cpp：通讯配置----------------------------------------


// Service_Datapool.cpp：数据池----------------------------------------------

extern mt6701_t mt6701;    // 磁编码器
extern drv8313_t drv8313;  // UVW三相电流占空比输出 
extern ina199_t ina199;    // 三相电流采样