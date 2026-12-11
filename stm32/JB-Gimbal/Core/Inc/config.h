#ifndef CONFIG_H
#define CONFIG_H

#include "gimbal.h"

//全局调参
#define ALPHA             0.91f
#define KP_YAW            -2.0f
#define KD_YAW            0.0f
#define KP_PITCH          0.0f
#define KD_PITCH          0.0f
#define DEADZONE          0.5f
#define OFFSET_YAW        0.0f
#define OFFSET_PITCH      0.0f
#define RECENTER_K        0.002f
#define GIMBAL_MODE       GIMBAL_MODE_HOLD

#endif