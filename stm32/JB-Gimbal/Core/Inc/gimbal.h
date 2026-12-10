#ifndef GIMBAL_H
#define GIMBAL_H

#include <stdint.h>
#include "ema.h"

/* 控制模式 */
typedef enum {
    GIMBAL_MODE_HOLD = 0,
    GIMBAL_MODE_RECENTER = 1,
} GimbalMode;

/* 模块状态（运行时变化的东西） */
typedef struct 
{
    float pose_yaw;
    float pose_pitch;
    float last_filt_yaw;
    float last_filt_pitch;
    EmaState ema_yaw;
    EmaState ema_pitch;
    uint8_t was_tracking; 
    //用于判断是否需要EMA-reset，以防丢失一段时间之后重新连接爆飞
} GimbalState;

extern GimbalState g_gs;
extern GimbalMode  g_gimbal_mode;

/* 接口（3 个函数） */
void  gimbal_init(GimbalState *s);
void  gimbal_update(GimbalState *s, float yaw, float pitch, uint8_t valid);
void  gimbal_set_mode(GimbalMode m);

#endif
