#include "gimbal.h"
#include "main.h"
#include "tim.h"
#include <math.h>
#include "ema.h"
#include "config.h"

GimbalMode g_gimbal_mode;
GimbalState g_gs;

// 数据流动顺序：(现在全都在gimbalState里面了)
    // 中断get_获得原始数据 -> 从state里面提取出来last_ema -> 参与EMA滤波获取now_ema
    // -> 算PID的时候用(now_ema-last_ema)的d_err -> 更新现在的姿态pose_ 最后驱动用


// =======================函数==================
void gimbal_init (GimbalState *s){
    s->pose_yaw = 1500.0f;
    s->pose_pitch = 1500.0f;
    s->last_filt_pitch = 0.0f;
    s->last_filt_yaw = 0.0f;
    ema_reset(&s->ema_pitch);
    ema_reset(&s->ema_yaw);
    s->was_tracking = 0;
}

void gimbal_set_mode(GimbalMode m) { g_gimbal_mode = m; }

// void gimbal_update(GimbalState *s,float yaw,float pitch, uint8_t valid){
//     if (!valid){ //如果没识别到的话->两种模式分开讨论
//         if (g_gimbal_mode == GIMBAL_MODE_RECENTER) {
//             //缓慢回正
//             s->pose_yaw += (1500.0f - s->pose_yaw) * RECENTER_K;
//             s->pose_pitch += (1500.0f - s->pose_pitch) * RECENTER_K;
//         }
//         s->was_tracking = 0;
//     }
//     else {
//         if (!s->was_tracking){ // 在重新识别上的时候，把之前的累计清空
//             ema_reset(&s->ema_pitch);
//             ema_reset(&s->ema_yaw);
//             s->last_filt_pitch = 0.0f;
//             s->last_filt_yaw = 0.0f;
//         }
//         //计算：PD控制，调节舵机转动量，使舵机转动平稳匀速
//         /* ★ 单通道滤波，各轴独立 */
//         float filt_yaw   = ema_update(&s->ema_yaw,   yaw,   ALPHA);
//         float filt_pitch = ema_update(&s->ema_pitch, pitch, ALPHA);

//         /* ★ d_err 用各自轴的 last（修 Bug②） */
//         float d_err_yaw   = filt_yaw   - s->last_filt_yaw;
//         float d_err_pitch = filt_pitch - s->last_filt_pitch;

//         if (fabsf(d_err_yaw) > DEADZONE) {
//             s->pose_yaw += (KP_YAW * filt_yaw + KD_YAW * d_err_yaw);
//             if (s->pose_yaw < 500.0f)  s->pose_yaw = 500.0f;
//             if (s->pose_yaw > 2500.0f) s->pose_yaw = 2500.0f;
//         }
//         if (fabsf(d_err_pitch) > DEADZONE) {
//             s->pose_pitch += (KP_PITCH * filt_pitch + KD_PITCH * d_err_pitch);
//             if (s->pose_pitch < 500.0f)  s->pose_pitch = 500.0f;
//             if (s->pose_pitch > 2500.0f) s->pose_pitch = 2500.0f;
//         }

//         s->last_filt_yaw   = filt_yaw;
//         s->last_filt_pitch = filt_pitch;
//         s->was_tracking = 1;
//     }
//     //最终驱动
//     __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, (int32_t)s->pose_yaw);
//     __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, (int32_t)s->pose_pitch);  
// }

void gimbal_update(GimbalState *s,float yaw,float pitch, uint8_t valid){
    //计算：PD控制，调节舵机转动量，使舵机转动平稳匀速
    /* ★ 单通道滤波，各轴独立 */
    float filt_yaw   = ema_update(&s->ema_yaw,   yaw,   ALPHA);
    float filt_pitch = ema_update(&s->ema_pitch, pitch, ALPHA);

    /* ★ d_err 用各自轴的 last（修 Bug②） */
    float d_err_yaw   = filt_yaw   - s->last_filt_yaw;
    float d_err_pitch = filt_pitch - s->last_filt_pitch;

    if (fabsf(d_err_yaw) > DEADZONE) {
        s->pose_yaw += (KP_YAW * filt_yaw + KD_YAW * d_err_yaw);
        if (s->pose_yaw < 500.0f)  s->pose_yaw = 500.0f;
        if (s->pose_yaw > 2500.0f) s->pose_yaw = 2500.0f;
    }
    if (fabsf(d_err_pitch) > DEADZONE) {
        s->pose_pitch += (KP_PITCH * filt_pitch + KD_PITCH * d_err_pitch);
        if (s->pose_pitch < 500.0f)  s->pose_pitch = 500.0f;
        if (s->pose_pitch > 2500.0f) s->pose_pitch = 2500.0f;
    }

    s->last_filt_yaw   = filt_yaw;
    s->last_filt_pitch = filt_pitch;
    s->was_tracking = 1;
    //最终驱动
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, (int32_t)s->pose_yaw);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, (int32_t)s->pose_pitch);  
}