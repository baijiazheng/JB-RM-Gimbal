#ifndef EMA_H
#define EMA_H

#include <stdint.h>


// EMA的结构体 (嵌套进GimbalState里面省心又可复用)
typedef struct{
  float last_out;
  uint8_t is_init;
}EmaState;

// // 全局可动的结构体
// const EmaState state_pitch;
// const EmaState state_yaw;


// 函数接口
float ema_update(EmaState * s,float sample,float alpha);
void ema_reset(EmaState * s);

#endif