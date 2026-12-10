#include "ema.h"
#include <math.h>


float ema_update(EmaState *s,float sample,float alpha){
  if (!s->is_init){
    s->last_out = sample;
    s->is_init = 1;
  }
  else{
    s->last_out = alpha * sample + (1.0f - alpha) * s->last_out;
  }
  return s->last_out;
}
void ema_reset(EmaState *s){
  s->is_init = 0;
  s->last_out = 0.0f;
}
