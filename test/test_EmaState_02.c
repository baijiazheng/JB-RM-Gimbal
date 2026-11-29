#include<stdio.h>
#include<stdint.h>

typedef struct{
    float last_out;
    uint8_t is_init;
}EmaState;

float ema_update(EmaState *state,float sample,float alpha){
    if (!state->is_init){
        state->last_out = sample;
        state->is_init = 1;
    }
    else{
        state->last_out = alpha * sample + (1.0f - alpha) * state->last_out;
    }
    return state->last_out;
}

void ema_reset(EmaState *state){
    state->is_init = 0;
    state->last_out = 91.78f;
}

void ema_test0(EmaState state){
    state.last_out = 27.78f;
    state.is_init =1;
    if (state.is_init){
        printf("init\n");
    }
    printf("%.2f\n",state.last_out);
}

void ema_test1(EmaState *state){
    if (state->is_init){
        printf("init\n");
    }
    printf("%.2f\n",(*state).last_out);
}



int main (void){
    EmaState st;
    ema_reset(&st);
    printf("=============\n");
    ema_test0(st);
    ema_test1(&st);
    return 0;
}
