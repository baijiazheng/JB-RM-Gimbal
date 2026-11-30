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
    state->last_out = 0.0f;
}

int main (void){
    EmaState st;
    ema_reset(&st);
    float alpha = 0.25f;
    float sample;
    int seq= 0;
    char cmd_buf[32];
    printf("=============\n");
    printf("数字=送入滤波 r=重置 a=改alpha q=退出\n");
    printf("alpha = %.2f\n",alpha);

    while (1)
    {
        printf("\n> ");

        if (scanf ("%31s",cmd_buf) == 1){
            if (cmd_buf[0] == 'q'){
                printf("退出\n");
                break;
            }
            else if(cmd_buf[0] == 'r'){
                ema_reset(&st);
                seq = 0;
                printf("已清零\n");
            }
            else if (cmd_buf[0] == 'a'){
                printf("输入新的alpha：");
                scanf("%f",&alpha);
                printf ("alpha更新为：%f\n",alpha);
            }
            else {
                if (sscanf(cmd_buf,"%f",&sample)==1){
                    seq ++;
                    float y = ema_update(&st,sample,alpha);
                    printf("序号:%d 原始:%.2f 滤波：%.2f",seq,sample,y);
                }
            }
        }
        else{
            break;
        }
    }
    return 0;
}
