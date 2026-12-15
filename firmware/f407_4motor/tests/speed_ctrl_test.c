#include "speed_ctrl.h"
#include "motor.h"
#include "encoder.h"
#include <assert.h>
#include <stdio.h>
static int32_t measured;
static int outputs,brakes;
int32_t encoder_get_rpm(uint8_t idx) { return idx%2?-measured:measured; }
void motor_set_duty(uint8_t idx,int16_t d) {(void)idx; if(d) outputs++;}
void motor_brake(uint8_t idx) {(void)idx;brakes++;}
void motor_stop_all(void) {brakes+=4;}
int main(void) {
    speed_ctrl_init();
    speed_ctrl_set_all(30,-30,30,-30); speed_ctrl_update(50);
    assert(outputs==4);
    measured=50;
    speed_ctrl_set_all(8,-8,8,-8);
    speed_ctrl_update(50);
    for(int j=0;j<4;j++) assert(speed_ctrl_get(j)->duty==0);
    brakes=outputs=0;
    speed_ctrl_stop_all();
    assert(brakes==4);
    for(int i=0;i<100;i++) {
        speed_ctrl_update(50);
        if(i==50) measured=-30;
        for(int j=0;j<4;j++) {
            assert(!speed_ctrl_get(j)->duty && !speed_ctrl_get(j)->integral);
        }
    }
    assert(!outputs && brakes==404);
    puts("PASS: hold brake at target zero, including residual 50 RPM and reversed speed");
}
