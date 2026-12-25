#define main testmain
#include "supervisor_test.c"
#undef main
int main(void){
 Bench b=bench(false);
 b.radio_on=true;
 run(&b,240);
 printf("240 ms synthesized defaults post-reset: primed=%u armed=%u motor=%u\n",b.s.arm_primed,b.s.armed,b.out.motor_us);
 b.stick_us[4]=HIGH;
 run(&b,20);
 printf("260 ms live arm high, throttle low: primed=%u armed=%u motor=%u\n",b.s.arm_primed,b.s.armed,b.out.motor_us);
 b.stick_us[2]=1700;
 run(&b,20);
 printf("280 ms throttle 1700: primed=%u armed=%u motor=%u\n",b.s.arm_primed,b.s.armed,b.out.motor_us);
 return failures!=0;
}
