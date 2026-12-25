#define main testmain
#include "supervisor_test.c"
#undef main
int main(void){
 Bench b=bench(true); b.radio_on=b.autopilot_on=true; run(&b,300);
 b.stick_us[5]=HIGH;run(&b,40);
 printf("mode=%s armed=%u motor=%u\n",supervisor_mode_name(b.s.mode),b.s.armed,b.out.motor_us);
 b.stick_us[4]=HIGH; run(&b,20);
 printf("mode=%s armed=%u pilot throttle=%u motor=%u\n",supervisor_mode_name(b.s.mode),b.s.armed,b.stick_us[2],b.out.motor_us);
 return failures!=0;
}
