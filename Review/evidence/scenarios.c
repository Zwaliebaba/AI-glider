// Standalone host scenarios for cc484c9. Reuse the project's own bench.
#define main project_tests_main
#include "supervisor_test.c"
#undef main
static void report(const char *scenario, Bench *b, uint32_t t0) {
 printf("%-13s %+5d ms  %-10s  armed=%d  radio=%d  low=%d  MOT=%u us\n",
 scenario,(int)(b->now-t0),supervisor_mode_name(b->s.mode),b->s.armed,
 b->s.radio.up,b->s.low_supply,b->out.motor_us);
}
int main(void) {
 Bench b=bench(false); arm(&b);
 uint32_t t=b.now;
 report("LQ0 + repeats",&b,t);
 CrsfFrame zero=quality_frame(0);
 supervisor_radio_frame(&b.s,&zero,t);
 for(int i=1;i<=70;i++) {
   run(&b,20);
   if(i==1||i==24||i==25||i==50||i==60||i==61||i==70) report("LQ0 + repeats",&b,t);
 }
 b=bench(false); arm(&b); b.radio_on=false; t=b.now;
 run(&b,600); report("silence",&b,t);
 b.radio_on=true; run(&b,220); report("recovered",&b,t);
 b=bench(false); arm(&b); t=b.now; b.supply_mv=4300; run(&b,160); report("4300 mV",&b,t);
 b=bench(true); b.autopilot_on=true; arm(&b);
 b.stick_us[5]=HIGH; run(&b,100); t=b.now; report("AP initial",&b,t);
 b.autopilot_ready=false; run(&b,40); report("AP !ready",&b,t);
 b.autopilot_ready=true; run(&b,80); report("AP returns",&b,t);
 b.stick_us[0]=2012; run(&b,80); report("roll high",&b,t);
 b.autopilot_ready=false; run(&b,120); report("AP !ready",&b,t);
 return failures!=0;
}
