#include "supervisor/supervisor.h"
#include <stdio.h>
int main(void){
 for (int j=0;j<4;j++) {
  Supervisor s; SupervisorConfig c=supervisor_default_config();
  supervisor_init(&s,&c,0);
  uint16_t last=0;
  for(unsigned t=0;t<=2200;t+=5) {
    if (t==500 || (j==1&&t>500&&t%100==0)){
       CrsfFrame f={.type=CRSF_TYPE_LINK_STATISTICS,.size=10}; if(j!=3)supervisor_radio_frame(&s,&f,t);
    }
    if(t%20==0 && (t<500 || j!=2)) {
       uint8_t bytes[CRSF_CHANNELS_FRAME]; uint16_t raw[16]={0};
       raw[2]=crsf_us_to_raw(t>=380?1700:1000); raw[4]=crsf_us_to_raw(t>=280?1900:1000);
       crsf_encode_channels(raw,bytes);
       CrsfParser p; crsf_parser_init(&p); CrsfFrame f;
       for(int i=0;i<CRSF_CHANNELS_FRAME;i++)if(crsf_parser_feed(&p,bytes[i],&f))supervisor_radio_frame(&s,&f,t);
    }
    SupervisorOutput o=supervisor_update(&s,5000,t);
    if (last!=o.motor_us||t==2200)printf("case%d t%u rel%d armed%d motor%d\n",j,t,(int)t-500,s.armed,o.motor_us);
    last=o.motor_us;
  }
 }
}
