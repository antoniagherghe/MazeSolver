/* PC simulation of line_follow.c: scripted sensor patterns, fake motors and buttons.
 * Build and run from the repo root:  tools/sim/run.sh   (all scenarios)
 * Each scenario feeds sensor bits (line order, bit 0 = left, sensors 2-3 ignored, 0x30 =
 * line centred under sensors 4-5) and reacts to the motor commands (e.g. "arc left").
 *  1 left 90 corner        2 dead end (old script)     3 right branch + straight
 *  4 finish                5 crossroads (takes left)   6 sharp curve, no junction
 *  7 right 90 corner       8 drift onto sensor 6, no junction
 *  9 10 ms dropout ignored 10 corner seen by sensor 0 only  11 real dead end (scan, U-turn)
 * 12 drifted line found by the scan   13 all black right after a turn: no junction
 * 14 crossroads, spin left: a 4 ms white blip while still on the straight line must not
 *    end the turn there (it must leave the old line, then find the left branch)
 * Turns are a spin in place (L = -R): the scripts start their "turning" timeline at the
 * first motor command with L != R after the creep and the full stop.
 */
#include "board_io.h"
#include <stdio.h>
#include <stdlib.h>
static uint32_t t; static int scen; static int16_t L,R; static uint32_t tEnd=8000;
uint32_t Millis(void){ t++; if(t>tEnd){printf("[end t=%u]\n",t); exit(0);} return t/4; } /* 4 calls per ms */
void DelayMs(uint32_t ms){ t+=ms*4; }
uint8_t Sensors_ValidMask(void){ return 0xF3; }
static uint32_t tPhase; static int phase=0;
uint8_t Sensors_ReadLine(void){
  uint32_t ms=t/4; uint8_t b=0; const uint8_t C=0x30; /* wide line centred: sensors 4,5 */
  if (scen==1){ /* left 90 corner */
    if (ms<2000) b=C; else if(ms<2040) b=0x33; else if (phase==0 && L==R) b=0x03;
    else { if(!phase){phase=1;tPhase=ms;} uint32_t d=ms-tPhase; b = d<300?0: d<320?0x01: d<340?0x03: d<360?0x02: C; }
  } else if (scen==2){ /* dead end, U-turn right: line comes in from the right */
    if (ms<2000) b=C; else { if(!phase){ if(L>0&&R<0){phase=1;tPhase=ms;} b=0;} else { uint32_t d=ms-tPhase; b = d<900?0: d<920?0x80: d<940?0xC0: d<960?0x60: C; } }
  } else if (scen==3){ /* right branch + straight */
    if (ms<2000) b=C; else if (ms<2040) b=0xF0; else b=C;
  } else if (scen==4){ /* finish */
    if (ms<2000) b=C; else b=0xF3;
  } else if (scen==5){ /* crossroad */
    if (ms<2000) b=C; else if (ms<2030) b=0xF3; else if (phase==0 && L==R) b=C;
    else { if(!phase){phase=1;tPhase=ms;} uint32_t d=ms-tPhase; b = d<60?C: d<100?0x60: d<120?0xC0: d<300?0: d<320?0x01: d<340?0x03: C; }
  } else if (scen==6){ /* sharp left curve with a moment of edge+centre */
    if (ms<2000) b=C; else if (ms<2100) b=0x10; else if (ms<2200) b=0x02; else if (ms<2215) b=0x13; else if (ms<2300) b=0x03; else b=C;
  } else if (scen==7){ /* right 90 corner */
    if (ms<2000) b=C; else if(ms<2040) b=0xF0; else if (phase==0 && L==R) b=0xC0;
    else { if(!phase){phase=1;tPhase=ms;} uint32_t d=ms-tPhase; b = d<250?0: d<270?0x80: d<290?0xC0: C; }
  } else if (scen==8){ /* wide line drifts right, touches sensor 6: NOT a junction */
    if (ms<2000) b=C; else if (ms<2300) b=0x70; else b=C;
  }
  else if (scen==9){ /* 10 ms dropout on a straight: must be ignored */
    if (ms<2000) b=C; else if (ms<2010) b=0; else b=C;
  } else if (scen==10){ /* left corner where only sensor 0 sees the branch */
    if (ms<2000) b=C; else if(ms<2040) b=0x31; else if (phase==0 && L==R) b=0x01;
    else { if(!phase){phase=1;tPhase=ms;} uint32_t d=ms-tPhase; b = d<300?0: d<320?0x01: d<340?0x03: d<360?0x02: C; }
  } else if (scen==11){ /* real dead end: line gone for good */
    if (ms<2000) b=C; else b=0;
  }
  else if (scen==12){ /* line drifted off to the left: the scan (look left first) finds it */
    if (ms<2000) b=C; else if (!(L<0 && R>0) && phase==0) b=0; else { if(!phase){phase=1;tPhase=ms;} uint32_t d=ms-tPhase; b = d<150?0: C; }
  }
  else if (scen==13){ /* left corner, then right after the turn the bar sees all black for 40 ms: NOT a junction */
    if (ms<2000) b=C; else if(ms<2040) b=0x33; else if (phase==0 && L==R) b=0x03;
    else { if(!phase){phase=1;tPhase=ms;} uint32_t d=ms-tPhase; b = d<300?0: d<320?0x01: d<340?0x03: d<400?C: d<440?0xF3: C; }
  }
  else if (scen==14){ /* crossroads, then a noise blip at the start of the left spin */
    if (ms<2000) b=C; else if (ms<2030) b=0xF3; else if (phase==0 && !(L<0 && R>0)) b=C;
    else { if(!phase){phase=1;tPhase=ms;} uint32_t d=ms-tPhase; b = d<100?C: d<104?0: d<200?C: d<240?0x60: d<280?0xC0: d<500?0: d<540?0x01: d<580?0x03: C;
      if (d>=104 && d<200 && L==0 && R==0 && !getenv("Q")) { printf("FAIL: turn ended on the old line at d=%u\n", d); exit(1); } }
  }
  return b & 0xF3;
}
void LedRed_Set(bool x){(void)x;} void LedRed_Toggle(void){}
static int pressed=0; bool Sw2_WasPressed(void){ if(!pressed && t>40){pressed=1; return true;} return false; } bool Sw3_WasPressed(void){return false;}
void Motors_Set(int16_t l,int16_t r){ if((l!=L||r!=R) && getenv("MV")) printf("    motors t=%u L=%d R=%d\n",t/4,l,r); L=l;R=r; }
void Motors_Stop(void){L=R=0;} void Motors_Brake(void){L=R=0;}
void PrintBits(uint8_t v){ for(int i=0;i<8;i++) putchar((v>>i)&1?'1':'0'); }
void LineFollow_Run(void);
int main(int c,char**v){ scen=atoi(v[1]); tEnd=4*(scen==2?5000:4000); LineFollow_Run(); }
