/* PC simulation of line_follow.c: scripted sensor patterns, fake motors and buttons.
 * Build and run from the repo root:  tools/sim/run.sh   (all scenarios)
 * Each scenario feeds sensor bits (line order, bit 0 = left, sensors 2-3 ignored, 0x30 =
 * line centred under sensors 4-5) and reacts to the motor commands (e.g. "arc left").
 *  1 left 90 corner        2 dead end: spin LEFT ~180 deg   3 right branch + straight
 *  4 finish                5 crossroads (takes left)   6 sharp curve, no junction
 *  7 right 90 corner       8 drift onto sensor 6, no junction
 *  9 10 ms dropout ignored 10 corner seen by sensor 0 only  11 no line at all: spin times out
 * 12 drifted line: the left spin finds it at once (no event) 13 all black right after a turn
 * 15 left corner hidden by the after-turn blank: the line ends, the left spin finds it = CORNER
 * 16 right corner missed: right branch seen just before the loss -> spin RIGHT = CORNER
 * 17 skewed junction: left branch only during the confirm samples, gone at the creep -> LEFT
 * 18 T junction, straight hidden in the blind gap: the left spin catches it after ~60 ms
 *    -> recorded as STRAIGHT (the car did not really turn)
 * 14 crossroads, spin left: a 4 ms white blip while still on the straight line must not
 *    end the turn there (it must leave the old line, then find the left branch)
 * Speedster (SW3, run.sh sets SPD = the stored route):
 * 19 route JL at a T: quick spin left (short brake, no 500 ms stop), then the finish
 * 20 route JR but only a left exit (scenario 1's track): off route -> explorer left spin
 * 21 route CL after a long straight: sprint, slow down, the line ends -> quick spin left
 * 22 like 21, but the line is lost early in the segment (a wobble): explorer spin, drift;
 *    the real corner later is still the route corner
 * 23 route JS: drive straight through the junction without the creep
 * 24 the mat bug (2026-12-19): route JS then CL. A false junction early in the segment must
 *    be ignored (not taken as the JS), the real junction with its left branch is driven
 *    straight through, then the route corner left, then the finish
 * Turns are a spin in place (L = -R): the scripts start their "turning" timeline at the
 * first motor command with L != R after the creep and the full stop.
 */
#include "board_io.h"
#include <stdio.h>
#include <stdlib.h>
static uint32_t t; static int scen; static int16_t L,R; static uint32_t tEnd=8000; static int maxAvg;
static uint32_t tPress3, shiftMs;   /* SW3 hold: scripts run on the clock minus the hold time */
uint32_t Millis(void){ t++; if(t>tEnd+4*shiftMs){printf("[end t=%u] SPEED max=%d\n",t,maxAvg); exit(0);} return t/4; } /* 4 calls per ms */
void DelayMs(uint32_t ms){ t+=ms*4; }
uint8_t Sensors_ValidMask(void){ return 0xF3; }
static uint32_t tPhase; static int phase=0;
/* speedster: standing still (L=R=0) before a route turn may last only the short brake */
static uint32_t tStill;
static void quick_stop_check(uint32_t ms){
  if (L==0 && R==0) { if (!tStill) tStill=ms; else if (ms-tStill > 200) { printf("FAIL: long stop before the turn\n"); exit(1); } }
  else tStill=0; }
uint8_t Sensors_ReadLine(void){
  uint32_t ms=t/4 - shiftMs; uint8_t b=0; const uint8_t C=0x30; /* wide line centred: sensors 4,5 */
  if (scen==1){ /* left 90 corner */
    if (ms<2000) b=C; else if(ms<2040) b=0x33; else if (phase==0 && L==R) b=0x03;
    else { if(!phase){phase=1;tPhase=ms;} uint32_t d=ms-tPhase; b = d<300?0: d<320?0x01: d<340?0x03: d<360?0x02: C; }
  } else if (scen==2){ /* dead end, spin left ~180 deg: the line it came on enters from the left */
    if (ms<2000) b=C; else { if(!phase){ if(L<0&&R>0){phase=1;tPhase=ms;} b=0;} else { uint32_t d=ms-tPhase; b = d<1900?0: d<1920?0x01: d<1960?0x03: C; } }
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
  else if (scen==15){ /* right turn, then 100 ms later a left corner (inside the blank) */
    if (ms<2000) b=C; else if(ms<2040) b=0xF0; else if (phase==0 && L==R) b=0xC0;
    else if (phase==0 || phase==1) { if(!phase){phase=1;tPhase=ms;} uint32_t d=ms-tPhase;
      b = d<250?0: d<270?0x80: d<290?0xC0: d<900?C: d<940?0x33: 0;   /* corner: the bar leaves branch and line together */
      if (d>=1000 && L<0 && R>0){phase=2;tPhase=ms;} }
    else { uint32_t d=ms-tPhase; b = d<700?0: d<720?0x01: d<760?0x03: C; }
  }
  else if (scen==16){ /* right corner missed (inside the blank): branch on sensor 7, line ends */
    if (ms<2000) b=C; else if(ms<2040) b=0x33; else if (phase==0 && L==R) b=0x03;
    else if (phase==0 || phase==1) { if(!phase){phase=1;tPhase=ms;} uint32_t d=ms-tPhase;
      b = d<300?0: d<320?0x01: d<340?0x03: d<900?C: d<940?0xB0: 0;
      if (d>=1000 && L>0 && R<0){phase=2;tPhase=ms;} }
    else { uint32_t d=ms-tPhase; b = d<700?0: d<720?0x80: d<760?0xC0: C; }
  }
  else if (scen==17){ /* skewed junction: left branch shows for 12 ms first, then only the right */
    if (ms<2000) b=C; else if (ms<2012) b=0x31; else if (ms<2040) b=0xB0; else if (phase==0 && L==R) b=C;
    else { if(!phase){phase=1;tPhase=ms;} uint32_t d=ms-tPhase; b = d<60?C: d<100?0x60: d<120?0xC0: d<300?0: d<320?0x01: d<340?0x03: C; }
  }
  else if (scen==18){ /* T (left + right), no straight seen; the spin catches a line at once */
    if (ms<2000) b=C; else if (ms<2030) b=0xF3; else if (phase==0 && !(L<0 && R>0)) b=0;
    else { if(!phase){phase=1;tPhase=ms;} uint32_t d=ms-tPhase; b = d<60?0: C; }
  }
  else if (scen==19){ /* T junction, route says L: quick spin, the stop must be short */
    if (ms<2000) b=C; else if (ms<2030) b=0xF3; else if (phase==0 && !(L<0 && R>0)) { b=0; quick_stop_check(ms); }
    else { if(!phase){phase=1;tPhase=ms;} uint32_t d=ms-tPhase;
      b = d<200?0: d<220?0x02: d<240?0x03: d<900?C: 0xF3; }
  }
  else if (scen==21){ /* long straight, the line ends, route corner L: quick spin */
    if (ms<2600) b=C; else if (phase==0 && !(L<0 && R>0)) { b=0; quick_stop_check(ms); }
    else { if(!phase){phase=1;tPhase=ms;} uint32_t d=ms-tPhase;
      b = d<250?0: d<270?0x02: d<290?0x03: d<900?C: 0xF3; }
  }
  else if (scen==22){ /* early loss (wobble) -> explorer spin finds it at once; later the corner */
    if (ms<2100) b=C;   /* GO is at ~1910 ms (after the 3 LED blinks) */
    else if (phase==0) { b=0; if (L<0 && R>0){phase=1;tPhase=ms;} }
    else if (phase==1) { uint32_t d=ms-tPhase; b = d<150?0: d<1500?C: 0; if (d>=1500) quick_stop_check(ms); if (d>=1500 && L<0 && R>0){phase=2;tPhase=ms;} }
    else { uint32_t d=ms-tPhase;
      b = d<250?0: d<270?0x02: d<290?0x03: d<900?C: 0xF3; }
  }
  else if (scen==23){ /* junction the route passes straight: no creep, no turn */
    if (ms<2000) b=C; else if (ms<2030) b=0x33; else if (ms<2600) b=C; else b=0xF3;
    if (ms>=2030 && ms<2600 && L<=0) { printf("FAIL: stopped at the junction\n"); exit(1); }
  }
  else if (scen==24){
    if (ms<2100) b=C; else if (ms<2130) b=0x33;            /* false junction, 190 ms after GO */
    else if (ms<2900) b=C; else if (ms<2930) b=0x33;        /* the real one: left branch + straight */
    else if (ms<3700 || phase==0) { b = (ms<3700)?C:0;
      if (ms>=2100 && ms<3700 && L<0) { printf("FAIL: turned at a straight-on junction\n"); exit(1); }
      if (ms>=3700 && L<0 && R>0){phase=1;tPhase=ms;} }
    else { uint32_t d=ms-tPhase; b = d<250?0: d<270?0x02: d<290?0x03: d<900?C: 0xF3; }
  }
  else if (scen==14){ /* crossroads, then a noise blip at the start of the left spin */
    if (ms<2000) b=C; else if (ms<2030) b=0xF3; else if (phase==0 && !(L<0 && R>0)) b=C;
    else { if(!phase){phase=1;tPhase=ms;} uint32_t d=ms-tPhase; b = d<100?C: d<104?0: d<200?C: d<240?0x60: d<280?0xC0: d<500?0: d<540?0x01: d<580?0x03: C;
      if (d>=104 && d<200 && L==0 && R==0 && !getenv("Q")) { printf("FAIL: turn ended on the old line at d=%u\n", d); exit(1); } }
  }
  return b & 0xF3;
}
void LedRed_Set(bool x){(void)x;} void LedRed_Toggle(void){}
static int pressed=0;
static bool press(void){ if(!pressed && t>40){pressed=1; return true;} return false; }
bool Sw2_WasPressed(void){ return !getenv("SPD") && press(); }
bool Sw3_WasPressed(void){ return getenv("SPD") && press(); }
/* HOLD=ms: how long SW3 stays down after the press (1000 = aggressive, 2000 = aggressiver) */

bool Sw3_IsPressed(void){ const char *h=getenv("HOLD"); if(!h) return false;
  if(!tPress3) tPress3=t; bool down = (t - tPress3)/4 < (uint32_t)atoi(h);
  if (!down && !shiftMs) shiftMs = (t - tPress3)/4;
  return down; }
void Motors_Set(int16_t l,int16_t r){ if ((l+r)/2>maxAvg) maxAvg=(l+r)/2; if((l!=L||r!=R) && getenv("MV")) printf("    motors t=%u L=%d R=%d\n",t/4,l,r); L=l;R=r; }
void Motors_Stop(void){L=R=0;} void Motors_Brake(void){ if((L||R) && getenv("MV")) printf("    motors t=%u BRAKE\n",t/4); L=R=0;}
void PrintBits(uint8_t v){ for(int i=0;i<8;i++) putchar((v>>i)&1?'1':'0'); }
void LineFollow_Run(void);
int main(int c,char**v){ scen=atoi(v[1]); if(scen==20) scen=1; tEnd=4*((scen==2||scen>=15)?6000:4000); LineFollow_Run(); }
