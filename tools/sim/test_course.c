/* Unit test of Course_Simplify (dead-end removal). J/C/D/F + turn per event. */
#include "course.h"
#include <stdio.h>
#include <string.h>
static void run(const char *name, const char *seq, const char *expect){
  crs_plan_t p; Course_Reset(&p);
  for (const char *s=seq; *s; s+=2){ uint8_t ty = s[0]=='J'?EV_JUNC: s[0]=='C'?EV_CORNER: s[0]=='D'?EV_DEAD:EV_FINISH; Course_Add(&p, ty, 0, s[1], 100); }
  uint16_t dl = Course_Simplify(&p);
  char out[64]={0}; int k=0; for(int i=0;i<p.count;i++){ out[k++]= p.ev[i].type==EV_JUNC?'J':p.ev[i].type==EV_CORNER?'C':p.ev[i].type==EV_DEAD?'D':'F'; out[k++]=p.ev[i].turn; }
  printf("%-34s %-22s -> %-12s %s (dead left %u)\n", name, seq, out, strcmp(out,expect)==0?"OK":"MISMATCH", dl);
}
int main(void){
  run("LBL = S", "JLDBJLFS", "JSFS");
  run("LBS = R", "JLDBJSFS", "JRFS");
  run("SBL = R", "JSDBJLFS", "JRFS");
  run("dead branch with corners", "JLCRCLDBCRCLJSFS", "JRFS");
  run("nested: branch with own dead ends", "JLJLDBJLDBJLFS", "JLJRFS");
  run("corners on the real route stay", "CLJLDBJLCRFS", "CLJSCRFS");
  run("whole branch dead (LBR = B, then removed)", "JLJLDBJRJLFS", "JSFS");
  return 0;
}
