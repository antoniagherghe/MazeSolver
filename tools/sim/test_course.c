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
/* full events: "J L L-R 944" = type, turn, exits, segMs */
static int fails;
static void load(crs_plan_t *p, const char *const *ev, int n){
  Course_Reset(p);
  for (int i=0;i<n;i++){
    char ty, turn, ex[4]; unsigned ms;
    sscanf(ev[i], "%c %c %3s %u", &ty, &turn, ex, &ms);
    uint8_t x = (uint8_t)((ex[0]=='L'?EX_L:0)|(ex[1]=='S'?EX_S:0)|(ex[2]=='R'?EX_R:0));
    Course_Add(p, ty=='J'?EV_JUNC: ty=='C'?EV_CORNER: ty=='D'?EV_DEAD: EV_FINISH, x, turn, ms);
  }
}
static void plan_str(const crs_plan_t *p, char *out){
  int k=0; for(int i=0;i<p->count;i++){ out[k++]= p->ev[i].type==EV_JUNC?'J':p->ev[i].type==EV_CORNER?'C':p->ev[i].type==EV_DEAD?'D':'F'; out[k++]=p->ev[i].turn; } out[k]=0;
}
static void check(const char *name, const char *got, const char *expect){
  int ok = strcmp(got, expect)==0; if (!ok) fails++;
  printf("%-52s -> %-34s %s\n", name, got, ok?"OK":"MISMATCH");
}
static void missed_junction_tests(void){
  crs_plan_t p; char out[128];
  /* the mat, 2026-12-19 23:30: the explorer drove back from the dead end through the T junction
     without seeing it, so the next junction (left branch + straight) came right after the dead end */
  static const char *const mat[] = {
    "C R --R 767","J L L-R 792","C L L-- 576","C R --R 748","J L L-R 1392","C R --- 624",
    "J L L-R 944","D B --- 530","J L LS- 978","D B --- 818","J L L-R 452","C L L-- 818",
    "C L L-- 1180","J L LS- 1744","D B --- 652","J L L-R 274","C L L-- 706","C L L-- 2610",
    "C R --R 994","J S -SR 966","D B --- 748","J L LS- 544","C L L-- 760","F S --- 750" };
  load(&p, mat, (int)(sizeof mat / sizeof mat[0]));
  Course_Simplify(&p); plan_str(&p, out);
  check("mat: T junction missed after a dead end", out, "CRJLCLCRJLCRJRJSCLCLJSCLCLCRJRCLFS");
  uint32_t seg = 0; for (int i=0;i<p.count;i++) if (p.ev[i].type==EV_JUNC && p.ev[i].turn=='S') { seg = p.ev[i].segMs; break; }
  printf("%-52s -> %u ms %s\n", "  distance to the restored straight-on junction", seg, (seg>0 && seg<978)?"OK":"MISMATCH");
  if (!(seg>0 && seg<978)) fails++;

  /* the earlier mat run, where the T junction was seen on the way back: unchanged */
  static const char *const ok_run[] = { "J L L-R 852","D B --- 630","J S -SR 282","J L LS- 574","D B --- 820","J L L-R 420","F S --- 700" };
  load(&p, ok_run, 7); Course_Simplify(&p); plan_str(&p, out);
  check("junction seen on the way back: no repair", out, "JRJSFS");

  /* exits do not fit but the way back was short: no repair (the straight can be hidden) */
  static const char *const short_back[] = { "J L L-R 800","D B --- 600","J L LS- 300","F S --- 500" };
  load(&p, short_back, 4); Course_Simplify(&p); plan_str(&p, out);
  check("exits odd but the way back short: no repair", out, "JSFS");
}

int main(void){
  run("LBL = S", "JLDBJLFS", "JSFS");
  run("LBS = R", "JLDBJSFS", "JRFS");
  run("SBL = R", "JSDBJLFS", "JRFS");
  run("dead branch with corners", "JLCRCLDBCRCLJSFS", "JRFS");
  run("nested: branch with own dead ends", "JLJLDBJLDBJLFS", "JLJRFS");
  run("corners on the real route stay", "CLJLDBJLCRFS", "CLJSCRFS");
  run("whole branch dead (LBR = B, then removed)", "JLJLDBJRJLFS", "JSFS");
  missed_junction_tests();
  return fails ? 1 : 0;
}
