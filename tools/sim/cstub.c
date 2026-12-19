/* Course storage stub. SPD="JL:LR F" (route spec, see test_route.c) = a stored route,
   and the simulator presses SW3 (speedster) instead of SW2 (explorer). */
#include "course.h"
#include <stdlib.h>
#include <stdio.h>
bool Course_Save(const crs_plan_t *r, const crs_plan_t *p)
{
    if (getenv("SPD")) printf("SAVED run: %u events, info 0x%04x%s\n", r->count, r->info, p ? " + new route" : "");
    return true;
}
void Course_Load(crs_plan_t *r, bool *ro, crs_plan_t *p, bool *po)
{
    (void)r; *ro = false; *po = false;
    const char *spec = getenv("SPD");
    if (!spec) return;
    Course_Reset(p);
    for (const char *s = spec; *s; ) {
        while (*s == ' ') s++;
        if (!*s) break;
        uint8_t ty = (s[0] == 'J') ? EV_JUNC : (s[0] == 'C') ? EV_CORNER : EV_FINISH;
        char turn = (ty == EV_FINISH) ? 'S' : s[1];
        uint8_t ex = 0U; uint32_t seg = 500U;
        s += (ty == EV_FINISH) ? 1 : 2;
        if (*s == ':') for (s++; *s && *s != ' ' && *s != '@'; s++)
            ex |= (*s == 'L') ? EX_L : (*s == 'S') ? EX_S : EX_R;
        if (*s == '@') { seg = (uint32_t)strtoul(s + 1, (char **)&s, 10); }
        Course_Add(p, ty, ex, turn, seg);
    }
    Course_Seal(p);
    *po = true;
}
