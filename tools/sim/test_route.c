/* Unit test of route.c (speedster route following). Built and run by tools/sim/run.sh. */
#include "route.h"
#include <stdio.h>
#include <string.h>

static int fails;
#define CHECK(cond, name) do { if (cond) printf("OK       %s\n", name); \
                               else { printf("MISMATCH %s\n", name); fails++; } } while (0)

/* plan from "JL:LR CR:R JS:LS F" style tokens: type, turn, ':' exits */
static void make(crs_plan_t *p, const char *spec)
{
    Course_Reset(p);
    for (const char *s = spec; *s; ) {
        while (*s == ' ') s++;
        if (!*s) break;
        uint8_t ty = (s[0] == 'J') ? EV_JUNC : (s[0] == 'C') ? EV_CORNER : EV_FINISH;
        char turn = (ty == EV_FINISH) ? 'S' : s[1];
        uint8_t ex = 0U;
        s += (ty == EV_FINISH) ? 1 : 2;
        if (*s == ':') for (s++; *s && *s != ' '; s++)
            ex |= (*s == 'L') ? EX_L : (*s == 'S') ? EX_S : EX_R;
        Course_Add(p, ty, ex, turn, 500U);
    }
}

int main(void)
{
    crs_plan_t p; route_t r; char t = '?';

    make(&p, "JL:LR CR:R JS:LS F");
    Route_Start(&r, &p, 18.0f);
    CHECK(Route_Active(&r) && Route_NextSegMs(&r) == 500U, "starts on route");
    CHECK(Route_Junction(&r, EX_L | EX_R, &t) == ROUTE_MATCH && t == 'L', "junction: route turn L");
    CHECK(Route_Junction(&r, EX_R, &t) == ROUTE_MATCH && t == 'R', "corner found as a 1-exit junction");
    CHECK(Route_StraightThrough(&r, EX_L), "straight through a known S junction");
    CHECK(!Route_Active(&r) && r.onRoute, "only the finish left: no sprint, still on route");

    make(&p, "JS:LS F");
    Route_Start(&r, &p, 18.0f);
    CHECK(!Route_StraightThrough(&r, EX_L | EX_R), "no straight-through with an unknown branch");
    CHECK(Route_Junction(&r, EX_L, &t) == ROUTE_MATCH && t == 'S', "route S kept when the straight is hidden");

    make(&p, "JS:LS CL:L F");
    Route_Start(&r, &p, 18.0f);
    CHECK(Route_Junction(&r, EX_S, &t) == ROUTE_IGNORE && r.idx == 0U && r.onRoute,
          "only the straight seen (no branch): not the route junction, nothing consumed");
    CHECK(Route_Junction(&r, EX_R | EX_S, &t) == ROUTE_OFF && !r.onRoute,
          "a branch the route junction does not have: off route");

    make(&p, "JR:LR F");
    Route_Start(&r, &p, 18.0f);
    CHECK(Route_Junction(&r, EX_L, &t) == ROUTE_OFF && !r.onRoute, "route turn not among exits: off route");
    CHECK(Route_Junction(&r, EX_L | EX_R, &t) == ROUTE_OFF, "off route stays off");

    make(&p, "JL:LR F");                                   /* segMs 500 at 18 % = 9000 */
    Route_Start(&r, &p, 18.0f);
    CHECK(Route_Progress(&r) == 0.0f, "progress starts at 0");
    Route_Drive(&r, 36.0f, 125U);                          /* 4500 = half way */
    CHECK(Route_Progress(&r) > 0.49f && Route_Progress(&r) < 0.51f, "progress = distance / explorer distance");
    Route_NewSegment(&r);
    CHECK(Route_Progress(&r) == 0.0f, "new segment: progress back to 0");
    CHECK(Route_ExpectedDist(&r) == 9000.0f, "expected distance = explorer time x speed");

    make(&p, "CL:L JL:LS F");
    Route_Start(&r, &p, 18.0f);
    Route_Corner(&r, 'R', false);
    CHECK(r.onRoute && r.idx == 0U, "edge loss the other way: ignored (wobble)");
    Route_Corner(&r, 'L', false);
    CHECK(r.idx == 1U, "edge loss toward the route corner: consumed");
    Route_Corner(&r, 'R', true);
    CHECK(!r.onRoute, "line ended, wrong side: off route");

    make(&p, "JL:LR F");
    Route_Start(&r, &p, 18.0f);
    Route_Off(&r);
    CHECK(!Route_Active(&r), "dead end: off route");

    Route_Start(&r, 0, 18.0f);
    CHECK(!Route_Active(&r) && Route_Progress(&r) < 0.0f, "no plan: never on route");
    return fails ? 1 : 0;
}
