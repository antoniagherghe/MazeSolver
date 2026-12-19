/* Speedster route following, pure logic. See route.h. */
#include "route.h"

static const crs_event_t *next_event(const route_t *r)
{
    if (!r->onRoute || r->plan == 0 || r->idx >= r->plan->count) return 0;
    return &r->plan->ev[r->idx];
}

static uint8_t exit_of(char t)
{
    return (t == 'L') ? EX_L : (t == 'R') ? EX_R : (t == 'S') ? EX_S : 0U;
}

void Route_Start(route_t *r, const crs_plan_t *plan)
{
    r->plan = plan;
    r->idx = 0U;
    r->onRoute = (plan != 0) && plan->count > 0U;
}

bool Route_Active(const route_t *r)
{
    const crs_event_t *e = next_event(r);
    return e != 0 && e->type != EV_FINISH;
}

uint32_t Route_NextSegMs(const route_t *r)
{
    const crs_event_t *e = next_event(r);
    return e ? e->segMs : 0U;
}

char Route_NextCorner(const route_t *r)
{
    const crs_event_t *e = next_event(r);
    if (e == 0 || e->type != EV_CORNER || (e->turn != 'L' && e->turn != 'R')) return 0;
    return e->turn;
}

void Route_Off(route_t *r)
{
    r->onRoute = false;
}

bool Route_Junction(route_t *r, uint8_t exits, char *turn)
{
    const crs_event_t *e = next_event(r);
    bool fits = e != 0 && exits != 0U && (e->type == EV_JUNC || e->type == EV_CORNER) &&
                (e->turn == 'S' || (exit_of(e->turn) & exits) != 0U);
    if (!fits) { Route_Off(r); return false; }
    *turn = e->turn;
    r->idx++;
    return true;
}

bool Route_StraightThrough(route_t *r, uint8_t seen)
{
    const crs_event_t *e = next_event(r);
    if (e == 0 || e->type != EV_JUNC || e->turn != 'S') return false;
    if ((seen & (uint8_t)~e->exits) != 0U) return false;     /* a branch the route never saw */
    r->idx++;
    return true;
}

void Route_Corner(route_t *r, char turn, bool strict)
{
    const crs_event_t *e = next_event(r);
    if (e != 0 && (e->type == EV_CORNER || e->type == EV_JUNC) && e->turn == turn) {
        r->idx++;
        return;
    }
    if (strict) Route_Off(r);
}
