#ifndef ROUTE_H
#define ROUTE_H
/* Speedster (SW3): follows the route the explorer (SW2) learned, event by event.
 * Pure logic (no hardware), host-testable: tools/sim/test_route.c.
 * As long as what the car finds matches the route it is "on route": it may sprint and use
 * the route's turn at each junction. The first mismatch puts it off route for the rest of
 * the run: the car then drives like the explorer (left priority, slow, spin turns). */
#include <stdint.h>
#include <stdbool.h>
#include "course.h"

typedef struct {
    const crs_plan_t *plan;
    uint16_t idx;           /* next route event */
    bool onRoute;
    float explorerSpeed;    /* % the explorer drove at: its segment time x this = distance */
    float segDist;          /* distance driven since the last event, in % x ms */
} route_t;

typedef enum {
    ROUTE_MATCH,            /* the next route event: *turn = the route's turn */
    ROUTE_IGNORE,           /* no branch seen (only the straight): not a junction, go on */
    ROUTE_OFF               /* does not fit the route: off route from now on */
} route_match_t;

void Route_Start(route_t *r, const crs_plan_t *plan, float explorerSpeed);
/* distance, in the same units the explorer's segment times are converted to: speed % x ms */
void Route_Drive(route_t *r, float speedPct, uint32_t ms);
void Route_NewSegment(route_t *r);              /* an event passed: distance back to 0 */
/* the explorer's distance to the next event (segment time x its speed), 0 = none */
float Route_ExpectedDist(const route_t *r);
/* distance driven / the explorer's distance to the next event; < 0 = not on route */
float Route_Progress(const route_t *r);
bool Route_Active(const route_t *r);            /* on route, with events left */
/* driving time the explorer took to reach the next event (0 = unknown) */
uint32_t Route_NextSegMs(const route_t *r);
/* junction or corner reached, exits seen (EX_*). MATCH when the next event fits: a branch
   was seen, the route's turn is among the exits (straight may be hidden by the blind
   sensors 2-3), and for a straight-on event every branch seen is one the explorer saw.
   IGNORE when no branch was seen at all. OFF otherwise. */
route_match_t Route_Junction(route_t *r, uint8_t exits, char *turn);
/* a junction is being confirmed with these branches seen: true (and consumed) when the
   route says to drive straight through it, so the car need not creep */
bool Route_StraightThrough(route_t *r, uint8_t seen);
/* a corner found by spinning toward turn ('L'/'R'). strict: a mismatch puts the car off
   route (the line ended under the bar); not strict: a mismatch is ignored (line lost at the
   edge, which a wobble at speed can cause) */
void Route_Corner(route_t *r, char turn, bool strict);
void Route_Off(route_t *r);
/* the next route event is a corner: its turn ('L'/'R'), else 0 */
char Route_NextCorner(const route_t *r);                     /* e.g. a dead end: the route never has one */

#endif
