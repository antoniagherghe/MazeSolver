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
} route_t;

void Route_Start(route_t *r, const crs_plan_t *plan);
bool Route_Active(const route_t *r);            /* on route, with events left */
/* driving time the explorer took to reach the next event (0 = unknown) */
uint32_t Route_NextSegMs(const route_t *r);
/* junction or corner reached, exits seen (EX_*): true and *turn = the route's turn when the
   next event fits (a turn among the exits, or straight, which the blind sensors 2-3 can
   hide); false = off route from now on */
bool Route_Junction(route_t *r, uint8_t exits, char *turn);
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
