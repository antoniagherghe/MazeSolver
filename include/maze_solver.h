#ifndef MAZE_SOLVER_H
#define MAZE_SOLVER_H
/* Pure maze logic (no hardware). Handles mazes WITH loops.
 *
 * Model: straight segments between junctions/corners that are ~90 degrees apart.
 * Without encoders, distance = segment time at the (constant) explore speed, so
 * every junction gets an estimated (x, y) in "milliseconds". A junction is
 * recognised as already visited if its position is close and its exits match.
 *
 * Try 1: Solver_OnJunction() picks unexplored exits (left first) and, when a
 *        junction is fully explored, routes back to the nearest unexplored one.
 *        Stops at the goal.
 * After try 1: Solver_Plan() runs Dijkstra (time + turn cost) over everything
 *        seen and produces the leg list that try 2 replays.
 */
#include <stdint.h>
#include <stdbool.h>

#define MZ_MAX_NODES   128
#define MZ_MAX_LEGS    128

/* relative exits seen at a junction */
#define MZ_EXIT_L  0x01
#define MZ_EXIT_S  0x02
#define MZ_EXIT_R  0x04

typedef struct {
    uint16_t segMs;    /* explore-speed time of the segment leading to this junction */
    char     act;      /* 'L','S','R' or 'G' (goal, last leg) */
    uint8_t  exits;    /* relative exits seen there (MZ_EXIT_*) */
} mz_leg_t;

typedef struct {
    uint32_t magic;
    uint16_t n;
    uint16_t totalMs;  /* estimated explore-speed time of the plan */
    mz_leg_t leg[MZ_MAX_LEGS];
    uint32_t crc;
} mz_plan_t;

void Solver_Start(void);
/* Call at every junction, corner, dead end or goal.
 * Returns 'L','S','R','B', 'G' (goal reached) or 'X' (explored all, no goal). */
char Solver_OnJunction(uint32_t segMs, uint8_t relExits, bool isGoal);
bool Solver_Plan(mz_plan_t *out);      /* false if no goal known */
uint8_t Solver_NodeCount(void);

void     Plan_Seal(mz_plan_t *p);      /* set magic + crc */
bool     Plan_IsValid(const mz_plan_t *p);

#endif
