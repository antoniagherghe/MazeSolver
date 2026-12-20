#ifndef COURSE_H
#define COURSE_H
/* Course memory: try 1 records every junction, corner and dead end; the dead ends are then
 * removed (shortest path, no loops) and the plan is stored in flash. Try 2 replays it. */
#include <stdint.h>
#include <stdbool.h>

#define CRS_MAX_EVENTS   120U

/* event types */
#define EV_JUNC     1U   /* real junction: 2 or more ways to go */
#define EV_CORNER   2U   /* 90-degree corner: only one way */
#define EV_DEAD     3U   /* dead end: U-turn */
#define EV_FINISH   4U   /* finish rectangle */
#define EV_STOP     5U   /* try 1 stopped before the finish (button / no line) */

/* exits seen at a junction */
#define EX_L        1U
#define EX_S        2U
#define EX_R        4U

typedef struct {
    uint8_t  type;      /* EV_* */
    uint8_t  exits;     /* EX_* seen (junctions) */
    char     turn;      /* 'L', 'S', 'R' or 'B' (U-turn) */
    uint8_t  reserved;
    uint16_t segMs;     /* driving time from the previous event to this one, at learn speed */
    uint16_t spinMs;    /* how long the spin of this turn took to find the line (0 = none) */
} crs_event_t;          /* 8 bytes */

typedef struct {
    uint32_t    magic;
    uint16_t    version;
    uint16_t    count;      /* events in ev[] */
    uint16_t    rawCount;   /* events recorded before simplifying (info) */
    uint16_t    deadLeft;   /* dead ends that could not be removed (should be 0) */
    uint16_t    seq;        /* run number (raw recordings in flash, newest = highest) */
    uint16_t    info;       /* CRS_INFO_*: which run it was and how long it took (0 = old) */
    uint32_t    crc;        /* CRC32 of everything after this field */
    crs_event_t ev[CRS_MAX_EVENTS];
} crs_plan_t;

/* info: bit 15 = a run on the stored route (else explorer). Explorer: bits 0-14 = run time in
   10 ms units. Route run: bits 13-14 = speed level (0 speedster, 1 aggressive, 2 aggressiver),
   bits 0-12 = run time in 10 ms units (max 81.9 s) */
#define CRS_INFO_SPEEDSTER        0x8000U
#define CRS_INFO_TIME_MASK        0x7FFFU
#define CRS_INFO_LEVEL_SHIFT      13U
#define CRS_INFO_ROUTE_TIME_MASK  0x1FFFU

void     Course_Reset(crs_plan_t *p);
bool     Course_Add(crs_plan_t *p, uint8_t type, uint8_t exits, char turn, uint32_t segMs);
/* removes dead ends (x, B, y at the same junction -> one turn); returns dead ends left */
uint16_t Course_Simplify(crs_plan_t *p);
void     Course_Seal(crs_plan_t *p);         /* sets magic, version and CRC */
bool     Course_IsValid(const crs_plan_t *p);

/* flash storage (course_flash.c), one 8 KB sector: slot 0 = plan (route for try 2),
   slots 1..7 = the last 7 raw recordings of try 1 (for the map), each with a run number.
   Course_Save adds raw as a new recording (overwriting the oldest) and replaces the plan,
   or keeps the stored plan when plan is NULL. */
bool     Course_Save(const crs_plan_t *raw, const crs_plan_t *plan);   /* erase + program + verify */
/* raw = the newest recording */
void     Course_Load(crs_plan_t *raw, bool *rawOk, crs_plan_t *plan, bool *planOk);

/* prints both records in a machine-readable form (for drawing the map) */
void     Course_Dump(const crs_plan_t *raw, bool rawOk, const crs_plan_t *plan, bool planOk);

#endif
