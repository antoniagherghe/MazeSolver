/* Course memory, pure logic (no hardware): recording, dead-end removal, CRC. */
#include "course.h"
#include <string.h>
#include "fsl_debug_console.h"

#define CRS_MAGIC    0x43525331UL   /* "CRS1" */
#define CRS_VERSION  2U   /* 2: run number (seq), spin time per event */

void Course_Reset(crs_plan_t *p)
{
    memset(p, 0, sizeof(*p));
}

bool Course_Add(crs_plan_t *p, uint8_t type, uint8_t exits, char turn, uint32_t segMs)
{
    if (p->count >= CRS_MAX_EVENTS) return false;
    crs_event_t *e = &p->ev[p->count++];
    e->type = type;
    e->exits = exits;
    e->turn = turn;
    e->segMs = (uint16_t)((segMs > 65535U) ? 65535U : segMs);
    p->rawCount = p->count;
    return true;
}

static int ang(char t)
{
    switch (t) {
    case 'L': return 270;
    case 'R': return 90;
    case 'B': return 180;
    default:  return 0;     /* 'S' */
    }
}

static char from_ang(int a)
{
    a %= 360;
    if (a < 0) a += 360;
    switch (a) {
    case 90:  return 'R';
    case 180: return 'B';
    case 270: return 'L';
    default:  return 'S';
    }
}

/* A junction missed on the way back from a dead end (the explorer drove straight through it,
 * e.g. while it still ignores junctions right after the U-turn) breaks the rule below: the
 * junction after the dead end is then the NEXT junction, and merging it with the one before
 * makes it vanish from the route (mat 2026-12-19: the speedster took a left there). */
#define CRS_RETURN_SLACK_MS  200U   /* the way back is normally SHORTER than the way in */

/* exits the junction ev (arrived on heading 0, exits ev->exits, turned ev->turn) shows when the
 * car comes back to it from the branch it took: every other direction, relative to the new
 * heading */
static uint8_t exits_on_return(const crs_event_t *ev)
{
    int out = ang(ev->turn), back = out + 180;
    int dirs[4] = { 180, -1, -1, -1 };              /* where it came from */
    if (ev->exits & EX_L) dirs[1] = 270;
    if (ev->exits & EX_S) dirs[2] = 0;
    if (ev->exits & EX_R) dirs[3] = 90;
    uint8_t ex = 0U;
    for (int k = 0; k < 4; k++) {
        if (dirs[k] < 0 || dirs[k] == out) continue;
        char t = from_ang(dirs[k] - back);
        ex |= (t == 'L') ? EX_L : (t == 'S') ? EX_S : (t == 'R') ? EX_R : 0U;
    }
    return ex;
}

/* junction i, dead end i+1, junction i+2: was a junction missed between the dead end and i+2?
 * Both must hold: i+2 shows an exit the junction i cannot have on the way back, and the way
 * back took longer than the way in. Then the car drove straight through junction i: put it
 * back (turn S), and take the way back to it off the next segment. */
static void repair_missed_returns(crs_plan_t *p)
{
    for (int k = 1; k + 1 < (int)p->count; k++) {
        const crs_event_t *i = &p->ev[k - 1], *d = &p->ev[k];
        crs_event_t *j = &p->ev[k + 1];
        if (d->type != EV_DEAD || i->type != EV_JUNC || j->type != EV_JUNC) continue;
        uint8_t expect = exits_on_return(i);
        if ((j->exits & (uint8_t)~expect) == 0U) continue;
        if ((uint32_t)j->segMs <= (uint32_t)d->segMs + CRS_RETURN_SLACK_MS) continue;
        if (p->count >= CRS_MAX_EVENTS) return;
        crs_event_t missed = { 0 };
        missed.type = EV_JUNC;
        missed.exits = expect;
        missed.turn = 'S';
        missed.segMs = d->segMs;                      /* the way back <= the way in */
        j->segMs = (uint16_t)(j->segMs - d->segMs);   /* from there on: the rest */
        memmove(&p->ev[k + 2], &p->ev[k + 1], (size_t)((int)p->count - k - 1) * sizeof(crs_event_t));
        p->ev[k + 1] = missed;
        p->count++;
        k++;
    }
}

/* Dead end at k: the nearest junction before it (i) and after it (j) are the same physical
 * junction (no junction in between, only corners that are driven there and back). Replace
 * i..j by one turn at that junction: x + 180 + y degrees. If that is 'B' the whole branch
 * was a dead end, which is removed in the next round. */
uint16_t Course_Simplify(crs_plan_t *p)
{
    repair_missed_returns(p);
    bool changed = true;
    while (changed) {
        changed = false;
        for (int k = 0; k < (int)p->count; k++) {
            if (p->ev[k].type != EV_DEAD) continue;
            int i = k - 1, j = k + 1;
            while (i >= 0 && p->ev[i].type != EV_JUNC) i--;
            while (j < (int)p->count && p->ev[j].type != EV_JUNC) j++;
            if (i < 0 || j >= (int)p->count) continue;
            char t = from_ang(ang(p->ev[i].turn) + 180 + ang(p->ev[j].turn));
            p->ev[i].turn = t;
            if (t == 'B') p->ev[i].type = EV_DEAD;
            /* remove i+1 .. j */
            int removed = j - i;
            memmove(&p->ev[i + 1], &p->ev[j + 1], (size_t)((int)p->count - j - 1) * sizeof(crs_event_t));
            p->count = (uint16_t)((int)p->count - removed);
            changed = true;
            break;
        }
    }
    uint16_t dead = 0;
    for (uint16_t k = 0; k < p->count; k++) if (p->ev[k].type == EV_DEAD) dead++;
    p->deadLeft = dead;
    return dead;
}

static uint32_t crc32(const uint8_t *d, uint32_t n)
{
    uint32_t c = 0xFFFFFFFFUL;
    while (n--) {
        c ^= *d++;
        for (int b = 0; b < 8; b++) c = (c >> 1) ^ (0xEDB88320UL & (0U - (c & 1U)));
    }
    return ~c;
}

static uint32_t plan_crc(const crs_plan_t *p)
{
    const uint8_t *start = (const uint8_t *)&p->crc + sizeof(p->crc);
    return crc32(start, (uint32_t)((const uint8_t *)(p + 1) - start))
         ^ crc32((const uint8_t *)p, (uint32_t)((const uint8_t *)&p->crc - (const uint8_t *)p));
}

void Course_Seal(crs_plan_t *p)
{
    p->magic = CRS_MAGIC;
    p->version = CRS_VERSION;
    p->crc = plan_crc(p);
}

bool Course_IsValid(const crs_plan_t *p)
{
    return p->magic == CRS_MAGIC && p->version == CRS_VERSION &&
           p->count <= CRS_MAX_EVENTS && p->crc == plan_crc(p);
}

static void dump_one(const char *name, const crs_plan_t *p, bool ok)
{
    if (!ok) { PRINTF("#COURSE %s none\r\n", name); return; }
    PRINTF("#COURSE %s %u\r\n", name, p->count);
    for (uint16_t i = 0; i < p->count; i++) {
        const crs_event_t *e = &p->ev[i];
        PRINTF("E %u %c %c %c%c%c %u %u\r\n", i,
               e->type == EV_JUNC ? 'J' : e->type == EV_CORNER ? 'C' : e->type == EV_DEAD ? 'D' : e->type == EV_STOP ? 'X' : 'F',
               e->turn,
               (e->exits & EX_L) ? 'L' : '-', (e->exits & EX_S) ? 'S' : '-', (e->exits & EX_R) ? 'R' : '-',
               e->segMs, e->spinMs);
    }
}

void Course_Dump(const crs_plan_t *raw, bool rawOk, const crs_plan_t *plan, bool planOk)
{
    PRINTF("\r\n#COURSE BEGIN\r\n");
    dump_one("RAW", raw, rawOk);
    dump_one("PLAN", plan, planOk);
    PRINTF("#COURSE END\r\n");
}
