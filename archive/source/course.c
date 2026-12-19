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

/* Dead end at k: the nearest junction before it (i) and after it (j) are the same physical
 * junction (no junction in between, only corners that are driven there and back). Replace
 * i..j by one turn at that junction: x + 180 + y degrees. If that is 'B' the whole branch
 * was a dead end, which is removed in the next round. */
uint16_t Course_Simplify(crs_plan_t *p)
{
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
