/* Maze path memory, pure logic (no hardware): recording, dead-end removal, CRC. */
#include "path.h"
#include <string.h>
#include "fsl_debug_console.h"

#define PATH_MAGIC    0x50415448UL   /* "PATH" */
#define PATH_VERSION  3U   /* 2: distances per event, 3: exits per junction + wheel trim */

void Path_Reset(path_rec_t *p)
{
    memset(p, 0, sizeof(*p));
}

bool Path_Add(path_rec_t *p, char c, uint32_t dist, uint8_t exits)
{
    if (p->rawLen >= PATH_MAX_LEN) return false;
    p->raw[p->rawLen] = c;
    p->rawEx[p->rawLen] = exits;
    p->rawDist[p->rawLen] = (uint16_t)((dist > 65535U) ? 65535U : dist);
    p->rawLen++;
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
    switch (((a % 360) + 360) % 360) {
    case 90:  return 'R';
    case 180: return 'B';
    case 270: return 'L';
    default:  return 'S';
    }
}

/* stack reduction: after every new letter, while "x B y" ends the result, replace it */
uint16_t Path_Reduce(const char *in, uint16_t n, char *out)
{
    uint16_t k = 0;
    for (uint16_t i = 0; i < n; i++) {
        char c = in[i];
        if (c != 'L' && c != 'S' && c != 'R' && c != 'B') continue;   /* corners: skip */
        out[k++] = c;
        while (k >= 3U && out[k - 2U] == 'B') {
            out[k - 3U] = from_ang(ang(out[k - 3U]) + 180 + ang(out[k - 1U]));
            k -= 2U;
        }
    }
    return k;
}

/* Event-based reduction. A dead end B at k: the nearest junction before it (i) and after
 * it (j) are the same physical junction (in between only corners of the dead branch, driven
 * there and back). Replace i..j by one turn at i: x + 180 + y. i keeps its distance (the
 * straight that leads to the junction); the event after j keeps its own (it starts at the
 * junction). A result of B means the whole branch was dead: removed in a later round. */
uint16_t Path_Optimise(path_rec_t *p)
{
    uint16_t n = p->rawLen;
    for (uint16_t i = 0; i < n; i++) { p->opt[i] = p->raw[i]; p->optDist[i] = p->rawDist[i]; p->optEx[i] = p->rawEx[i]; }
    bool changed = true;
    while (changed) {
        changed = false;
        for (int k = 0; k < (int)n; k++) {
            if (p->opt[k] != 'B') continue;
            int i = k - 1, j = k + 1;
            while (i >= 0 && !Path_IsJunction(p->opt[i])) i--;
            while (j < (int)n && !Path_IsJunction(p->opt[j])) j++;
            if (i < 0 || j >= (int)n) continue;      /* dead end before the first junction */
            p->opt[i] = from_ang(ang(p->opt[i]) + 180 + ang(p->opt[j]));
            int removed = j - i;
            for (int m = i + 1; m + removed < (int)n; m++) {
                p->opt[m] = p->opt[m + removed];
                p->optDist[m] = p->optDist[m + removed];
                p->optEx[m] = p->optEx[m + removed];
            }
            n = (uint16_t)((int)n - removed);
            changed = true;
            break;
        }
    }
    p->optLen = n;
    return n;
}

static uint32_t crc32(const uint8_t *d, uint32_t n, uint32_t c)
{
    c = ~c;
    while (n--) {
        c ^= *d++;
        for (int b = 0; b < 8; b++) c = (c >> 1) ^ (0xEDB88320UL & (0U - (c & 1U)));
    }
    return ~c;
}

static uint32_t rec_crc(const path_rec_t *p)
{
    const uint8_t *head = (const uint8_t *)p;
    const uint8_t *tail = (const uint8_t *)&p->crc + sizeof(p->crc);
    uint32_t c = crc32(head, (uint32_t)((const uint8_t *)&p->crc - head), 0U);
    return crc32(tail, (uint32_t)((const uint8_t *)(p + 1) - tail), c);
}

void Path_Seal(path_rec_t *p)
{
    p->magic = PATH_MAGIC;
    p->version = PATH_VERSION;
    p->crc = rec_crc(p);
}

bool Path_IsValid(const path_rec_t *p)
{
    return p->magic == PATH_MAGIC && p->version == PATH_VERSION &&
           p->rawLen <= PATH_MAX_LEN && p->optLen <= PATH_MAX_LEN && p->crc == rec_crc(p);
}

static void print_str(const char *s, const uint16_t *d, uint16_t n)
{
    for (uint16_t i = 0; i < n; i++) PRINTF("%c", s[i]);
    PRINTF("  [");
    for (uint16_t i = 0; i < n; i++) PRINTF("%s%c%u", i ? " " : "", s[i], d[i]);
    PRINTF("]");
}

void Path_Print(const path_rec_t *p)
{
    PRINTF("#PATH RAW %u ", p->rawLen); print_str(p->raw, p->rawDist, p->rawLen); PRINTF("\r\n");
    PRINTF("#PATH OPT %u ", p->optLen); print_str(p->opt, p->optDist, p->optLen); PRINTF("\r\n");
}
