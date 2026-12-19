#ifndef PATH_H
#define PATH_H
/* Maze path memory (pure logic, host-testable).
 *
 * Try 1 (explore, left-hand rule) records every event with the distance driven since the
 * previous event (dist units: 1 = 1 ms of driving at LF_BASE_SPEED, no encoders):
 *   'L' 'S' 'R'  choice taken at a junction (2 or more exits)
 *   'B'          dead end: U-turn
 *   'l' 'r'      plain corner (only one way on)
 *   'F'          finish box
 * Path_Optimise removes the dead ends: x B y at the same junction -> one turn
 * (L=270, S=0, R=90, B=180 degrees, sum mod 360):
 *   LBL=S LBS=R LBR=B SBL=R SBS=B SBR=L RBL=B RBS=L RBR=S
 * and drops the corners inside dead branches. The result (opt[] + optDist[]) is the
 * shortest route with the length of every straight: try 2 takes one letter per junction
 * and sprints on the long straights. */
#include <stdint.h>
#include <stdbool.h>

#define PATH_MAX_LEN   200U

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t rawLen;
    uint16_t optLen;
    uint16_t reserved;
    uint32_t crc;                        /* CRC32 of everything after this field */
    char     raw[PATH_MAX_LEN];          /* try 1, every event */
    char     opt[PATH_MAX_LEN];          /* shortest route (junctions, corners, F) */
    uint16_t rawDist[PATH_MAX_LEN];      /* distance from the previous event */
    uint16_t optDist[PATH_MAX_LEN];
} path_rec_t;

void     Path_Reset(path_rec_t *p);
bool     Path_Add(path_rec_t *p, char c, uint32_t dist);   /* append to raw[] */
uint16_t Path_Optimise(path_rec_t *p);             /* raw -> opt, returns optLen */
void     Path_Seal(path_rec_t *p);                 /* magic, version, CRC */
bool     Path_IsValid(const path_rec_t *p);
void     Path_Print(const path_rec_t *p);          /* "#PATH RAW ..." / "#PATH OPT ..." */

static inline bool Path_IsJunction(char c) { return c == 'L' || c == 'S' || c == 'R'; }
static inline bool Path_IsCorner(char c)   { return c == 'l' || c == 'r'; }

/* letters only reduction (junction letters + B, corners skipped), for tests */
uint16_t Path_Reduce(const char *in, uint16_t n, char *out);

/* flash storage (path_flash.c): one record in the second-to-last flash sector */
bool     Path_Save(const path_rec_t *p);           /* erase + program + verify */
bool     Path_Load(path_rec_t *p);

#endif
