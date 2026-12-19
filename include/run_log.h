#ifndef RUN_LOG_H
#define RUN_LOG_H

/* Run recorder ("black box"): what the line follower saw and decided, kept in RAM during
 * a run and written to flash when the run ends (finish, SW2 stop, failed turn). It
 * survives power-off and reflashing the program. Read it with tools/runlog.py.
 *
 * Layout in flash at LOG_FLASH_ADDR: one 128-byte header page, then the records, oldest
 * first. When the RAM buffer is full the oldest records are dropped (the end of a run,
 * where things went wrong, is kept).
 */
#include <stdint.h>
#include <stdbool.h>

#define LOG_FLASH_ADDR    0x001E0000U   /* end of flash bank 1; the program is in bank 0 */
#define LOG_FLASH_SIZE    0x00020000U   /* 128 KB = 16 sectors of 8 KB */
#define LOG_HEADER_SIZE   128U
#define LOG_CAPACITY      ((LOG_FLASH_SIZE - LOG_HEADER_SIZE) / 8U)
#define LOG_MAGIC         0x474F4C52U   /* "RLOG" */
#define LOG_VERSION       1U

typedef enum {
    LOG_SAMPLE = 1, /* bits, a = position (LOG_NO_POS: no line), l/r = motor command */
    LOG_GO,         /* run started */
    LOG_JUNCTION,   /* junction seen: bits */
    LOG_DECIDE,     /* a = seen flags (1 left, 2 straight, 4 right), l = choice (LOG_CHOICE_*) */
    LOG_SPIN,       /* turn started: l = direction (-1 left, +1 right), a = reason (LOG_WHY_*) */
    LOG_ARMED,      /* turn: new line reached the turn-side sensors: bits */
    LOG_SPIN_DONE,  /* turn: line on the target sensor: bits */
    LOG_LOST,       /* line lost: a = last position, l = left branch recent, r = right recent */
    LOG_GAP,        /* line went into the blind gap: bits = last reading before it */
    LOG_FINISH,
    LOG_STOP,       /* SW2 pressed while running */
    LOG_TIMEOUT,    /* turn found no line */
    LOG_RAW         /* sensor sweep: bits = raw pins S<row>0..7 (1 = line), logged on change */
} log_type_t;

enum { LOG_CHOICE_LEFT = 1, LOG_CHOICE_STRAIGHT, LOG_CHOICE_RIGHT, LOG_CHOICE_UTURN };
enum { LOG_WHY_LEFT = 1, LOG_WHY_RIGHT, LOG_WHY_UTURN, LOG_WHY_MISSED_LEFT, LOG_WHY_MISSED_RIGHT,
       LOG_WHY_EDGE_LEFT, LOG_WHY_EDGE_RIGHT, LOG_WHY_DEADEND };
#define LOG_NO_POS  ((int16_t)0x7FFF)

typedef struct {
    uint16_t ms;      /* Millis() since the run started, low 16 bits (the reader unwraps) */
    uint8_t  type;    /* log_type_t */
    uint8_t  bits;    /* sensors, bit 0 = left-most */
    int16_t  a;
    int8_t   l, r;
} log_rec_t;          /* 8 bytes */

typedef struct {
    uint32_t magic, version, recSize, count;
    uint32_t runMs;            /* run length */
    uint32_t dropped;          /* records dropped because the buffer was full */
    uint32_t saveCount;        /* runs since the board was powered on (this is run number ...) */
    int32_t  cfg[16];          /* settings of this run, see fill_header in run_log.c */
} log_header_t;

/* valid = mask of working sensors (bit 0 = left-most), stored in the header */
void RunLog_Start(uint32_t now, uint8_t valid);
void RunLog_Add(uint32_t now, log_type_t type, uint8_t bits, int32_t a, int32_t l, int32_t r);
/* periodic sample, at most every LOG_SAMPLE_MS */
void RunLog_Sample(uint32_t now, uint8_t bits, bool hasPos, int32_t pos, int16_t l, int16_t r);
/* puts the records in order and fills the header; returns them for storing */
const uint8_t *RunLog_Finish(uint32_t now, uint32_t *bytes);

/* store.c: writes the finished log to flash (or a file in the simulator). true = ok */
bool LogStore_Save(const uint8_t *data, uint32_t bytes);

#endif
