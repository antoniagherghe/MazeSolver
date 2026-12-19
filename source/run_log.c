/* Run recorder: RAM ring buffer of log_rec_t, see run_log.h. No hardware access here
 * (the flash write is in log_store.c), so the host simulator uses this file as is. */
#include "run_log.h"
#include "Config.h"
#include <string.h>

/* header page and records back to back, so one flash write stores both */
static struct {
    union { log_header_t h; uint8_t raw[LOG_HEADER_SIZE]; } head;
    log_rec_t rec[LOG_CAPACITY];
} s_log __attribute__((aligned(16)));

static uint32_t s_next;         /* ring index of the next record */
static uint32_t s_count;        /* records held (<= LOG_CAPACITY) */
static uint32_t s_dropped;
static uint32_t s_start;        /* Millis() at RunLog_Start */
static uint32_t s_lastSample;
static uint32_t s_runs;         /* runs since power-on */
static uint8_t  s_valid;        /* working sensors */

static int16_t clamp_i16(int32_t v) { return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v); }
static int8_t  clamp_i8(int32_t v)  { return (int8_t)(v > 127 ? 127 : v < -128 ? -128 : v); }

void RunLog_Start(uint32_t now, uint8_t valid)
{
    s_valid = valid;
    s_next = 0; s_count = 0; s_dropped = 0;
    s_start = now;
    s_lastSample = now - LOG_SAMPLE_MS;
    s_runs++;
}

void RunLog_Add(uint32_t now, log_type_t type, uint8_t bits, int32_t a, int32_t l, int32_t r)
{
    log_rec_t *p = &s_log.rec[s_next];
    p->ms   = (uint16_t)(now - s_start);
    p->type = (uint8_t)type;
    p->bits = bits;
    p->a    = clamp_i16(a);
    p->l    = clamp_i8(l);
    p->r    = clamp_i8(r);
    s_next = (s_next + 1U) % LOG_CAPACITY;
    if (s_count < LOG_CAPACITY) s_count++; else s_dropped++;
}

void RunLog_Sample(uint32_t now, uint8_t bits, bool hasPos, int32_t pos, int16_t l, int16_t r)
{
    if ((uint32_t)(now - s_lastSample) < LOG_SAMPLE_MS) return;
    s_lastSample = now;
    RunLog_Add(now, LOG_SAMPLE, bits, hasPos ? pos : LOG_NO_POS, l, r);
}

static void reverse(log_rec_t *a, uint32_t n)
{
    for (uint32_t i = 0, j = n - 1U; n > 1U && i < j; i++, j--) {
        log_rec_t t = a[i]; a[i] = a[j]; a[j] = t;
    }
}

static void fill_header(uint32_t now)
{
    log_header_t *h = &s_log.head.h;
    memset(s_log.head.raw, 0xFF, sizeof s_log.head.raw);
    h->magic = LOG_MAGIC;  h->version = LOG_VERSION;  h->recSize = sizeof(log_rec_t);
    h->count = s_count;    h->runMs = now - s_start;  h->dropped = s_dropped;
    h->saveCount = s_runs;
    const int32_t cfg[16] = {
        LF_TARGET_POS, LF_INCH_MS, LF_BASE_SPEED, (int32_t)(LF_KP * 100.0f),
        (int32_t)(LF_KI * 100.0f), (int32_t)(LF_KD * 100.0f), LF_SPIN_SPEED, LF_SPIN_SLOW,
        LF_FINISH_MS, LF_GAP_MS, LF_LOST_MS, LF_JUNC_CONFIRM,
        s_valid, LOG_SAMPLE_MS, LF_INCH_SPEED, LF_SPIN_STOP_MS };
    memcpy(h->cfg, cfg, sizeof cfg);
}

const uint8_t *RunLog_Finish(uint32_t now, uint32_t *bytes)
{
    /* oldest first: when the ring has wrapped, rotate it left by s_next */
    if (s_count == LOG_CAPACITY && s_next != 0U) {
        reverse(s_log.rec, s_next);
        reverse(&s_log.rec[s_next], LOG_CAPACITY - s_next);
        reverse(s_log.rec, LOG_CAPACITY);
        s_next = 0;
    }
    fill_header(now);
    /* whole 128-byte pages: flash is programmed in pages */
    uint32_t n = LOG_HEADER_SIZE + s_count * (uint32_t)sizeof(log_rec_t);
    *bytes = (n + 127U) & ~127U;
    return (const uint8_t *)&s_log;
}
