#include "maze_solver.h"
#include "Config.h"
#include <string.h>
#include <math.h>

#ifndef MZ_POS_TOL_MIN_MS
#define MZ_POS_TOL_MIN_MS   80    /* fixed position tolerance (ms of travel) */
#endif
#ifndef MZ_SEG_NOISE
#define MZ_SEG_NOISE        0.06f /* expected random timing error per segment (6 %) */
#endif
#ifndef MZ_POS_TOL_MAX_MS
#define MZ_POS_TOL_MAX_MS   500   /* cap, so long runs don't merge distinct junctions */
#endif
#ifndef MZ_EXPLORE_AFTER_GOAL
#define MZ_EXPLORE_AFTER_GOAL 0  /* 1: after touching the goal, back out and check shortcuts */
#endif
#ifndef MZ_TURN_COST_MS
#define MZ_TURN_COST_MS     350   /* time penalty of a 90 degree turn for planning */
#endif

#define PLAN_MAGIC 0x4D415A45u    /* "MAZE" */

typedef struct {
    int32_t  x, y;
    uint8_t  exits;      /* absolute directions, bit d */
    uint8_t  explored;   /* absolute directions already driven */
    int16_t  nbr[4];
    uint16_t cost[4];
    uint8_t  goal;
    float    var;        /* position variance vs. the start (ms^2) */
} node_t;

static node_t  s_node[MZ_MAX_NODES];
static uint8_t s_n;
static int16_t s_cur;          /* last junction */
static uint8_t s_head;         /* absolute heading 0=N 1=E 2=S 3=W */
static uint8_t s_dep;          /* exit of s_cur we left through */
static float   s_var;          /* variance of the current position estimate (ms^2) */
static uint32_t s_minSeg;      /* shortest segment seen: junctions are never closer */
static bool    s_afterGoal;    /* goal found, now only exploring promising shortcuts */
static int16_t s_goal;
static uint32_t s_g[MZ_MAX_NODES];   /* known shortest time start -> node */
static uint32_t s_best;              /* known shortest time start -> goal */

static const int8_t DX[4] = { 0, 1, 0, -1 };
static const int8_t DY[4] = { 1, 0, -1, 0 };

static uint8_t rel2abs(uint8_t head, char r)
{
    switch (r) {
        case 'L': return (uint8_t)((head + 3U) & 3U);
        case 'R': return (uint8_t)((head + 1U) & 3U);
        case 'B': return (uint8_t)((head + 2U) & 3U);
        default:  return head;
    }
}
static char abs2rel(uint8_t head, uint8_t d)
{
    static const char r[4] = { 'S', 'R', 'B', 'L' };
    return r[(d + 4U - head) & 3U];
}

uint8_t Solver_NodeCount(void) { return s_n; }

static int16_t new_node(int32_t x, int32_t y, uint8_t exits)
{
    if (s_n >= MZ_MAX_NODES) return -1;
    node_t *k = &s_node[s_n];
    memset(k, 0, sizeof(*k));
    k->x = x; k->y = y; k->exits = exits;
    for (int i = 0; i < 4; i++) k->nbr[i] = -1;
    return (int16_t)s_n++;
}

void Solver_Start(void)
{
    s_n = 0;
    s_cur = new_node(0, 0, 1U << 0);   /* start: one exit, north */
    s_head = 0; s_dep = 0;
    s_node[0].explored = 1U << 0;
    s_var = 0;
    s_minSeg = 0xFFFFFFFFu;
    s_afterGoal = false;
    s_goal = -1;
}

static int32_t iabs32(int32_t v) { return v < 0 ? -v : v; }

/* nearest node (by known edges + cost) that still has an unexplored exit;
   returns the first direction to drive from 'from', or -1 */
typedef bool (*node_pred_t)(int i);
static bool pred_frontier(int i) { return (s_node[i].exits & ~s_node[i].explored) != 0; }
static int first_step_to(int16_t from, node_pred_t pred, bool allowFrom);
static int first_step_to_frontier(int16_t from) { return first_step_to(from, pred_frontier, false); }

static int first_step_to(int16_t from, node_pred_t pred, bool allowFrom)
{
    uint32_t dist[MZ_MAX_NODES];
    int8_t   firstDir[MZ_MAX_NODES];
    bool     done[MZ_MAX_NODES];
    for (int i = 0; i < s_n; i++) { dist[i] = 0xFFFFFFFFu; firstDir[i] = -1; done[i] = false; }
    dist[from] = 0;
    for (;;) {
        int u = -1;
        for (int i = 0; i < s_n; i++)
            if (!done[i] && dist[i] != 0xFFFFFFFFu && (u < 0 || dist[i] < dist[u])) u = i;
        if (u < 0) return -1;
        done[u] = true;
        if ((u != from || allowFrom) && pred(u)) return (u == from) ? 4 : firstDir[u];
        for (int d = 0; d < 4; d++) {
            int v = s_node[u].nbr[d];
            if (v < 0) continue;
            uint32_t nd = dist[u] + s_node[u].cost[d];
            if (nd < dist[v]) { dist[v] = nd; firstDir[v] = (u == from) ? (int8_t)d : firstDir[u]; }
        }
    }
}

static void dist_from_start(void)
{
    bool done[MZ_MAX_NODES];
    for (int i = 0; i < s_n; i++) { s_g[i] = 0xFFFFFFFFu; done[i] = false; }
    s_g[0] = 0;
    for (;;) {
        int u = -1;
        for (int i = 0; i < s_n; i++)
            if (!done[i] && s_g[i] != 0xFFFFFFFFu && (u < 0 || s_g[i] < s_g[u])) u = i;
        if (u < 0) break;
        done[u] = true;
        for (int d = 0; d < 4; d++) {
            int v = s_node[u].nbr[d];
            if (v >= 0 && s_g[u] + s_node[u].cost[d] < s_g[v]) s_g[v] = s_g[u] + s_node[u].cost[d];
        }
    }
    s_best = (s_goal >= 0) ? s_g[s_goal] : 0xFFFFFFFFu;
}
/* frontier node that could still be on a shorter route to the goal */
static bool pred_promising(int i)
{
    if (!pred_frontier(i) || s_g[i] == 0xFFFFFFFFu) return false;
    uint32_t h = (uint32_t)(iabs32(s_node[i].x - s_node[s_goal].x) + iabs32(s_node[i].y - s_node[s_goal].y));
    return s_g[i] + h < s_best;
}
static bool pred_goal(int i) { return i == s_goal; }

char Solver_OnJunction(uint32_t segMs, uint8_t relExits, bool isGoal)
{
    node_t *c = &s_node[s_cur];
    uint8_t arr = (uint8_t)((s_head + 2U) & 3U);
    int32_t x = c->x + DX[s_head] * (int32_t)segMs;
    int32_t y = c->y + DY[s_head] * (int32_t)segMs;

    uint8_t ex = (uint8_t)(1U << arr);
    if (relExits & MZ_EXIT_L) ex |= (uint8_t)(1U << rel2abs(s_head, 'L'));
    if (relExits & MZ_EXIT_S) ex |= (uint8_t)(1U << s_head);
    if (relExits & MZ_EXIT_R) ex |= (uint8_t)(1U << rel2abs(s_head, 'R'));

    { float e = MZ_SEG_NOISE * (float)segMs; s_var += e * e; }
    if (segMs >= 100U && segMs < s_minSeg) s_minSeg = segMs;

    /* 1) edge already known -> we know exactly where we are */
    int16_t k = c->nbr[s_dep];
    if (k >= 0 && (s_node[k].exits != ex || s_node[k].goal != isGoal)) k = -1;  /* mismatch: don't trust */

    /* 2) otherwise look for a matching node near the estimated position */
    if (k < 0) {
        int32_t tol = MZ_POS_TOL_MAX_MS;
        if (s_minSeg != 0xFFFFFFFFu && tol > (int32_t)(s_minSeg * 45U / 100U))
            tol = (int32_t)(s_minSeg * 45U / 100U);
        int32_t best = 0x7FFFFFFF;
        for (int i = 0; i < s_n; i++) {
            node_t *m = &s_node[i];
            if (m->exits != ex || m->goal != (uint8_t)isGoal || i == s_cur) continue;
            if (m->explored & (1U << arr)) continue;  /* that side was already driven elsewhere */
            int32_t t = MZ_POS_TOL_MIN_MS + (int32_t)(2.0f * sqrtf(s_var + m->var));
            if (t > tol) t = tol;
            int32_t d = iabs32(m->x - x) + iabs32(m->y - y);
            if (d <= t && d < best) { best = d; k = (int16_t)i; }
        }
    }

    if (k >= 0) {
        if (s_node[k].var < s_var) s_var = s_node[k].var;   /* snap to the known node */
        else s_node[k].var = s_var;
    } else {
        k = new_node(x, y, ex);
        if (k < 0) return 'X';
        s_node[k].goal = isGoal;
        s_node[k].var = s_var;
    }

    /* link edge */
    node_t *n = &s_node[k];
    c = &s_node[s_cur];
    if (c->nbr[s_dep] < 0 || segMs < c->cost[s_dep]) {
        c->nbr[s_dep] = k; c->cost[s_dep] = (uint16_t)(segMs > 65535u ? 65535u : segMs);
        n->nbr[arr] = s_cur; n->cost[arr] = c->cost[s_dep];
    }
    c->explored |= (uint8_t)(1U << s_dep);
    n->explored |= (uint8_t)(1U << arr);

    int dir = -1;
    if (isGoal) {
        s_goal = k;
#if MZ_EXPLORE_AFTER_GOAL
        if (!s_afterGoal) {
            dist_from_start();
            s_afterGoal = true;
            /* anything worth checking? then back out of the goal */
            for (int i = 0; i < s_n; i++) if (pred_promising(i)) { dir = arr; break; }
        }
        if (dir < 0) { s_cur = k; return 'G'; }
        s_cur = k; s_dep = (uint8_t)dir; s_head = (uint8_t)dir;
        return 'B';
#else
        s_cur = k; return 'G';
#endif
    }

    if (s_afterGoal) {
        dist_from_start();
        if (pred_promising(k)) {
            static const char order2[3] = { 'L', 'S', 'R' };
            for (int i = 0; i < 3 && dir < 0; i++) {
                uint8_t d = rel2abs(s_head, order2[i]);
                if ((n->exits & (1U << d)) && !(n->explored & (1U << d))) dir = d;
            }
        }
        if (dir < 0) { int f = first_step_to(k, pred_promising, false); if (f >= 0 && f < 4) dir = f; }
        if (dir < 0) { int f = first_step_to(k, pred_goal, false); if (f >= 0 && f < 4) dir = f; }
        if (dir < 0) return 'X';
        char a = abs2rel(s_head, (uint8_t)dir);
        s_cur = k; s_dep = (uint8_t)dir; s_head = (uint8_t)dir;
        return a;
    }

    /* choose: unexplored exit, left-hand order L, S, R */
    static const char order[3] = { 'L', 'S', 'R' };
    for (int i = 0; i < 3 && dir < 0; i++) {
        uint8_t d = rel2abs(s_head, order[i]);
        if ((n->exits & (1U << d)) && !(n->explored & (1U << d))) dir = d;
    }
    if (dir < 0) dir = first_step_to_frontier(k);
    if (dir < 0) return 'X';

    char act = abs2rel(s_head, (uint8_t)dir);
    s_cur = k; s_dep = (uint8_t)dir; s_head = (uint8_t)dir;
    return act;
}

/* Dijkstra over (node, heading) so turns can be penalised */
bool Solver_Plan(mz_plan_t *out)
{
    int goal = -1;
    for (int i = 0; i < s_n; i++) if (s_node[i].goal) { goal = i; break; }
    if (goal < 0) return false;

    enum { NS = MZ_MAX_NODES * 4 };
    static uint32_t dist[NS];
    static int16_t  prev[NS];
    static bool     done[NS];
    for (int i = 0; i < NS; i++) { dist[i] = 0xFFFFFFFFu; prev[i] = -1; done[i] = false; }
    dist[0 * 4 + 0] = 0;                 /* at start node, heading N */

    int end = -1;
    for (;;) {
        int u = -1;
        for (int i = 0; i < s_n * 4; i++)
            if (!done[i] && dist[i] != 0xFFFFFFFFu && (u < 0 || dist[i] < dist[u])) u = i;
        if (u < 0) break;
        done[u] = true;
        int node = u / 4, head = u % 4;
        if (node == goal) { end = u; break; }
        for (int d = 0; d < 4; d++) {
            int v = s_node[node].nbr[d];
            if (v < 0) continue;
            char r = abs2rel((uint8_t)head, (uint8_t)d);
            if (node != 0 && r == 'B') continue;          /* never plan a U-turn */
            if (node == 0 && d != 0) continue;            /* leave start forward */
            uint32_t tc = (node == 0 || r == 'S') ? 0u : (uint32_t)MZ_TURN_COST_MS;
            int vs = v * 4 + d;                            /* arrive at v heading d */
            uint32_t nd = dist[u] + s_node[node].cost[d] + tc;
            if (nd < dist[vs]) { dist[vs] = nd; prev[vs] = (int16_t)u; }
        }
    }
    if (end < 0) return false;

    /* walk back: states s0 -> s1 -> ... -> end */
    int16_t chain[MZ_MAX_LEGS + 1];
    int len = 0;
    for (int s = end; s >= 0 && len <= MZ_MAX_LEGS; s = prev[s]) chain[len++] = (int16_t)s;
    if (len > MZ_MAX_LEGS) return false;

    memset(out, 0, sizeof(*out));
    uint32_t total = 0;
    for (int i = len - 2, li = 0; i >= 0; i--, li++) {
        int from = chain[i + 1] / 4, to = chain[i] / 4, head = chain[i] % 4;
        mz_leg_t *L = &out->leg[li];
        L->segMs = s_node[from].cost[head];
        total += L->segMs;
        if (i == 0) {
            L->act = 'G';
        } else {
            int nextHead = chain[i - 1] % 4;
            L->act = abs2rel((uint8_t)head, (uint8_t)nextHead);
        }
        uint8_t e = 0;
        node_t *t = &s_node[to];
        if (t->exits & (1U << rel2abs((uint8_t)head, 'L'))) e |= MZ_EXIT_L;
        if (t->exits & (1U << head))                         e |= MZ_EXIT_S;
        if (t->exits & (1U << rel2abs((uint8_t)head, 'R'))) e |= MZ_EXIT_R;
        L->exits = e;
        out->n = (uint16_t)(li + 1);
    }
    out->totalMs = (uint16_t)(total > 65535u ? 65535u : total);
    return true;
}

static uint32_t crc32(const uint8_t *p, uint32_t len)
{
    uint32_t c = 0xFFFFFFFFu;
    while (len--) {
        c ^= *p++;
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (uint32_t)-(int32_t)(c & 1u));
    }
    return ~c;
}

void Plan_Seal(mz_plan_t *p)
{
    p->magic = PLAN_MAGIC;
    p->crc = crc32((const uint8_t *)p, (uint32_t)((const uint8_t *)&p->crc - (const uint8_t *)p));
}

bool Plan_IsValid(const mz_plan_t *p)
{
    if (p->magic != PLAN_MAGIC || p->n == 0 || p->n > MZ_MAX_LEGS) return false;
    return p->crc == crc32((const uint8_t *)p, (uint32_t)((const uint8_t *)&p->crc - (const uint8_t *)p));
}
#ifdef MZ_HOST_DEBUG
#include <stdio.h>
void Solver_Dump(void){ for(int i=0;i<s_n;i++){node_t*k=&s_node[i]; printf("  n%-2d (%6d,%6d) ex=%x expl=%x nbr=%d,%d,%d,%d\n",i,(int)k->x,(int)k->y,k->exits,k->explored,k->nbr[0],k->nbr[1],k->nbr[2],k->nbr[3]);} }
#endif
