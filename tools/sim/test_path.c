/* Unit test of Path_Reduce (dead-end removal, left-hand rule table). */
#include "path.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

static int fails;
static void t(const char *in, const char *expect)
{
    char out[PATH_MAX_LEN + 1] = { 0 };
    uint16_t n = Path_Reduce(in, (uint16_t)strlen(in), out);
    out[n] = 0;
    int ok = strcmp(out, expect) == 0;
    if (!ok) fails++;
    printf("  %-16s -> %-8s %s\n", in, out, ok ? "OK" : "MISMATCH");
}

/* event reduction: "L100 B50 L20 ..." -> expected opt string with distances */
static void te(const char *ev, const char *expect)
{
    path_rec_t p; Path_Reset(&p);
    const char *q = ev;
    while (*q) { char c = *q++; unsigned d = (unsigned)strtoul(q, (char **)&q, 10); while (*q == ' ') q++; Path_Add(&p, c, d, 0); }
    Path_Optimise(&p);
    char out[512] = { 0 }; int k = 0;
    for (int i = 0; i < p.optLen; i++) k += sprintf(out + k, "%s%c%u", i ? " " : "", p.opt[i], p.optDist[i]);
    int ok = strcmp(out, expect) == 0;
    if (!ok) fails++;
    printf("  %-36s -> %-24s %s\n", ev, out, ok ? "OK" : "MISMATCH");
}

int main(void)
{
    printf("Path_Reduce:\n");
    t("LBL", "S"); t("LBS", "R"); t("LBR", "B"); t("SBL", "R"); t("SBS", "B");
    t("SBR", "L"); t("RBL", "B"); t("RBS", "L"); t("RBR", "S");
    t("SLBLR", "SSR");                 /* README example */
    t("LBLLBSl", "SR");                /* corners (lowercase) are ignored */
    t("LlBrLLBLBLl", "SR");            /* nested dead ends */
    t("LLBRL", "S");                   /* whole branch dead: LBR=B, then LBL=S */
    t("SSRS", "SSRS");                 /* nothing to remove */
    printf("Path_Optimise (events with distances):\n");
    te("L100 B50 L50 L300 B40 S40 l200 F150", "S100 R300 l200 F150");          /* maze 1 */
    te("L100 l80 B60 r60 L60 S500 F90", "S100 S500 F90");                     /* dead branch with corners */
    te("r50 L100 B30 L30 F400", "r50 S100 F400");                             /* corner on the route stays */
    te("L100 L80 B20 R20 L90 F50", "S100 F50");                               /* LBR = B, then LBL = S */
    return fails ? 1 : 0;
}
