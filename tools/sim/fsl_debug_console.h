/* host stub for tools/lf_sim.c */
#ifndef FSL_DEBUG_CONSOLE_H
#define FSL_DEBUG_CONSOLE_H
int sim_printf(const char *fmt, ...);
#define PRINTF sim_printf
#endif
