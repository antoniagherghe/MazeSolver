#include "course.h"
bool Course_Save(const crs_plan_t *r, const crs_plan_t *p){(void)r;(void)p; return true;}
void Course_Load(crs_plan_t *r, bool *ro, crs_plan_t *p, bool *po){(void)r;(void)p;*ro=false;*po=false;}
