/* host stand-in for source/log_store.c: writes the log to the file named by $SIMLOG */
#include "run_log.h"
#include <stdio.h>
#include <stdlib.h>

bool LogStore_Save(const uint8_t *data, uint32_t bytes)
{
    const char *path = getenv("SIMLOG");
    if (path == NULL) return true;
    FILE *f = fopen(path, "wb");
    if (f == NULL) return false;
    bool ok = fwrite(data, 1, bytes, f) == bytes;
    fclose(f);
    return ok;
}
