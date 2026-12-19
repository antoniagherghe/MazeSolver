# Archive (not compiled)
Old code kept for reference when the project switched to the left-hand-rule maze mode
(`source/maze_lhr.c`). The IDE only compiles `source/`, so nothing here is built.
- `source/line_follow.c` + `course*.c`: previous line follower with course memory (try 1 / try 2).
- `source/maze_run.c`, `maze_solver.c`: older time-based maze mapper.
- `source/hw_test.c`, `spin_test.c`: hardware / motor-balance test modes.
- `include/Config.h`: the Config.h before the change (all old tunables).
- `tools/`: course readers/maps, old PC simulation, recorded runs.
To bring a mode back, move its .c/.h into source/ and include/ and restore its Config values.
