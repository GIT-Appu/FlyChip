// The browser's door to the game: the same engine and the same flight.c, compiled to WebAssembly. link.js calls these.
#define main engine_main
#include "engine.c"
#undef main
#include <emscripten.h>

EMSCRIPTEN_KEEPALIVE void fly_start(int seed) { W.tb = -9; W.last = -99; build(0, (uint64_t)(unsigned)seed); }
EMSCRIPTEN_KEEPALIVE const char *fly_world(void) { return world(); }
EMSCRIPTEN_KEEPALIVE const char *fly_state(void) { return state(); }
EMSCRIPTEN_KEEPALIVE void fly_command(const char *line) { command(line); }
EMSCRIPTEN_KEEPALIVE void fly_run(double seconds) { for (int n = (int)(seconds*1000 + .5); n-- > 0; ) step(); }   // the chip's loop runs 1000 times a second
EMSCRIPTEN_KEEPALIVE int fly_test(int tri, int flights, int first) { return test(tri, flights, first, 1); }
