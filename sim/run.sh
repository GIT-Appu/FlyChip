#!/bin/sh
# Builds the simulator and flies all 9 scenarios at the same time. Usage: sh sim/run.sh [flights per scenario] [v]
cd "$(dirname "$0")/.." && mkdir -p build && clang -O2 -Wall -o build/sim sim/sim.c flight/flight.c -lm || exit 1
echo "Random drones, 28-140 g, never tuned. Figures are median / worst 5%."
for k in 0 1 2 3 4 5 6 7 8; do ./build/sim $k "${1:-100}" $2 > build/r$k.txt & done; wait; cat build/r?.txt
