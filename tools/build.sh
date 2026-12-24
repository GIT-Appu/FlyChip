#!/bin/sh
# Puts the playable site into dist/. Needs emcc (Emscripten) on the PATH, or Docker.
set -e; cd "$(dirname "$0")/.."; rm -rf dist; mkdir -p dist
FLAGS="-O2 -o dist/engine.js game/web.c flight/flight.c -sMODULARIZE -sEXPORT_NAME=FlyEngine -sENVIRONMENT=web,node -sEXPORTED_RUNTIME_METHODS=ccall,cwrap -sSTACK_SIZE=1MB"
if command -v emcc >/dev/null; then emcc $FLAGS; else docker run --rm -u "$(id -u):$(id -g)" -v "$PWD:/src" -w /src emscripten/emsdk:3.1.64 emcc $FLAGS; fi
cp web/index.html web/net.js web/link.js web/phone.js web/preview.jpg dist/
node tools/remote.js
