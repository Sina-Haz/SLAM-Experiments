# SLAM Intro

Kickoff chapter. Prints "Hello, SLAM!" style examples and a brief CMake / library demo. This
is the "getting your build system + C++ setup working" step before anything real happens.

## What's here

- `helloslam.cpp` — minimal "Hello World" executable.
- `libhello.cpp` / `libhello.h` — a tiny function `printHello()` built as both a static
  (`libhello.a`) and shared (`libhello.dylib`) library.
- `usehello.cpp` — links against the shared lib to call `printHello()`.
- `notes.md` — hand-written notes on monocular / stereo / RGB-D sensors and the classical
  visual SLAM pipeline (VO, backend optimization, loop closing, mapping). Also explains
  why monocular cameras only recover relative scale.

## Notes / observations

- The main purpose is to confirm CMake + the compiler toolchain are set up. Nothing depends
  on third-party math libraries here yet.
- `libhello.cpp` has no header include of its own `libhello.h` (relies on the caller
  declaring it), which is why the header lives in the same dir.

## How to run

```bash
cmake -S . -B build
cmake --build build -j
./build/helloSLAM
./build/useHello        # prints "Hello from Lib" via the shared lib
```

Binaries are written into `build/` (no install step configured).