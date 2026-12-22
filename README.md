# AdvancedAlgo_Topic6_CCPP

Grid-based complete coverage path planning: STC, Wavefront, BA\*, and STC with fewer turns (STC-Opt).

## Build and test

Needs a C++17 compiler and CMake. The first build downloads GoogleTest.

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release    # without Ninja: drop "-G Ninja"
cmake --build build
ctest --test-dir build --output-on-failure
```

## Try an algorithm on a map

```bash
./build/demo stc maps/dev/maze-32-32-4.map    # stc, stc_opt, wavefront, ba_star, naive_dfs
```

It draws the map (`x` = missed cell), checks the path and prints coverage, steps, turns and overlap.
A 90° turn counts as 1 and a U-turn as 2.

## Write an algorithm

- Replace the whole content of `src/wavefront.cpp` or `src/ba_star.cpp`. The rules for the returned
  path are in `include/ccpp/planners.h`; `test_contract` checks them on every algorithm.
- Your own tests go in `tests/test_<algorithm>.cpp`; add them to `CMakeLists.txt` like `test_stc`.
- `naive_dfs` in `src/planners.cpp` is a small example that already works.
- Develop on `maps/dev/` (list and sources in `maps/README.md`).
- Do not count turns or overlap yourself: `evaluate_coverage()` in `metrics.h` does it for everyone.

## Reproduce the STC results

```bash
./build/bench_stc results maps
python scripts/plot_stc_results.py results    # needs numpy, scipy, matplotlib
```
