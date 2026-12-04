# Benchmarks

Baseline for comparing changes. Run with:

```
wsl -d Ubuntu -- bash /mnt/c/Users/DanPeck/simple-physics-engine/scripts/bench-wsl.sh
```

## Setup

- Machine: 12th Gen Intel Core i7-1265U laptop, 12 logical cores, under WSL2 Ubuntu. The engine is single-threaded.
- Compiler: g++ 13.3.0, CMake `Release` (`-O3`), `double` precision, 120 Hz fixed step, 20 solver iterations.
- Workload: N boxes and spheres (alternating, mass 1) dropped in a grid into a walled pit. Two phases:
  - **falling**: seconds 1 to 3, a lot of new contacts every step.
  - **settled**: after 6 seconds, a pile at rest. This is what most scenes spend their time doing.
- Each phase is timed over 240 steps, three times from the same start, and the best is kept. Only the library is timed.

## Results (4 runs, range of best-of-three)

| bodies | phase | ms per step | steps per second | x real time at 120 Hz | manifolds per step | detection, ms |
|---:|---|---:|---:|---:|---:|---:|
| 100 | falling | 0.54 to 1.11 | 900 to 1860 | 7.5 to 15 | 137 | 0.04 to 0.07 |
| 100 | settled | 0.81 to 0.98 | 1020 to 1240 | 8.5 to 10 | 198 | 0.09 to 0.10 |
| 500 | falling | 3.9 to 6.2 | 160 to 260 | 1.3 to 2.2 | 639 | 0.38 to 0.55 |
| 500 | settled | 3.7 to 6.8 | 150 to 270 | 1.2 to 2.3 | 684 | 0.36 to 0.68 |
| 1000 | falling | 7.6 to 13.1 | 77 to 132 | 0.6 to 1.1 | 1249 | 1.1 to 2.0 |
| 1000 | settled | 7.8 to 12.9 | 77 to 128 | 0.6 to 1.1 | 1370 | 1.4 to 1.5 |

"x real time" is steps per second divided by 120: above 1 means the simulation runs faster than real time at a 120 Hz step.

## Reading the numbers

- **The runs vary by up to 2x** on this laptop (power management and other programs). Compare changes using several runs, not one.
- **Cost grows with the number of contacts, about 8 to 10 microseconds per manifold per step.** Going from 100 to 1000 bodies costs about 10 to 14 times more.
- **The solver is about 85 to 90% of a step; collision detection is 10 to 15%.** The solver does 20 iterations over every contact point, so it is the first place to look for speed.
- **Budget:** at 120 Hz a step must finish in 8.3 ms. 500 bodies fits with room to spare; 1000 bodies is borderline.

## Ideas to try later (not done)

- Fewer iterations for resting contacts, or sleeping bodies that have come to rest.
- Avoid per-step allocation in the solver (constraint arrays, the warm-start map).
- Group touching bodies into islands, which also allows solving islands in parallel.
- A faster broadphase for large, spread-out scenes (the current one sorts along x).
