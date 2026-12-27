# Vehicle routing benchmark

8-CPU x86_64 Linux box, Node.js 24.24.0. aich-swept 0.1.0 at `18754cb` and aich at `34388164`.
`npm test` on aich-swept passed 44 of 44 tests.

The car measures 4.91 × 1.87 × 2.20 m with a 2.80 m wheelbase and 0.30 m swept margin.
The 5.50 × 2.60 m bay requires directed entry and margins of 0.30 m per side and 0.245 m per end.
S1 reverses through a 2.80 m door. Its original library target uses 0.05 m and 0.02 rad tolerances.
Both S1 rows share the same aich query.

Scenarios ran concurrently. Times are medians of three planner calls with a 600 s limit per
three-call batch per side. Length and gear changes cover the inbound leg of the aich round trip
and the library's one-way path. Counts are settled poses for the library and expansions for aich
(200,000 budget). Dashes indicate no returned path or unavailable data.

| Scenario | Planner | Verdict | m | Gear changes | Count | Median ms |
|---|---|---|---:|---:|---:|---:|
| S1 garage | Library | Reached | 31.66 | 3 | 27,392 | 2,648 |
| S1 original | Library | Reached | 31.65 | 3 | 27,392 | 2,621 |
| S1 both targets | aich | Swept path blocked by wall | — | — | 55,277 | 110,486 |
| S2 carport, 90° off 3.5 m drive | Library | Wall collision | — | — | 272 | 43 |
| S2 | aich | Swept path blocked by wall | — | — | 492 | 977 |
| S3 three-point turn | Library | Reached | 29.90 | 12 | 17,824 | 1,858 |
| S3 | aich | Reached | 31.80 | 12 | 22,633 | 45,067 |
| S4 offset 2.8 m gate off 6 m lane | Library | Target blocked by the north wall | — | — | 101,627 | 8,581 |
| S4 | aich | Timeout at 600 s (1/3 runs) | — | — | — | — |
| C1 gate, 1.8 m clear | Library | Gate collision | — | — | 15 | 49 |
| C1 | aich | Swept path blocked by gate | — | — | 22 | 138 |
| C2 beam, 2.0 m clear | Library | Insufficient headroom | — | — | 15 | 37 |
| C2 | aich | Insufficient headroom | — | — | 22 | 107 |
| C3 ramp, 1:8 | Library | Reached | 10.21 | 0 | 1 | 33 |
| C3 | aich | Reached | 10.20 | 0 | 0 | 183 |

The ratio of aich to library median time was 23–42× on the lattice cases (S1–S3)
and 2.8–5.5× on the simple ones (C1–C3).

S4 had its target blocked by the north wall (bay end 0.1 m short of wall face with 0.3 m margin).
The first aich S4 run took 380.130 s. The batch timed out during the second run.

Aich replay found zero sweep faults on all 12 library paths. Each S1 path had 318 chords,
each S3 path 300 and each C3 path 103. All 12 passed directed entry and final bay fit.

## Reproducing the library workload

The fixtures in `bench/sites.js` port the seven synthetic plots from aich at `74cc0711`.
They model the road, driveway triangles, parcel edges, walls, gate spans and directed bay
directly. They omit the surrounding house model and the host's refusal prefix search.
Times cover one inbound `plan` call, excluding replay and fingerprinting.

After `npm ci` and `npm run build`, run `node bench/run.js` for three calls per site.
Compare each median and the sum of medians on the same machine. The SHA-256 digest covers
the JSON result including pose count, obstruction details, sampled poses and envelope.
Successful paths also undergo chord checks with clearance readings, directed entry replay
and a four-corner fit check.

Profile separately with `node --cpu-prof --cpu-prof-name=route.cpuprofile bench/run.js S3`
and run `node bench/profile.js route.cpuprofile`. Replace S3 with another site to profile it.
The summary assigns each sample once. Terrain includes wheel and underbody work, collision
includes obstacle checks, and GC measures collection time. Inlined arithmetic such as heading
ranking may remain attributed to the caller.

## Search performance for 0.2.0

Linux x86_64, Node.js 22.23.3, same host, three sequential calls per site in table order.
Sum of site medians improved 3.87×. Replay was outside the timer and was added to the
runner after the baseline was captured. All three JSON fingerprints per site matched
across versions. The three reached routes also passed replay with the 4952134 sweep.

| Site | 4952134 ms | aeb3295 ms | Settled | Result in both builds |
|---|---:|---:|---:|---|
| S1 | 25611.47 | 7251.37 | 28448 | 28.067 m, 5 gear changes |
| S2 | 330.41 | 87.90 | 380 | Body collision, wall2 |
| S3 | 14567.01 | 3627.42 | 16800 | 36.246 m, 10 gear changes |
| S4 | 156493.99 | 39865.85 | 166989 | Body collision, wall0 |
| C1 | 51.26 | 28.28 | 23 | Body collision, post3 and post4 |
| C2 | 51.18 | 16.25 | 23 | Headroom, beam5 |
| C3 | 15.79 | 8.59 | 1 | 10.200 m, 0 gear changes |
| Total | 197121.10 | 50885.66 | | |

Separate S3 CPU profiles took 15.77 s and 4.28 s. The original profile identified
repeated barycentric weight calculations, mesh splitting and plane setup as the main
cost. The planner now prepares faces once per query and delays hulls until clipping
or obstacle checks require them. Wheel support and obstacle checks remain the largest
costs. A larger percentage can reflect a smaller total sample count.

| S3 CPU samples | 4952134 | aeb3295 |
|---|---:|---:|
| Terrain | 76.05% | 51.29% |
| Obstacle sweep | 8.16% | 16.81% |
| Garbage collection | 9.01% | 10.81% |
| Trial traversal | 2.54% | 8.52% |
| Queue, ranking and expansion | 1.73% | 3.83% |
| Analytic expansion | 0.39% | 1.49% |
| Heuristic | 0.21% | 0.43% |
| Receipt | 0.85% | 3.69% |
| Other | 1.07% | 3.14% |

## Random parking courts

After building, run `node bench/sweep/run.js 17 12 2000` for twelve courts at seed 17 and a limit of
2,000 poses per search. The generator varies the gate, driveway, court, garage door and parking direction.
It uses a synthetic vehicle and flat ground. These samples exercise the planner and do not estimate the
frequency of any layout in the field.

Each JSON line gives the seed, zero-based index, dimensions in metres, approximate free area in square
metres, outcome, poses and planning time in milliseconds. Successful routes must pass the same clearance,
entry and final position checks as the fixed benchmarks. A search that reaches the pose cap is inconclusive.
Use `bash bench/sweep/run.sh 17 2 12 2000` to process seeds 17 and 18 concurrently on two available cores.
The wrapper emits results in seed order after both workers succeed.
