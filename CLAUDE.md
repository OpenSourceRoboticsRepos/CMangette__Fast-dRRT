# CLAUDE.md

## What this is
MATLAB code for "Multi-Robot Coordinated Planning in Confined Environments under Kinematic Constraints" (Mangette & Tokekar, IROS 2020). Twelve car-like vehicles (3 per approach, 4 approaches) cross an unsignalised intersection. Each vehicle gets an individual roadmap of curvature-continuous (SCC) paths (CC-PRM); a composite planner (discrete RRT, dRRT*) searches the tensor product of the roadmaps. The paper's contribution, Fast-dRRT, adds a "brute-force connector" that, when no collision-free composite expansion exists, builds a hybrid node in which lower-priority vehicles wait (priority inferred from swept-polygon overlaps).

## Layout
- `Central Planner/fast_dRRT.m` - paper method (dRRT with informed expansion + brute-force connector, plotting disabled).
- `Central Planner/dRRT_Star.m` - baseline dRRT* without the connector. `dRRT_star.m` - connector + live plotting (older; its `Xor{i,j}` indexing is buggy).
- `Individual Roadmap Scripts/` - roadmap pre-computation (`Precompute_Roadmaps.m`, `CC_PRM.m`, travel costs `H`, `Path_Polygon.m` swept polygons). Hard-coded Windows paths.
- `SCC Paths/` - simple-continuous-curvature steering (`Steer.m`, `SCC_Path.m`, Fresnel integrals `fcs.c` MEX).
- `Local Controller/` - `PRM_V6.mat` (pre-computed roadmaps `G`, costs `H`, `valid_indices`, start/goal `Qi`/`Qf` for 12 vehicles; 300 nodes each), `Target_Velocities.m` (time-parameterised reference trajectories), `Intersection_Scenario_1.m` (Automated Driving Toolbox scenario, visualisation only).
- `Intersection_Simulation.m` - original top-level script (plan -> trajectories -> drivingScenario animation); MATLAB-only, hard-coded paths.
- No README, no tests.

## Build / run (Docker, GNU Octave)
```
docker build --progress=plain -t osrr/cmangette__fast-drrt:demo .
docker run --rm --name osrr_fastdrrt osrr/cmangette__fast-drrt:demo
docker run --rm -e PLANNER=fast_dRRT -e NROBOTS=12 -e SEED=4 osrr/cmangette__fast-drrt:demo octave-cli /repo/docker/run_demo.m
```
Prints `[demo] RESULT: PASS|FAIL`. CPU only, ~1 GB image (ubuntu:24.04 + apt octave 8.4).

## Docker / replication files (untracked, added for replication)
- `Dockerfile` - ubuntu 24.04 + octave; copies the repo to `/repo`.
- `docker/octave_shim/polyshape.m` - minimal classdef replacement of MATLAB `polyshape` (union of convex pieces; `overlaps` via separating-axis test; `intersect` only for emptiness; `union` concatenates).
- `docker/octave_shim/round.m` - MATLAB `round(x,n)`.
- `docker/run_demo.m` - loads `PRM_V6.mat`, rebuilds the swept-vehicle polygons (the stored `polyshape` objects are opaque MCOS objects Octave cannot read) as unions of 3.6 x 1.8 m vehicle rectangles at every stored path sample, runs the planner, checks goals and that per composite step all swept volumes / waiting footprints are pairwise disjoint (PASS criterion), then runs the paper's `Target_Velocities` stage and reports sampled footprint overlaps every 10 ms (informational: the velocity profile lags the waypoints by up to ~0.15 m, which can cause grazing contacts where the plan has ~0.1 m clearance).
- `docker/test_polyshape_shim.m` - checks the shim against a brute-force polygon intersection test.
- `docker/run_demo.sh` - default CMD: shim test, Fast-dRRT 12 vehicles x 3 seeds, dRRT* baseline (4 and 12 vehicles) under a time limit.

## Not reproduced
Roadmap pre-computation (`Precompute_Roadmaps.m`, needs real polyshape union/polybuffer and the MEX) and the drivingScenario animation (Automated Driving Toolbox). The bundled pre-computed roadmaps are used instead.
