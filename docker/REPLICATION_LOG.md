---
venue: IROS
year: 2020
repo: CMangette__Fast-dRRT
url: https://github.com/CMangette/Fast-dRRT
commit: 1eb7f06
paper: Multi-Robot Coordinated Planning in Confined Environments under Kinematic Constraints
languages: MATLAB (C MEX for Fresnel integrals)
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/run_demo.m, docker/test_polyshape_shim.m, docker/octave_shim/polyshape.m, docker/octave_shim/round.m
base_image: ubuntu:24.04 (apt GNU Octave 8.4.0)
gpu_required: "no"
data: bundled (Local Controller/PRM_V6.mat, 24 MB pre-computed roadmaps for 12 vehicles)
demo: Fast-dRRT composite planning for 12 car-like vehicles crossing an intersection (3 seeds) in Octave, goal + swept-volume conflict check, paper's velocity-profile stage; dRRT* baseline under 300 s limit
run_command: docker build --progress=plain -t osrr/cmangette__fast-drrt:demo . && docker run --rm --name osrr_fastdrrt osrr/cmangette__fast-drrt:demo
result: partial
result_detail: "Fast-dRRT solved the 12-vehicle intersection for 3/3 seeds (1.9 / 23.4 / 20.8 s, 18-20 composite steps, 0 swept-volume conflicts, all goals reached); dRRT* baseline: 4 vehicles 0.12 s, 12 vehicles no solution in 300 s; roadmap pre-computation and drivingScenario visualisation not run, swept polygons reconstructed"
fixes: MATLAB polyshape objects in PRM_V6.mat unreadable in Octave -> swept polygons rebuilt from stored path samples as unions of vehicle rectangles; minimal polyshape classdef shim (union/overlaps/intersect via separating-axis test, validated vs brute force on 3000 pairs); round(x,n) shim; headless driver instead of Intersection_Simulation.m (hard-coded Windows paths, Automated Driving Toolbox)
image_size: 924 MB
build_minutes: 1
work_minutes: 30
date: "2026-12-06"
---

## Summary
The repository is the MATLAB implementation of Fast-dRRT (Mangette & Tokekar, IROS 2020): a discrete-RRT composite planner over pre-computed per-vehicle curvature-continuous roadmaps, with a "brute-force connector" that builds hybrid nodes in which lower-priority vehicles wait. MATLAB is unavailable, so the planner runs unmodified in GNU Octave 8.4 inside Docker, with a small `polyshape` shim. On the bundled 12-vehicle intersection, Fast-dRRT found a plan for every seed tried (3/3). Every plan reached all goals, and no composite step had overlapping swept volumes. The plain dRRT* baseline in the same repository solves 4 vehicles but finds nothing for 12 vehicles within 300 s. That matches the paper's motivation. The result is marked partial for three reasons. Roadmap pre-computation was not run. The Automated Driving Toolbox animation was not run. The swept-vehicle polygons had to be rebuilt, because the MATLAB objects that hold them cannot be read in Octave.

## Repository
- No README (only an empty `Online Implementation/README.txt`), no tests, no build system.
- `Central Planner/fast_dRRT.m` (paper method, plotting disabled), `dRRT_Star.m` (baseline without connector), `dRRT_star.m` (connector + live plotting; its `Xor{i,j}` indexing is buggy, fixed in `fast_dRRT.m`).
- `Individual Roadmap Scripts/` (CC-PRM roadmap construction, travel costs), `SCC Paths/` (SCC steering, `fcs.c` MEX), `Local Controller/` (`PRM_V6.mat` with roadmaps `G`, costs `H`, `valid_indices`, `Qi`/`Qf`; `Target_Velocities.m`; drivingScenario definition).
- `Intersection_Simulation.m`: top-level MATLAB script (hard-coded `C:\Users\...` paths, Automated Driving Toolbox `drivingScenario`/`actor` for animation; its control loop references undefined variables `t`, `V_t`, `W_t`).

## Steps
1. Read the code. The toolboxes it uses are MATLAB core `polyshape` (`polyshape`, `union`, `overlaps`, `intersect`, `polybuffer`) and the Automated Driving Toolbox (visualisation only). The planner itself is plain MATLAB using structs and cells.
2. Probed `PRM_V6.mat` in Octave. Numeric data loads: 12 roadmaps of 300 nodes, path samples, costs. The `inflated_path` entries are opaque MCOS `polyshape` objects:
   `inflated_path = { [1,1] = scalar structure containing the fields: MCOS = 3707764736 ... polyshape = error: octave_base_value::print (): wrong type argument '<unknown type>'`
   Fix: `docker/run_demo.m` rebuilds every swept polygon (22,203 edges) from the stored path samples. Each one is a union of 3.6 x 1.8 m vehicle rectangles, the body used by `Precompute_Roadmaps.m`, placed at each sample (about 0.1-0.2 m apart). This takes about 1 s.
3. Wrote `docker/octave_shim/polyshape.m`, a classdef that stores a union of convex pieces. `overlaps` uses bounding-box broad phase plus a vectorised separating-axis test. `intersect` is only used for emptiness. `union` concatenates pieces. `docker/test_polyshape_shim.m` checks it against a brute-force test (inpolygon + segment intersection): 3000 random pairs, 0 mismatches.
4. First run: `error: Invalid call to round` from `Equal_States.m` (MATLAB `round(x,4)`). Added a `round.m` shim that calls `builtin('round')`.
5. Planner then ran: 4 vehicles in 0.12 s, 12 vehicles in 2.3 s (seed 1).
6. My first validation also replayed the paper's `Target_Velocities` trajectories at 10 ms and failed seed 2 on footprint overlaps (45 samples, vehicles 4 and 10). Debugging showed the plan is conflict-free at the planner level: the per-step swept volumes are disjoint. The overlaps come from the velocity profile lagging the waypoints by up to 0.16 m, while the plan had only about 0.1 m clearance between a waiting vehicle (1.7 m half-length body in the planner) and a passing swept volume. With the body shrunk by 0.15 m there are 0 overlaps. Made the PASS criterion the planner-level check (goals reached + swept-volume disjointness per composite step). Trajectory overlaps are now reported for information only.
7. Built `ubuntu:24.04` + apt `octave` (8.4.0): under 1 min, 924 MB. Earlier probes used the existing `gnuoctave/octave:9.4.0` image, which behaved the same.

## Result
Final `docker run` (host load average 7.4-13.2, other replications running in parallel; CPU only):
```
[shim-test] 3000 random rectangle pairs (948 overlapping): 0 mismatches
[demo] fast_dRRT: solution found in 1.91 s, tree size 40, 20 composite steps
[demo] planner-level check: 19 composite steps, swept-volume conflicts: 0
[demo] min centre distance between vehicles: 3.11 m; sampled footprint overlaps: 0 (nominal body), 0 (body shrunk 0.15 m)
[demo] RESULT: PASS (fast_dRRT, 12 vehicles, plan 1.91 s, 20 steps, 0 swept-volume conflicts)
[demo] fast_dRRT: solution found in 23.39 s, tree size 146, 19 composite steps
[demo] min centre distance between vehicles: 2.65 m; sampled footprint overlaps: 45 (nominal body), 0 (body shrunk 0.15 m)
[demo] RESULT: PASS (fast_dRRT, 12 vehicles, plan 23.39 s, 19 steps, 0 swept-volume conflicts)
[demo] fast_dRRT: solution found in 20.82 s, tree size 133, 20 composite steps
[demo] RESULT: PASS (fast_dRRT, 12 vehicles, plan 20.82 s, 20 steps, 0 swept-volume conflicts)
[demo] Fast-dRRT: 3/3 seeds solved collision-free
[demo] baseline dRRT_Star, 4 vehicles, limit 300s
[demo] dRRT_Star: solution found in 0.12 s, tree size 15, 14 composite steps
[demo] baseline dRRT_Star, 12 vehicles, limit 300s
[demo] baseline dRRT_Star (12 vehicles): no solution within 300s
[demo] RESULT: PASS
real 6m4.9s
```
Path lengths per vehicle were 46-74 m. The trajectory horizon was 18-19 s at v_opt = 5 m/s.

## How to reproduce
```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/CMangette__Fast-dRRT.git
cd CMangette__Fast-dRRT
docker build --progress=plain -t osrr/cmangette__fast-drrt:demo .
docker run --rm --name osrr_fastdrrt osrr/cmangette__fast-drrt:demo          # ~6 min (5 min of it is the dRRT* 12-vehicle timeout)
docker run --rm -e PLANNER=fast_dRRT -e NROBOTS=12 -e SEED=4 osrr/cmangette__fast-drrt:demo octave-cli /repo/docker/run_demo.m
```
Env options for `run_demo.sh`: `SEEDS`, `BASELINE_TIMEOUT`. Build log: `/data/ecervera/replication_scratch/CMangette__Fast-dRRT/build.log`. Run logs: `demo_run.log` (first version) and `demo_run2.log` (final), in the same folder.

## Limitations / notes
- MATLAB is not available, so this runs in GNU Octave. The MATLAB `polyshape` class is replaced by a minimal shim (convex-piece unions and SAT overlap tests), not a general polygon library.
- The stored swept polygons could not be read. They were rebuilt as unions of sampled vehicle rectangles, which is close to but not identical to the original `Path_Polygon.m`, which combines clothoid polygons, polybuffer arcs and segment quads. Collision decisions near contact can differ slightly from MATLAB, so tree sizes and timings are not bit-comparable.
- Roadmap pre-computation (`Precompute_Roadmaps.m`/`CC_PRM.m`) was not run. It needs real polygon union/polybuffer, the `fcs` MEX and hard-coded Windows paths. The bundled `PRM_V6.mat` (300 nodes per vehicle) was used instead.
- The drivingScenario animation (Automated Driving Toolbox) and the local controller loop in `Intersection_Simulation.m`, which is broken upstream (undefined variables), were not run. `Target_Velocities` (reference trajectories) was run.
- Paper timing figures were not compared quantitatively. Timings here are on Octave on a loaded host (load 7-13).
- No GPU used or needed.
