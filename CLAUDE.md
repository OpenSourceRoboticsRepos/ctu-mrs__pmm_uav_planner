# CLAUDE.md

## What this is

`pmm_uav_planner` (CTU MRS) is the code of Teissing et al., "Real-Time Planning of Minimum-Time
Trajectories for Agile UAV Flight", IEEE RA-L 9(11), 2024 (DOI 10.1109/LRA.2024.3471388).
It plans minimum-time multi-waypoint trajectories for a point-mass model (PMM) of a quadrotor:

- per-axis bang-bang (PMM) segments between consecutive waypoints, synchronized across axes;
- **Limited Thrust Decomposition (LTD)**: splits the collective-thrust norm limit (incl. gravity
  and optional linear body-frame drag) into per-axis acceleration limits iteratively;
- **gradient-descent velocity optimization** of the unknown waypoint velocities (two runs:
  first with equal per-axis limits, then with LTD).

Pure C++17 library + example (Eigen, yaml-cpp); Python/matplotlib scripts only for plotting.
No ROS, no GPU, no learning.

## Build

```
make                         # upstream Makefile (uses ccache, -O3 -march=native), produces ./main
mkdir build && cd build && cmake .. && make   # CMake alternative: build/main, build/libPMM_UAV_Planner.a
```
Dependencies: `libeigen3-dev libyaml-cpp-dev` (+ `numpy matplotlib>=3.5` for plots).

## Run

```
./main config/planner/planner_config.yaml config/waypoints/race.yaml
python3 scripts/plot_trajectory.py scripts/trajectory_data/sampled_trajectory.csv
python3 scripts/plot_profiles.py  scripts/trajectory_data/sampled_trajectory.csv
```
Paths given to `main` are relative to `ROOT_DIR` (compile-time define = repo root). The sampled
trajectory (`t,p,v,a`, 1 ms) is written to `scripts/trajectory_data/` relative to the CWD.

## Architecture

- `include/pmm_trajectory.hpp`, `src/pmm_trajectory.cpp` - single-axis minimum-time PMM trajectory.
- `src/pmm_trajectory3d.cpp` - 3D trajectory, axis synchronization, LTD, drag.
- `src/pmm_mg_trajectory3d.cpp` - multi-waypoint (multi-goal) trajectory, gradient-descent velocity
  optimization (`optimize_velocities_at_positions`), `checkTrajectory`, sampling/export. The
  "all-in-one" constructor runs: equal per-axis limits + GD run 1 -> LTD recompute -> GD run 2.
- `src/common.cpp` - globals `G`, `GVEC`, `D_coeffs` (drag), YAML helpers.
- `config/planner/planner_config.yaml` - UAV limits (a_max 34.32 m/s^2 = 3.5 g), LTD and GD params.
- `config/waypoints/*.yaml` - the 5 maps of the paper (race, eight, cuboid, slalom, hypotrochoid).

## Docker (replication)

Files added for the replication (untracked): `Dockerfile`, `.dockerignore`, `docker/`.

- `Dockerfile` (ubuntu:20.04): builds HEAD with CMake, plus `docker/bench.cpp` -> `build/bench`; also
  clones and builds the paper-era commit `3b247c8` (2024-09-30) into `/pmm_paper` for comparison.
- `docker/run_demo.sh` (default CMD): upstream race example, upstream plots to PNG
  (`docker/plot_headless.py`), benchmark of 5 maps x {PMMequal, LTD} x {g=0, g} + LTD w/ drag for
  both builds with an independent check (`docker/check_traj.py`: waypoints hit, |a-g| <= a_max,
  |v| <= v_max), comparison with paper Tables I/II (`docker/compare_paper.py`). Ends with
  `[demo] RESULT: PASS|FAIL`.
- `docker/Dockerfile.cpc` + `docker/cpc/run_cpc.py`: CPC baseline (uzh-rpg/rpg_time_optimal, CasADi/IPOPT)
  on the same maps; quadrotor inertia/body-rate limits not given in the paper (rpg defaults used).

```
docker build --progress=plain -t osrr/ctu-mrs__pmm_uav_planner:demo .
docker run --rm --name osrr_pmm -v $PWD/out:/out osrr/ctu-mrs__pmm_uav_planner:demo
docker build --progress=plain -f docker/Dockerfile.cpc -t osrr/ctu-mrs__pmm_uav_planner:cpc .
docker run --rm --name osrr_pmm_cpc -v $PWD/out:/out osrr/ctu-mrs__pmm_uav_planner:cpc cuboid
```
`bench` usage: `bench <planner.yaml> <waypoints.yaml> equal|ltd|ltd_drag g0|g <out.csv|->`.
Note `-march=native`: the image is tuned to the CPU of the build host.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/ctu-mrs__pmm_uav_planner:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/ctu-mrs__pmm_uav_planner:demo osrr/ctu-mrs__pmm_uav_planner:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
