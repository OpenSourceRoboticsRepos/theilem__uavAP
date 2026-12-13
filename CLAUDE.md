# CLAUDE.md

This file gives guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

uavAP is a modular C++17 autopilot framework for fixed-wing UAVs (University of Illinois),
cited by its README as Theile et al., "uavAP: A Modular Autopilot Framework for UAVs",
AIAA AVIATION 2020. It contains the planning and control stack (MissionPlanner ->
GlobalPlanner -> LocalPlanner -> Controller), flight analysis, communication/IPC tools and
a geofencing module. The geofencing module's constant-roll-rate trajectory estimation
(`ConstRollRateModel`, closed form with the incomplete beta function evaluated with Arb) is
the method of the IROS 2019 paper by the same authors ("Trajectory Estimation for
Geo-Fencing Applications on Small-Size Fixed-Wing UAVs").

## Build

Dependencies: cmake >= 3.13, g++ (C++17), Eigen3, Boost.System, nlohmann-json; Arb/FLINT
only for the geofencing module. The framework core lives in the `extern/cpsCore` submodule
(with its own Catch2, cpp_redis and tacopie submodules).

```bash
git submodule update --init --recursive    # or docker/fetch_submodules.sh .
cmake -S . -B bld -DCMAKE_BUILD_TYPE=Release   # -DGS=1 ground station (Qt), -DXPLANE=1 X-Plane plugin
cmake --build bld -j
cmake --build bld --target tests              # Catch2 test binary bld/tests/tests
```

## Run

- Unit tests: `cd bld/tests && ./tests` (configs are read relative to the working directory).
- Full autopilot: needs X-Plane 11 + the uavEE plugin and uavGS (see README); not headless.
- Geofencing check: `docker/geofencing/build.sh . bld && bld/geofencing/geofencing_demo`.

## Architecture

- `include/uavAP`, `src/`: `Core` (frames, sensor data), `FlightControl` (PID cascades,
  local planners), `MissionControl` (mission/global planners, `Polygon`/`Edge`,
  `Geofencing`), `FlightAnalysis`, `Communication`, `API` (autopilot API, `ap_ext`),
  `Simulation`, `Tools`, `Watchdog`.
- `config/`: JSON configurations for the aircraft (cessna_xplane, avistar, pulsar, ...).
- `src/MissionControl/Geofencing`: `ConstRollRateModel` (roll ramps at a constant rate to
  `roll_max`, then a circular orbit; optional wind drift), `DirectRollModel`, `Geofencing`
  (evaluates "critical points" of the predicted left/right evasive turns against the fence
  edges and overrides the roll command). This module is commented out of the CMake build
  (`uavap_mission_control_geo`) and still uses 2019 include paths;
  `tests/Geofencing/GeneralTests.cpp` (Boost.Test) is also not built.
- `cpsCore` now defines `FloatingType` as `float` (it was `double` when the geofencing code
  was written).

## Docker (replication)

- `Dockerfile` (Ubuntu 22.04): fetches the submodules if missing (`docker/fetch_submodules.sh`,
  GitHub source archives at the pinned commits), builds uavAP and the `tests` target, then
  builds `docker/geofencing/geofencing_demo` with `docker/geofencing/build.sh`
  (include-path shims in `docker/geofencing/compat/`, a copy of `ConstRollRateModel.h` with the
  private section opened, and a float/`std::complex<double>` fix in a copy of
  `ConstRollRateModel.cpp`; upstream files are not changed).
- `docker/run_demo.sh` (default command, runs as non-root `uav`): unit tests, then the
  geofencing check, ending with `[demo] RESULT: PASS|FAIL`.

```bash
docker build -t uavap .
docker run --rm uavap
```

- The geofencing check compares the closed-form roll-in and orbit with an RK4 integration
  of the coordinated-turn kinematics, ports the upstream GeneralTests checks, and compares the
  fence distance at the model's critical points with the minimum of the dense trajectory.
  A constant-wind run is printed for information only: `calculateYaw(course)` takes one
  branch of `acos()`, so with wind the heading is wrong for one of the two edge-parallel
  courses (and with float `tan(pi/2)` is negative, which flips the branch for north/south
  edges); the critical-point distance is then up to ~5 m optimistic in the demo scenarios.
