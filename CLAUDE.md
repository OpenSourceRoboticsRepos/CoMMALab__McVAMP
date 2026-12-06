# CLAUDE.md

## What this is

McVAMP: code for "Vectorizing Projection in Manifold-Constrained Motion Planning for Real-Time Whole-Body
Control" (IROS 2026, Iyer, Chang, Liu, Gu, Kingston). A CPU SIMD (AVX2/NEON) manifold-constrained
RRT-Connect built on VAMP: the constrained extend step projects several perturbed candidates at once (one per
SIMD lane) and recursively interpolates/projects edges, with InnerLM / OuterLM / GradDesc projection solvers
and cyclic projection for constraint stacks (TSR, relative bimanual pose, center of mass in a support polygon,
closed-loop linkage).

## Layout

- `vamp/` - submodule (CoMMALab/vamp, branch `stack-4-mcvamp`, pinned 6b454dc): header-only planner,
  constraint code (`src/impl/vamp/planning/constraint/...`), generated robot headers
  (`src/impl/vamp/robots/*.hh`: panda, bimanual_panda, digit, g1_unitree, bimanual_iiwa, ...), Python bindings.
- `cricket/` - submodule (CoMMALab/cricket, `stack-3-mcvamp`): URDF -> robot-header code generator. Not needed
  to build the experiments (the generated headers are already in vamp).
- `experiments/` - CMake project with the C++ examples (`cpp/`), Python scripts (`python/`) and assets (maze,
  shelves, benchmark problem JSONs). `cpp/common.hh` is the study harness (grid over planner/projection
  settings), `cpp/benchmark_suite.hh` the problem-set benchmark harness, `cpp/ompl_*` the OMPL baselines.

Submodule URLs are SSH (`git@github.com:`); use the https URL to clone without keys.

## Build (native)

```bash
git clone https://github.com/CoMMALab/vamp.git vamp && git -C vamp checkout 6b454dc
cmake -S experiments -B build/experiments -G Ninja [-DEXPERIMENTS_BUILD_OMPL=ON -Dompl_DIR=...]
cmake --build build/experiments -j3 --target benchmark_maze
```

vamp builds with `-march=native -mavx2` unless `-DVAMP_ARCH=...` is passed. Robot headers are huge: each
translation unit takes minutes and GBs of RAM. CPM downloads Eigen (if absent), pdqsort, SIMDxorshift; nlohmann_json
is fetched if not installed.

## Run

Studies (`crrtc_spheres`, `crrtc_maze`, `bimanual_panda_planning`, `digit_transport`, `iiwa_bimanual_planning`,
`g1_*`) run a full ablation grid by default; `--quick` runs one configuration, `--trials=N` repeats it.
Benchmarks: `benchmark_maze` (100 maze problems, pen attached, = paper Table I), `benchmark_line_plane
--problems=line|plane` (paper Fig. 5, position-only bounds). OMPL baselines: `ompl_constrained_statespace
--scene=maze|cage` (OMPL ProjectedStateSpace + RRTConnect with McVAMP's compiled projection = "OMPL (comp.)"),
`ompl_pinocchio` (constraint via pinocchio, = "OMPL"), `ompl_constrained_projected`, `ompl_unconstrained`.

## Docker

- `Dockerfile` (repo root): Ubuntu 24.04, pinocchio 3.4.0 from source with the same -march as vamp (prebuilt robotpkg pinocchio segfaults when linked into AVX2 code), OMPL 1.7.0 from source (its
  `Constraint::project(State*)` is already virtual, so the "vamp OMPL fork" is not needed), vamp cloned at the
  pinned commit, experiments built with `VAMP_ARCH="-march=x86-64-v3 -mavx2"` (12 targets, no g1).
- `docker/run_demo.sh` (default CMD): maze benchmark, line/plane benchmarks (subset, `FULL=1` for all), McVAMP vs
  OMPL on the shared maze and sphere-cage problems, bimanual iiwa and Digit quick runs; prints
  `[demo] RESULT: PASS|FAIL`.

```bash
docker build --progress=plain -t osrr/commalab__mcvamp:demo .
docker run --rm --name osrr_mcvamp osrr/commalab__mcvamp:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/commalab__mcvamp:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/commalab__mcvamp:demo osrr/commalab__mcvamp:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
