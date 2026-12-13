---
venue: ICRA
year: 2024
repo: KeplerC__FogROS2-sky
url: https://github.com/KeplerC/FogROS2-sky
commit: 9fe4115
paper: "FogROS2-Config: A Toolkit for Choosing Server Configurations for Cloud Robotics"
languages: Python
ros: ROS 2 Humble
upstream_docker: Dockerfile works
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.sh, docker/demo/demo_optimizer.py, docker/demo/demo_latency.py
base_image: osrr/keplerc__fogros2-sky:upstream (upstream Dockerfile, ubuntu:jammy + ROS 2 Humble)
gpu_required: "no"
data: synthetic
demo: "Offline only: upstream SkyOptimization config optimizer on bundled benchmark.yaml with injected synthetic benchmark numbers (checked vs exhaustive search), SkyPilot task YAML rendering, local talker/listener, latency analyzer node on a local emulated grasp planner"
run_command: docker build -t osrr/keplerc__fogros2-sky:upstream . && docker build -f docker/Dockerfile.demo -t osrr/keplerc__fogros2-sky:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=54 osrr/keplerc__fogros2-sky:demo
result: partial
result_detail: "4/4 offline checks PASS: optimizer picks the same vCPU counts as exhaustive search in 3 feasible cases (2/64, 13/64, 2/5) and reports the infeasible case; latency analyzer time_per_step 0.206 s for 0.2 s emulated delay (0.503 s for 0.5 s); cloud benchmarking/launch not run (no credentials, by rule)"
fixes: upstream pip skypilot pulls NumPy 2.2 which breaks Ubuntu SciPy 1.8 -> pip scipy 1.15.3 in demo layer; cloud steps of SkyOptimization (sky bench) replaced by injected measurements in a subclass; SIGINT sent to analyzer Python process (background ros2 run ignores SIGINT)
image_size: 4.55 GB
build_minutes: 2
work_minutes: 40
date: "2026-12-13"
---

## Summary

FogROS2-Sky (FogROS2-Config) offloads ROS 2 nodes to AWS/GCP/Azure through SkyPilot, benchmarks
an application on several vCPU candidates (`sky bench`) and fits time/cost models to choose a
server configuration meeting latency and cost constraints. By the run rules, nothing touching a
cloud provider was run (no credentials, no `sky launch`/`sky bench`). The upstream Dockerfile
builds as is. A demo layer runs the offline parts: the upstream optimizer
(`fogros2/scripts/test_optimization.py`, `SkyOptimization`) with only its two cloud methods
replaced by injected synthetic benchmark numbers, the SkyPilot task-YAML builder, the local
talker/listener example and the `latency` analyzer node against a local emulated grasp
planner. All 4 checks pass. This is `partial`: the paper's core loop (benchmarking real
applications such as Dex-Net, ORB-SLAM and MPT on cloud servers, then the evaluation of the
Pareto frontier and cost) was not run, and no paper number was reproduced.

## Repository

- Python, two ament_python packages: `fogros2` (cloud launch, Sky integration, latency analyzer,
  optimizer script) and `fogros2_examples` (talker/listener, sky launch files).
- Upstream `Dockerfile` (Ubuntu 22.04, ROS 2 Humble desktop, CycloneDDS, WireGuard,
  `pip install -U skypilot boto3 ...`, colcon build) and `Dockerfile.dev` (+ AWS CLI).
- The optimizer script (`fogros2/scripts/test_optimization.py`) shells out to
  `sky bench launch/show/down`, so it needs AWS credentials and starts billable clusters.
- The sky launch examples also need the external `sgc_launch` package (KeplerC/fogros2-sgc)
  and Docker images (`keplerc/gqcnn_ros`, `keplerc/fogros-sky-latency`) pulled on the cloud VM.
- No dataset, no neural-network training in this repo (Dex-Net etc. run as prebuilt containers
  on the cloud).

## Steps

1. Read README, scripts/README, `test_optimization.py`, `latency_analyzer.py`,
   `sky_launch_description.py`, `sky_yaml_builder.py`.
2. Built the upstream `Dockerfile` unchanged as `osrr/keplerc__fogros2-sky:upstream`
   (~1 min, apt layers cached; colcon: 2 packages finished). Image works: `import fogros2`,
   SkyPilot 0.14.3, both packages listed. But `import scipy` warns
   `A NumPy version >=1.17.3 and <1.25.0 is required for this version of SciPy (detected
   version 2.2.6)`: SkyPilot's latest release pulls NumPy 2.2 over the Ubuntu SciPy 1.8.
3. Wrote `docker/Dockerfile.demo` on top: `pip install scipy==1.15.3` (NumPy-2 wheels),
   copies `docker/demo/`, non-root user `demo`, CMD `run_demo.sh`.
4. `demo_optimizer.py`: loads the upstream script with `runpy.run_path`, subclasses
   `SkyOptimization` and overrides only `createBenchmarks` (writes YAML copies for sky) and
   `runSkyBenchmarks` (sky bench launch/show/down) to inject (cpus, s/step, $/h, steps,
   duration). Synthetic profile: s/step = 0.35 + 6/cpus (+-2 % noise, seed 0),
   0.048 $/vCPU-hour, 180 s setup. Everything else is upstream code: candidate parsing of the
   bundled `benchmark.yaml`, model selection by R^2, setup-time estimate, SLSQP problems,
   integer rounding, reporting. Results are checked against an exhaustive search over
   integer vCPU counts 1..max on the fitted models.
   - First try used max_time=450 s as the time-bound case: infeasible (fastest is 633 s), and
     the upstream code raised `IndexError: list index out of range` in
     `hardwareIntegerResults` (SLSQP reported success but no floor/ceil candidate satisfies
     the constraints). Changed the case to 1000 s. A clearly infeasible case (300 s, $0.05)
     goes through the upstream "Optimization Failed" path instead.
   - Found that `findCpuValues` also parses commented lines, so the bundled `benchmark.yaml`
     (`- {cpus: 8}` plus `# - {cpus: 4..64}`) gives min/mid/max = 4/16/64.
5. `run_demo.sh` step 4 runs `ros2 run fogros2 latency` with `demo_latency.py` (closed-loop
   client publishing `sensor_msgs/Image` on `/gqcnn/image_compressed`, planner answering with
   `PoseStamped` on `/gqcnn/grasp_pose` after a fixed delay). First run: the `kill -INT` to the
   background `ros2 run` was ignored (async jobs of a non-interactive bash ignore SIGINT) and
   it was killed with -9; summary.json was still there from the periodic writer. Fixed by
   sending SIGINT to the Python process (`pkill -INT -f lib/fogros2/latency`); its atexit
   handler writes the final summary.
6. All runs with `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=54`; builds are
   pure Python (colcon builds 2 ament_python packages; no parallel compile jobs, so the
   3-job limit was never exceeded). The demo takes ~20 s.

## Result

```
=== case: steps=1000 max_cost=$2.00 max_time=4000 s ===
Time Model Type: ModelType.HYPERBOLIC   (R^2 0.99988, coefficients [0.361, 5.825])
Cost Model Type: ModelType.LINEAR       (R^2 1.0)
Average setup time: 180.31
Program yielded 2 successful optimization(s) and 0 failed optimization(s).
[demo] optimizer (in constraints): {'COST': 2, 'TIME': 64} | exhaustive search: cost-optimal=2, time-optimal=64
=== case: steps=1000 max_cost=$2.00 max_time=1000 s ===
[demo] optimizer (in constraints): {'COST': 13, 'TIME': 64} | exhaustive search: cost-optimal=13, time-optimal=64
=== case: steps=1000 max_cost=$0.12 max_time=4000 s ===
[demo] optimizer (in constraints): {'COST': 2, 'TIME': 5} | exhaustive search: cost-optimal=2, time-optimal=5
=== case: steps=1000 max_cost=$0.05 max_time=300 s ===
COST Optimization Failed
TIME Optimization Failed
[demo] optimizer (in constraints): {} | exhaustive search: cost-optimal=None, time-optimal=None
[sky_yaml] parsed keys: ['name', 'num_nodes', 'resources', 'run', 'setup', 'workdir'] -> OK
[talker] listener received 7 messages
[client] {"steps": 20, "answered": 20, "lost": 0, "service_delay": 0.2, "mean_latency": 0.2041}
[latency] analyzer time_per_step=0.2061305046081543 s, emulated service delay=0.200 s, steps=20 -> OK
[demo]   optimizer: PASS
[demo]   sky_yaml: PASS
[demo]   talker: PASS
[demo]   latency: PASS
[demo] cloud parts (sky launch / sky bench on AWS/GCP/Azure, SGC routing, Dex-Net/ORB-SLAM/MPT containers): NOT RUN (offline replication)
[demo] RESULT: PASS
```

With `-e DEMO_SERVICE_DELAY=0.5`: `time_per_step=0.5026 s ... -> OK`, `RESULT: PASS`.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/KeplerC__FogROS2-sky.git
cd KeplerC__FogROS2-sky
docker build -t osrr/keplerc__fogros2-sky:upstream .
docker build -f docker/Dockerfile.demo -t osrr/keplerc__fogros2-sky:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=54 osrr/keplerc__fogros2-sky:demo
# optional: feed your own benchmark table to the optimizer
#   (columns cpus,sec_per_step,usd_per_hour,num_steps,duration_s; rows for the min/mid/max candidates)
docker run --rm -v <data>:/data -e DEMO_BENCH_CSV=/data/bench.csv osrr/keplerc__fogros2-sky:demo
```

## Limitations / notes

- Not run (by rule, would need cloud credentials and cost money): `sky launch`/`sky bench` on
  AWS/GCP/Azure, `SkyLaunchDescription` launch mode, `talker.sky*.launch.py` (also need the
  external `sgc_launch` package), Dex-Net / ORB-SLAM / MPT benchmark containers, the paper's
  Pareto-frontier evaluation and cost numbers.
- Optimizer inputs are synthetic, not the paper's measurements; the check is that the upstream
  optimizer returns the true constrained optimum of its own fitted models.
- Upstream quirks: `IndexError` in `hardwareIntegerResults` when SLSQP reports success but no
  integer rounding is feasible; `findCpuValues` parses commented candidate lines; the latency
  analyzer exits with `ExternalShutdownException` traceback on SIGINT (summary still written).
- The upstream Dockerfile installs the latest SkyPilot unpinned (0.14.3 here), which brings
  NumPy 2.x and breaks the distro SciPy; the demo layer installs SciPy 1.15.3.
- CPU only; no GPU path needed.
