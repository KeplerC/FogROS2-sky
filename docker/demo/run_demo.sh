#!/usr/bin/env bash
#### Offline, CPU-only demo of FogROS2-Sky / FogROS2-Config. Nothing is launched in any cloud
#### and no cloud credentials are read or needed. Runs inside the demo image through the
#### upstream entrypoint (/ros_entrypoint.sh sources ROS 2 Humble + the fog_ws workspace).
####  1. optimizer : fogros2/scripts/test_optimization.py (SkyOptimization) on the bundled
####                 benchmark.yaml candidate list with injected benchmark measurements instead
####                 of `sky bench`, cross-checked against an exhaustive integer search.
####  2. sky_yaml  : fogros2.sky_yaml_builder renders the SkyPilot task YAML used by
####                 SkyLaunchDescription (container mode, benchmark resources); parsed back.
####  3. talker    : fogros2_examples talker.local.launch.py (talker + listener, local only).
####  4. latency   : `ros2 run fogros2 latency` (the benchmark latency analyzer) measures a
####                 local closed-loop request/response pair with a known service delay; its
####                 summary.json time_per_step must match the delay.
#### Environment: DEMO_STEPS [20] DEMO_SERVICE_DELAY [0.2] DEMO_OUT_DIR [mktemp -d]
####              DEMO_BENCH_CSV (optional benchmark table for the optimizer, see demo_optimizer.py)
set -u
DEMO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="${DEMO_OUT_DIR:-$(mktemp -d -t fogros2_sky_demo.XXXXXX)}"
mkdir -p "${OUT}"
export DEMO_OUT_DIR="${OUT}"
export DEMO_SERVICE_DELAY="${DEMO_SERVICE_DELAY:-0.2}"
declare -A RES

echo "[demo] output dir: ${OUT}  ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}  RMW=${RMW_IMPLEMENTATION:-default}"

echo; echo "[demo] ===== 1/4 configuration optimizer (offline) ====="
if python3 "${DEMO_DIR}/demo_optimizer.py" 2>&1 | tee "${OUT}/optimizer.log" | grep -v "UserWarning\|warnings.warn"; then :; fi
grep -q "RESULT: PASS" "${OUT}/optimizer.log" && RES[optimizer]=PASS || RES[optimizer]=FAIL

echo; echo "[demo] ===== 2/4 SkyPilot task YAML generation (not submitted) ====="
python3 - "${OUT}/sky_task.yaml" <<'EOF' 2>&1 | grep -v "UserWarning\|warnings.warn" | tee "${OUT}/sky_yaml.log"
import sys
import yaml
from fogros2.sky_launch_description import benchmark_resource_str
from fogros2.sky_yaml_builder import get_sky_config_yaml
cfg = get_sky_config_yaml(
    workdir="~/sky_ws/",
    docker_cmd=["sudo docker run -d --net=host --rm keplerc/gqcnn_ros:skybench ros2 launch gqcnn_ros client.launch.py",
                "sudo docker run --net=host --rm keplerc/gqcnn_ros:skybench ros2 launch gqcnn_ros planner.launch.py"],
    benchmark_resource_str=benchmark_resource_str)
with open(sys.argv[1], "w") as f:
    f.write(cfg)
task = yaml.safe_load(cfg)
print(cfg)
ok = (task["name"] == "fogros2-sky-cluster" and task["resources"]["cloud"] == "aws"
      and task["resources"]["candidates"] == [{"cpus": 8}] and task["run"].count("docker run") == 2)
print("[sky_yaml] parsed keys: %s -> %s" % (sorted(task), "OK" if ok else "BAD"))
EOF
grep -q "\-> OK" "${OUT}/sky_yaml.log" && RES[sky_yaml]=PASS || RES[sky_yaml]=FAIL

echo; echo "[demo] ===== 3/4 local talker/listener (fogros2_examples) ====="
timeout -s INT 8 ros2 launch fogros2_examples talker.local.launch.py > "${OUT}/talker.log" 2>&1
HEARD=$(grep -c "I heard" "${OUT}/talker.log")
grep -E "Publishing|I heard" "${OUT}/talker.log" | head -4
echo "[talker] listener received ${HEARD} messages"
[ "${HEARD}" -ge 3 ] && RES[talker]=PASS || RES[talker]=FAIL

echo; echo "[demo] ===== 4/4 latency analyzer (ros2 run fogros2 latency) ====="
rm -rf ~/sky_benchmark_dir
ros2 run fogros2 latency > "${OUT}/latency_node.log" 2>&1 &
LAT_PID=$!
python3 "${DEMO_DIR}/demo_latency.py" 2>&1 | tee "${OUT}/latency_client.log"
sleep 1
# Background jobs of a non-interactive shell ignore SIGINT, so signal the analyzer's Python
# process itself; its atexit handler writes the final summary.json.
pkill -INT -f "lib/fogros2/latency" 2>/dev/null
for _ in $(seq 1 20); do kill -0 "${LAT_PID}" 2>/dev/null || break; sleep 0.5; done
kill -9 "${LAT_PID}" 2>/dev/null
wait "${LAT_PID}" 2>/dev/null
SUMMARY=$(find ~/sky_benchmark_dir -name summary.json 2>/dev/null | head -1)
grep -E "Latency analyzer started|response" "${OUT}/latency_node.log" | head -3
if [ -n "${SUMMARY}" ]; then
  cp "${SUMMARY}" "${OUT}/summary.json"
  python3 - "${SUMMARY}" "${DEMO_SERVICE_DELAY}" <<'EOF' | tee "${OUT}/latency_check.log"
import json
import sys
s = json.load(open(sys.argv[1]))
delay = float(sys.argv[2])
print("[latency] summary.json: " + json.dumps(s))
tps = s.get("time_per_step")
ok = tps is not None and s["num_steps"] >= 10 and delay <= tps <= delay + 0.15
print("[latency] analyzer time_per_step=%s s, emulated service delay=%.3f s, steps=%s -> %s"
      % (tps, delay, s.get("num_steps"), "OK" if ok else "BAD"))
EOF
fi
grep -q "\-> OK" "${OUT}/latency_check.log" 2>/dev/null && RES[latency]=PASS || RES[latency]=FAIL

echo; echo "[demo] summary:"
ALL=PASS
for k in optimizer sky_yaml talker latency; do
  echo "[demo]   ${k}: ${RES[$k]}"
  [ "${RES[$k]}" = PASS ] || ALL=FAIL
done
echo "[demo] cloud parts (sky launch / sky bench on AWS/GCP/Azure, SGC routing, Dex-Net/ORB-SLAM/MPT containers): NOT RUN (offline replication)"
echo "[demo] RESULT: ${ALL}"
[ "${ALL}" = PASS ]
