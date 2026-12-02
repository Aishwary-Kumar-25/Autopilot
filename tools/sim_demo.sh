#!/usr/bin/env bash
# One-command demo of the simulator, for teammates.
#
#   tools/sim_demo.sh            build, run the tests and the scenario suite, then
#                                fly the slow-GPS-spoof scenario live in RViz
#   tools/sim_demo.sh --no-gui   same, but no RViz (also works without ROS 2)
#   tools/sim_demo.sh --data     also write 2 randomized runs of each scenario to ~/autopilot_datasets
#
# Run it from anywhere inside the repo. Needs cmake, a C++17 compiler and python3
# with pyyaml. The live part needs ROS 2 Jazzy and the autopilot_sim package built
# in a colcon workspace (see docs/TEAM_QUICKSTART.md).
set -euo pipefail

GUI=1
DATA=0
for a in "$@"; do
    case "$a" in
        --no-gui) GUI=0 ;;
        --data) DATA=1 ;;
        -h|--help) sed -n 2,12p "$0"; exit 0 ;;
        *) echo "unknown option $a"; exit 2 ;;
    esac
done

ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT"
step() { printf '\n\033[1m== %s\033[0m\n' "$*"; }

step "1/4 Build the firmware and the SITL"
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release >/dev/null
cmake --build build -j"$(nproc 2>/dev/null || echo 4)" 2>&1 | tail -1
export AUTOPILOT_SITL="$ROOT/build/autopilot_sitl"

step "2/4 Unit and SITL tests (C++)"
(cd build && ctest 2>&1 | grep -E "tests passed|Failed|\*\*\*")

step "3/4 Scenario suite: every scenario once, nominal values"
python3 -c "import yaml" 2>/dev/null || { echo "missing pyyaml: pip install pyyaml (or sudo apt install python3-yaml)"; exit 1; }
cd "$ROOT/ros2/autopilot_sim"
python3 -m autopilot_sim.run_scenarios --jobs 4 || true
echo
echo "Randomized: the slow-spoof and gust scenarios, 8 runs each (wind, timing, noise vary)"
python3 -m autopilot_sim.run_scenarios quad_gps_drag quad_wind_gust --runs 8 --jobs 4 | tail -1
if [ "$DATA" = 1 ]; then
    echo "Datasets: 2 randomized runs of each scenario into ~/autopilot_datasets (CSV + JSON per run)"
    python3 -m autopilot_sim.run_scenarios --runs 2 --jobs 4 --out "$HOME/autopilot_datasets" | tail -1
fi

step "4/4 Live: slow GPS spoofing, with ROS 2"
if [ "$GUI" = 0 ]; then
    echo "skipped (--no-gui)"
    exit 0
fi
if ! command -v ros2 >/dev/null || ! ros2 pkg prefix autopilot_sim >/dev/null 2>&1; then
    echo "ROS 2 or the autopilot_sim package isn't set up in this shell; see docs/TEAM_QUICKSTART.md."
    echo "Everything above ran without it."
    exit 0
fi
cat <<'EOF'
In RViz: the solid quad is the truth, the second frame (base_link_est) is what the
firmware believes. At about t = 12 s a spoofer starts dragging the GPS away. Watch
the estimate tilt, then snap back once the drag model catches it (~4 s later).
In another terminal:   ros2 topic echo /diagnostics   (look for autopilot/estimator)
The PASS/FAIL checks print at the end. Ctrl+C to stop early.
EOF
exec ros2 launch autopilot_sim sim.launch.py scenario:=quad_gps_drag gcs:=off
