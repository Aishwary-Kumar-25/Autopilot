# Team quickstart: run the simulator yourself

There is no hardware, so everything is tested in simulation. This page gets you from
nothing to a flying, failing and recovering quad in about 30 minutes (most of it is
the ROS install). The details are in [ROS2_SIMULATOR.md](ROS2_SIMULATOR.md).

## What you get

- `autopilot_sitl`: the real firmware (estimator, controllers, mixer, failsafes) with
  simulated sensors and a simple physics model of a quad, hexa, rover, boat or ROV.
- 40 scenario files: GPS loss, two kinds of GPS spoofing, IMU/baro faults, gyro
  faults caught by the backup attitude estimator, compass interference (two
  compasses, in-flight recalibration), wind gusts, RC loss, motor failure,
  missions, predictive return home (battery, GPS fading), vision safe landing,
  gyro notch filters, adaptive tuning, a few that combine several of these,
  rover, boat, sub, vehicle switch. Each one
  says what happens and what must hold, and prints PASS/FAIL.
- A ROS 2 package that publishes everything as ROS topics, shows it in RViz,
  records rosbags and writes datasets.

## 1. Install (once)

**Windows:** use WSL 2 with Ubuntu 24.04. In PowerShell as administrator:
`wsl --install -d Ubuntu-24.04`, restart, open "Ubuntu 24.04" and create a user.
If you already have WSL, check with `wsl -l -v` that the distro is VERSION 2 and
`cat /etc/os-release` says 24.04 (ROS 2 Jazzy needs 24.04).

**Ubuntu 24.04 (WSL or native):** the build tools, ROS 2 Jazzy and colcon. Copy the
"Build tools and ROS 2 Jazzy" block from
[ROS2_SIMULATOR.md section 1](ROS2_SIMULATOR.md#1-setup-on-windows-wsl2). Then:

```bash
git clone -b darsh https://github.com/Aishwary-Kumar-25/Autopilot.git ~/Autopilot
mkdir -p ~/ros2_ws/src && ln -s ~/Autopilot/ros2/autopilot_sim ~/ros2_ws/src/
cd ~/ros2_ws && colcon build --symlink-install
echo 'source ~/ros2_ws/install/setup.bash' >> ~/.bashrc
echo 'export AUTOPILOT_SITL=$HOME/Autopilot/build/autopilot_sitl' >> ~/.bashrc
source ~/.bashrc
```

Keep the clone in the Linux home folder (`~`), not under `/mnt/c`: builds on the
Windows drive are very slow.

**No ROS?** (macOS, another Linux) Steps 2 and 3 work without it. You need cmake, a
C++17 compiler and `pip install pyyaml`.

## 2. The demo: one command

```bash
cd ~/Autopilot && tools/sim_demo.sh
```

It builds the firmware, runs the 29 C++ test programs, runs every scenario once,
runs 16 randomized ones, and then flies the slow-GPS-spoof scenario live in RViz.
Everything up to the RViz part takes about 40 s after the first build.

What you should see:

```
== 2/4 Unit and SITL tests (C++)
100% tests passed, 0 tests failed out of 29
== 3/4 Scenario suite: every scenario once, nominal values
PASS  boat_current                         1501 samples
...
40/40 passed in 28 s
Randomized: the slow-spoof and gust scenarios, 8 runs each (wind, timing, noise vary)
16/16 passed in 4.0 s
== 4/4 Live: slow GPS spoofing, with ROS 2
```

In RViz, `base_link` is where the quad really is and `base_link_est` is what the
firmware believes. At t = 12.5 s a spoofer starts dragging the GPS away. The
estimate leans by a few degrees, then about 4 s later the rotor-drag model catches
it and the estimate snaps back. Run `ros2 topic echo /diagnostics` in a second
terminal: the `autopilot/estimator` entry changes to "GPS ignored until landed".
The PASS/FAIL checks print when the scenario ends (45 s).

Options: `--no-gui` skips RViz, `--data` also writes 30 randomized flights to
`~/autopilot_datasets`.

## 3. Things to try

```bash
cd ~/Autopilot/ros2/autopilot_sim
python3 -m autopilot_sim.run_scenarios --list                    # all scenarios
python3 -m autopilot_sim.run_scenarios quad_motor_failure -v     # one, every check printed
python3 -m autopilot_sim.run_scenarios --runs 20 --jobs 4        # 300 randomized flights
python3 -m autopilot_sim.run_scenarios quad_wind_gust --runs 50 --out ~/data/gusts   # a dataset
```

Live, with ROS 2:

```bash
ros2 launch autopilot_sim sim.launch.py                          # a quad you control
ros2 service call /autopilot/arm std_srvs/srv/SetBool "{data: true}"
ros2 topic pub --once /autopilot/cmd std_msgs/msg/String "{data: 'sticks 0 0 0 0.8'}"   # climb
ros2 topic pub --once /autopilot/cmd std_msgs/msg/String "{data: 'wind 5 0 0'}"         # 5 m/s wind
ros2 topic pub --once /autopilot/cmd std_msgs/msg/String "{data: 'motor 2 0'}"          # kill a motor
ros2 launch autopilot_sim sim.launch.py vehicle:=rover          # or boat, sub
ros2 launch autopilot_sim sim.launch.py scenario:=quad_gps_loss record:=true   # + rosbag
```

QGroundControl on Windows connects by itself on UDP 14550 while a launch is running.

## 4. Test your own feature

1. Copy a scenario in `ros2/autopilot_sim/scenarios/`, for example
   `quad_gps_drag.yaml`. Events are bridge commands at a time (`fault imu0 stuck`,
   `gps_drag 0.8 0 10`, `wind 3 0 0`, ...); checks say what must hold. The command
   and check lists are in [ROS2_SIMULATOR.md](ROS2_SIMULATOR.md) sections 2 and 4.
2. Put `vars:` ranges on anything random (fault time, wind, gains) and run it with
   `--runs 30`. A feature that passes once but fails 3 of 30 randomized runs has a
   real edge case: open the run's CSV and look.
3. If you fixed a bug the simulator found, add a C++ regression test under `tests/`
   (see `tests/test_gps_consistency.cpp`) so `ctest` keeps it fixed.

## When something goes wrong

| Problem | Fix |
|---|---|
| `autopilot_sitl not found` | `export AUTOPILOT_SITL=~/Autopilot/build/autopilot_sitl`, or build first |
| `No module named yaml` | `pip install pyyaml` or `sudo apt install python3-yaml` |
| `Package 'autopilot_sim' not found` | `source ~/ros2_ws/install/setup.bash` (or rebuild with colcon) |
| RViz window doesn't open in WSL | Windows 11 is needed for GUI apps; update WSL with `wsl --update` |
| Scenarios fail after you changed the firmware | that's the point: run the one that fails with `-v` |
