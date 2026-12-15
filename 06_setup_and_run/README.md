# How to Run on Another PC (Ubuntu 22.04 + ROS 2 Humble)

## 1. Prerequisites
- **OS:** Ubuntu 22.04 LTS
- **ROS 2:** Humble (`/opt/ros/humble/setup.bash`)
- **Workspace:** `~/autodrive_ws` built with `autodrive_f1tenth`
- **Python packages:** `numpy`, `scipy`, `pillow`, `pyyaml`, `matplotlib`
- **Media (optional):** `ffmpeg`

```bash
pip3 install numpy scipy pillow pyyaml matplotlib
```

## 2. Clone & Prepare
```bash
git clone https://github.com/MAVERICK2205MAX/F1Tenth-Autonomous-Racing-Simulation.git
cd F1Tenth-Autonomous-Racing-Simulation
chmod +x ~/Downloads/Track4_Sim/Track4_Sim.x86_64
```

## 3. Run the Simulation (3 Terminals)

**Terminal 1 — ROS 2 AutoDRIVE Bridge (port `4567`):**
```bash
source /opt/ros/humble/setup.bash
source ~/autodrive_ws/install/setup.bash
ros2 launch autodrive_f1tenth simulator_bringup_headless.launch.py
```

**Terminal 2 — Track 4 Unity Simulator:**
```bash
~/Downloads/Track4_Sim/Track4_Sim.x86_64
```

**Terminal 3 — Controller + Telemetry (wait ~5s after simulator opens):**
```bash
source /opt/ros/humble/setup.bash
source ~/autodrive_ws/install/setup.bash
ros2 launch 04_controller/single_car_control.launch.py
# Or for dual-car racing:
ros2 launch 04_controller/dual_car_race.launch.py
```

## 4. Troubleshooting
- **Port `4567` in use:** Check with `ss -tulpn | grep 4567` and kill any stale `autodrive_incoming_bridge` process.
- **No `/autodrive/f1tenth_1/ips` messages:** Ensure Terminal 1 is running before launching Terminal 2.
