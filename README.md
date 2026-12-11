# mobile_manip_doctor

Read-only health check for **pickplace-rl-mobile**: mobile base + UR3 + optional Nav2 / MoveIt / base mast camera.

Wraps your existing doctors when they are on `PATH` (`armdoc`, `nav2_doctor`, `slam_doctor`, `percept_doctor`) and adds mobile-specific checks that those tools do not cover alone.

```bash
source /opt/ros/humble/setup.bash
source ~/pickplace-rl-mobile/install/setup.bash
source ~/doctor-venv/bin/activate

mobile_manip_doctor --once 12 --hints
# or: python3 -m mobile_manip_doctor --once 12 --hints
```

If the doctor hangs with no output, the stack is probably using the UDP-only DDS profile from the Gazebo launch. Point the doctor at the same file:

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=~/pickplace-rl-mobile/src/pickplace_rl_mobile/config/fastdds_no_shm.xml
```

Exit 0 = no ERROR findings; 1 = at least one ERROR; 2 = ROS / rclpy not available.

## Demo

Output from real runs against the simulated robot (replay rendered by `assets/render.py`, which also regenerates the images).

Healthy stack:

![healthy](assets/report_healthy.png)

Missing pieces, each with a hint:

![missing pieces](assets/report_down.png)

Replay video: [assets/demo.mp4](assets/demo.mp4)
