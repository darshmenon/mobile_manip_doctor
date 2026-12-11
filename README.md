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

Exit 0 = no ERROR findings; 1 = at least one ERROR; 2 = ROS / rclpy not available.
