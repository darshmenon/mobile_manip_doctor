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

## Checks

| Code | Level when it fails | Meaning |
| --- | --- | --- |
| `JOINTS`, `ODOM`, `SCAN`, `BASE_*` | WARN | topic silent or slow |
| `TF_MISSING`, `TF_DUAL_PARENT` | ERROR | broken map, odom, base or camera transform chain |
| `WBC_WAITING`, `WBC_ARMED_EARLY`, `WBC_PLACE_FAIL` | WARN / ERROR | whole-body controller state |
| `CTRL_MISSING`, `CTRL_INACTIVE` | ERROR | arm, gripper or joint state controller not active |
| `PLANNER_FALLBACK` | ERROR | `move_group` fell back to a planner such as CHOMP |
| `STATE_IN_COLLISION` | ERROR | arm start state in collision, so planning fails |
| `OCTOMAP_MOVES` | ERROR | octomap not in `odom`, so objects move with the base |
| `SRV_MISSING`, `MOVEIT_DOWN`, `NAV2_DOWN` | WARN | a node or service is not up |

## Demo

Output from real runs against the simulated robot (replay rendered by `assets/render.py`, which also regenerates the images).

Healthy stack:

![healthy](assets/report_healthy.png)

Missing pieces, each with a hint:

![missing pieces](assets/report_down.png)

Replay video: [assets/demo.mp4](assets/demo.mp4)

## Saved runs

`mobile_manip_doctor --json > run.json` saves a run; `mobile_manip_doctor --from-file run.json` re-checks it later without ROS (cross-doctor findings, summary and exit code).

## Tested on

Only what was actually run (dates are when):
- 2026-12-19: the unit tests (`python3 -m pytest -q`), 9 pass, Python 3.10 on Ubuntu 22.04, no ROS simulation. Results described elsewhere in this README were produced by the author earlier and were not rerun on this date.

## Works well with

| Repo | How |
|---|---|
| [nav2_doctor](https://github.com/darshmenon/nav2_doctor) | base side |
| [armdoc](https://github.com/darshmenon/armdoc) | arm side |
| [pickplace-rl-mobile-manipulator](https://github.com/darshmenon/pickplace-rl-mobile-manipulator) | robot it checks |

More robotics tools and stacks: [github.com/darshmenon](https://github.com/darshmenon?tab=repositories). If this helps you, a star on the repos you use is appreciated.
