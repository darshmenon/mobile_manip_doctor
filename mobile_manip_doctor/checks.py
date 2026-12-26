"""Pure-logic findings for the mobile manipulator (no ROS imports)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, List, Optional


@dataclass
class Finding:
    level: str  # ERROR | WARN | OK | SKIP
    code: str
    message: str
    hint: str = ''


def rate_ok(hz: Optional[float], min_hz: float, name: str, code: str) -> Finding:
    if hz is None:
        return Finding('ERROR', code, f'{name} has no messages',
                       f'check the bridge / driver publishing {name}')
    if hz < min_hz:
        return Finding('ERROR', f'{code}_SLOW',
                       f'{name} at {hz:.2f} Hz (want >= {min_hz})',
                       'sim may be overloaded, or the sensor bridge is stalled')
    return Finding('OK', code, f'{name} at {hz:.1f} Hz')


def wbc_status_findings(status: Optional[dict], expect_waiting: bool = False) -> List[Finding]:
    out: List[Finding] = []
    if status is None:
        out.append(Finding('WARN', 'WBC_STATUS_NONE',
                           '/wbc/status not heard',
                           'is wbc_node up? older builds lack this topic'))
        return out
    armed = bool(status.get('armed'))
    done = bool(status.get('done'))
    place_ok = bool(status.get('place_ok'))
    if expect_waiting and armed:
        out.append(Finding('WARN', 'WBC_ARMED_EARLY',
                           'WBC is already armed before /nav_wbc_pick/run',
                           'launch with wait_for_start:=true so Nav2 is not fighting the arm'))
    if not expect_waiting and not armed and not done:
        out.append(Finding('WARN', 'WBC_WAITING',
                           'WBC waiting for /wbc/start_pick',
                           'call /wbc/start_pick or /nav_wbc_pick/run after Nav2 arrives'))
    if done and not place_ok:
        out.append(Finding('ERROR', 'WBC_PLACE_FAIL',
                           'WBC done but place_ok is false',
                           'check gt_object / cube pose feed and release logs'))
    if done and place_ok:
        out.append(Finding('OK', 'WBC_PLACE_OK', 'last pick reported place_ok'))
    if armed and not done:
        out.append(Finding('OK', 'WBC_ARMED',
                           f'WBC armed, phase={status.get("phase")}'))
    if expect_waiting and not armed and not done:
        out.append(Finding('OK', 'WBC_IDLE', 'WBC idle (not armed)'))
    return out


_SERVICE_HINTS = {
    '/wbc/start_pick': 'start wbc_node (wbc_pickplace.launch.py)',
    '/nav_wbc_pick/run': 'ros2 launch pickplace_rl_mobile nav_wbc_pick.launch.py',
    '/apply_planning_scene':
        'ros2 launch moveit_config move_group.launch.py use_sim_time:=true '
        '(or nav_wbc_pick.launch.py moveit:=true)',
}


def service_findings(present: Iterable[str], required: Iterable[str]) -> List[Finding]:
    have = set(present)
    out = []
    for name in required:
        if name in have:
            out.append(Finding('OK', 'SRV_OK', f'{name} available'))
        else:
            out.append(Finding(
                'WARN', 'SRV_MISSING', f'{name} not advertised',
                _SERVICE_HINTS.get(name, 'start the matching node')))
    return out


def tf_chain_findings(edges: Iterable[tuple], required: Iterable[tuple]) -> List[Finding]:
    """edges: iterable of (parent, child). required: pairs that must exist."""
    have = {(a, b) for a, b in edges}
    out: List[Finding] = []
    for a, b in required:
        if (a, b) in have:
            out.append(Finding('OK', 'TF_EDGE', f'{a} → {b}'))
        else:
            if a == 'map':
                hint = 'start slam_toolbox / nav_map.launch.py'
            elif a == 'odom':
                hint = 'add gz OdometryPublisher with tf_topic=/tf and robot_base_frame=dummy_root'
            else:
                hint = 'check robot_state_publisher + joint_states (URDF fixed/dynamic TF)'
            out.append(Finding('ERROR', 'TF_MISSING', f'{a} → {b} missing', hint))
    # dual parent of chassis is a classic break
    parents = {}
    for a, b in have:
        parents.setdefault(b, []).append(a)
    for child, pars in parents.items():
        if child == 'chassis_link' and len(pars) > 1:
            out.append(Finding(
                'ERROR', 'TF_DUAL_PARENT',
                f'chassis_link has parents {pars}',
                'odom TF child must be dummy_root, not chassis_link'))
    return out


def summarize(findings: List[Finding]) -> str:
    errors = sum(1 for f in findings if f.level == 'ERROR')
    warns = sum(1 for f in findings if f.level == 'WARN')
    oks = sum(1 for f in findings if f.level == 'OK')
    return f'{errors} ERROR, {warns} WARN, {oks} OK'


REQUIRED_CONTROLLERS = ('joint_state_broadcaster', 'arm_controller', 'gripper_controller')


def controller_findings(states: Optional[dict],
                        required: Iterable[str] = REQUIRED_CONTROLLERS) -> List[Finding]:
    """states: {controller name: state string}, or None when the service was unreachable."""
    if states is None:
        return [Finding('WARN', 'CTRL_UNKNOWN', 'controller_manager not reachable',
                        'is gazebo up? ros2 control list_controllers should answer')]
    out: List[Finding] = []
    for name in required:
        st = states.get(name)
        if st == 'active':
            out.append(Finding('OK', 'CTRL_ACTIVE', f'{name} active'))
        elif st is None:
            out.append(Finding('ERROR', 'CTRL_MISSING', f'{name} not loaded',
                               'check ros2_control config and the controller spawners'))
        else:
            out.append(Finding('ERROR', 'CTRL_INACTIVE', f'{name} is {st}',
                               f'ros2 control set_controller_state {name} active'))
    return out


def planner_findings(plugin: Optional[str]) -> List[Finding]:
    """The Humble move_group reads planning_plugin as a string; a list is ignored."""
    if plugin is None:
        return [Finding('WARN', 'PLANNER_UNKNOWN', 'could not read move_group planning_plugin')]
    if 'ompl' in plugin.lower() or 'pilz' in plugin.lower() or 'stomp' in plugin.lower():
        return [Finding('OK', 'PLANNER_OK', f'planning plugin {plugin}')]
    return [Finding('ERROR', 'PLANNER_FALLBACK', f'move_group is using {plugin or "nothing"}',
                    'set planning_plugin as a string (not planning_plugins) in the planner yaml')]


def state_validity_findings(valid: Optional[bool], contacts: Iterable[str] = ()) -> List[Finding]:
    if valid is None:
        return [Finding('WARN', 'STATE_UNKNOWN', '/check_state_validity not answering')]
    if valid:
        return [Finding('OK', 'STATE_VALID', 'current arm state is collision free')]
    pairs = ', '.join(list(contacts)[:4]) or 'unknown pairs'
    return [Finding('ERROR', 'STATE_IN_COLLISION', f'arm start state in collision: {pairs}',
                    'add disable_collisions pairs to the SRDF; planning fails from this state')]


def octomap_frame_findings(frame: Optional[str]) -> List[Finding]:
    """Boxes must live in odom, not the robot frame, or they move with the base."""
    if frame is None:
        return [Finding('WARN', 'OCTOMAP_NONE', 'no octomap in the planning scene',
                        'needs sensors_3d.yaml and the /base_cam/depth/color/points cloud')]
    if frame == 'odom':
        return [Finding('OK', 'OCTOMAP_FRAME', 'octomap is fixed in odom')]
    return [Finding('ERROR', 'OCTOMAP_MOVES', f'octomap frame is {frame}, not odom',
                    'add the planar odom virtual joint to the SRDF so objects stay in the world')]


def cross_findings(findings: List[Finding]) -> List[Finding]:
    """Combine findings from different doctors into a likely shared cause. Pure; works on a finished list."""
    bad = {f.code for f in findings if f.level == 'ERROR'}
    codes = {f.code for f in findings}
    out: List[Finding] = []
    if 'EXT_PERCEPT_DOCTOR' in bad and bad & {'EXT_NAV2_DOCTOR', 'EXT_SLAM_DOCTOR'}:
        out.append(Finding('ERROR', 'CROSS_PERCEPTION_ROOT',
                           'base camera problem together with a navigation or SLAM error',
                           'fix the camera stream first: nav and SLAM errors are probably downstream of it'))
    if 'EXT_NAV2_DOCTOR' in bad and 'EXT_ARMDOC' in bad:
        out.append(Finding('ERROR', 'CROSS_BASE_AND_ARM',
                           'both the base (nav2) and the arm report errors',
                           'check what both share first: sim load, /clock, or the controller manager'))
    if 'EXT_NAV2_DOCTOR' in bad and 'WBC_ARMED_EARLY' in codes:
        out.append(Finding('WARN', 'CROSS_NAV_WHILE_ARMED',
                           'whole-body control is armed while navigation reports errors',
                           'wait for Nav2 to finish before arming, or disarm and re-run'))
    return out


_DIAG_LEVEL = {'OK': 0, 'WARN': 1, 'ERROR': 2, 'SKIP': 3}


def to_diagnostics(findings: List[Finding], hardware_id: str = 'mobile_manip'):
    """Findings as plain dicts shaped like diagnostic_msgs/DiagnosticStatus.

    Level 0 OK, 1 WARN, 2 ERROR, 3 STALE.
    """
    return [{'name': f'mobile_manip_doctor/{f.code}', 'level': _DIAG_LEVEL.get(f.level, 1),
             'message': f.message, 'hardware_id': hardware_id} for f in findings]
