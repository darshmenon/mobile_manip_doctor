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
