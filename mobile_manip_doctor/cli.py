#!/usr/bin/env python3
"""CLI: attach to a running pickplace-rl-mobile stack and report health."""

from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import sys
import time
from collections import defaultdict
from typing import Dict, List, Optional

from mobile_manip_doctor import __version__
from mobile_manip_doctor.checks import (
    Finding, controller_findings, octomap_frame_findings, planner_findings, rate_ok,
    service_findings, state_validity_findings, summarize, tf_chain_findings,
    wbc_status_findings, cross_findings, to_diagnostics,
)


def _call(rclpy, node, srv_type, name, request, timeout=3.0):
    """Call a service once; return the response or None when it is missing or slow."""
    client = node.create_client(srv_type, name)
    try:
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        fut = client.call_async(request)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
        return fut.result() if fut.done() else None
    finally:
        node.destroy_client(client)


def _probe_moveit(rclpy, node, joint_state) -> List[Finding]:
    """Read-only MoveIt checks: planner plugin, start-state validity, octomap frame."""
    from moveit_msgs.msg import PlanningSceneComponents, RobotState
    from moveit_msgs.srv import GetPlanningScene, GetStateValidity
    from rcl_interfaces.srv import GetParameters
    out: List[Finding] = []

    def _get(names):
        r = GetParameters.Request()
        r.names = names
        return _call(rclpy, node, GetParameters, '/move_group/get_parameters', r)

    # Humble keeps the plugin under the pipeline namespace, e.g. ompl.planning_plugin
    res = _get(['default_planning_pipeline'])
    pipeline = (res.values[0].string_value if res and res.values else '') or 'ompl'
    names = [f'{pipeline}.planning_plugin', 'planning_plugin']
    plugin = None
    for name in names:  # one at a time: an undeclared name makes the node drop the reply
        res = _get([name])
        if res and res.values and res.values[0].string_value:
            plugin = res.values[0].string_value
            break
    out.extend(planner_findings(plugin))

    if joint_state is not None:
        req = GetStateValidity.Request()
        req.group_name = 'arm'
        req.robot_state = RobotState(joint_state=joint_state)
        res = _call(rclpy, node, GetStateValidity, '/check_state_validity', req)
        valid = None if res is None else bool(res.valid)
        pairs = [f'{c.contact_body_1}/{c.contact_body_2}' for c in
                 (res.contacts if res else [])]
        out.extend(state_validity_findings(valid, pairs))

    req = GetPlanningScene.Request()
    req.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
    res = _call(rclpy, node, GetPlanningScene, '/get_planning_scene', req)
    frame = None
    if res is not None:
        octo = res.scene.world.octomap.header.frame_id
        frame = octo or None
    out.extend(octomap_frame_findings(frame))
    return out


def _probe_controllers(rclpy, node) -> List[Finding]:
    from controller_manager_msgs.srv import ListControllers
    res = _call(rclpy, node, ListControllers,
                '/controller_manager/list_controllers', ListControllers.Request())
    states = None if res is None else {c.name: c.state for c in res.controller}
    return controller_findings(states)


def _run_external(cmd: List[str], timeout: float) -> Finding:
    exe = cmd[0]
    if not shutil.which(exe):
        return Finding('SKIP', 'EXT_MISSING', f'{exe} not on PATH',
                       'pip install into ~/doctor-venv or source that venv')
    try:
        proc = subprocess.run(
            cmd, capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return Finding('WARN', 'EXT_TIMEOUT', f'{" ".join(cmd)} timed out')
    level = 'OK' if proc.returncode == 0 else 'ERROR'
    # keep the last non-empty line as a short message
    lines = [ln for ln in (proc.stdout or proc.stderr or '').splitlines() if ln.strip()]
    tail = lines[-1] if lines else f'exit {proc.returncode}'
    return Finding(level, f'EXT_{exe.upper()}',
                   f'{exe}: {tail[:160]}',
                   're-run with --hints on that doctor for details')


def _probe_ros(seconds: float, expect_waiting: bool) -> List[Finding]:
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
        from sensor_msgs.msg import Image, JointState, PointCloud2, LaserScan
        from nav_msgs.msg import Odometry
        from std_msgs.msg import String
        from tf2_msgs.msg import TFMessage
    except ImportError as e:
        return [Finding('ERROR', 'NO_RCLPY', f'rclpy unavailable: {e}',
                        'source /opt/ros/humble/setup.bash first')]

    findings: List[Finding] = []
    counts: Dict[str, int] = defaultdict(int)
    wbc_last: Optional[dict] = None
    last_joints = None
    tf_edges = set()

    static_qos = QoSProfile(
        depth=100,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
    )

    rclpy.init()
    node = Node('mobile_manip_doctor')
    node.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

    def bump(name):
        def _cb(_msg):
            nonlocal last_joints
            counts[name] += 1
            if name == 'joint_states':
                last_joints = _msg
        return _cb

    def on_wbc(msg: String):
        nonlocal wbc_last
        counts['wbc_status'] += 1
        try:
            data = json.loads(msg.data)
        except ValueError:
            data = None
        wbc_last = data if isinstance(data, dict) else None

    def on_tf(msg: TFMessage):
        for t in msg.transforms:
            tf_edges.add((t.header.frame_id, t.child_frame_id))

    subs = [
        ('/joint_states', JointState, 'joint_states'),
        ('/odom', Odometry, 'odom'),
        ('/scan', LaserScan, 'scan'),
        ('/base_cam/color/image_raw', Image, 'base_rgb'),
        ('/base_cam/depth/image_rect_raw', Image, 'base_depth'),
        ('/base_cam/depth/color/points', PointCloud2, 'base_points'),
        ('/wrist_cam/color/image_raw', Image, 'wrist_rgb'),
        ('/wbc/status', String, None),
    ]
    for topic, typ, key in subs:
        if key is None:
            node.create_subscription(typ, topic, on_wbc, 10)
        else:
            node.create_subscription(typ, topic, bump(key), 10)
    node.create_subscription(TFMessage, '/tf', on_tf, 100)
    # match the publisher's durability so a volatile (Gazebo) static publisher
    # is not rejected as incompatible QoS
    pubs = node.get_publishers_info_by_topic('/tf_static')
    if pubs and all(p.qos_profile.durability == DurabilityPolicy.VOLATILE for p in pubs):
        static_qos.durability = DurabilityPolicy.VOLATILE
    node.create_subscription(TFMessage, '/tf_static', on_tf, static_qos)

    t0 = time.time()
    try:
        while time.time() - t0 < seconds and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass

    dt = max(time.time() - t0, 1e-3)
    rates = {k: counts[k] / dt for k in counts}

    findings.append(rate_ok(rates.get('joint_states'), 5.0, '/joint_states', 'JOINTS'))
    findings.append(rate_ok(rates.get('odom'), 5.0, '/odom', 'ODOM'))
    # scan / cameras are opt-in
    if rates.get('scan', 0) > 0:
        findings.append(rate_ok(rates.get('scan'), 1.0, '/scan', 'SCAN'))
    else:
        findings.append(Finding('WARN', 'SCAN_NONE', '/scan silent',
                                'need nav world + lidar bridge for Nav2'))

    if rates.get('base_rgb', 0) > 0:
        findings.append(rate_ok(rates.get('base_rgb'), 1.0, '/base_cam/color/image_raw', 'BASE_RGB'))
        findings.append(rate_ok(rates.get('base_depth'), 1.0,
                                '/base_cam/depth/image_rect_raw', 'BASE_DEPTH'))
        if rates.get('base_points', 0) > 0:
            findings.append(rate_ok(rates.get('base_points'), 0.5,
                                    '/base_cam/depth/color/points', 'BASE_POINTS'))
        else:
            findings.append(Finding(
                'WARN', 'BASE_POINTS_NONE',
                'RGB-D up but no /base_cam/depth/color/points',
                'export ROBOT_CAMERAS_POINTS=1 before gazebo/wbc launch'))
    else:
        findings.append(Finding(
            'WARN', 'BASE_CAM_NONE', 'base mast camera silent',
            'export ROBOT_CAMERAS=base (or mast) ROBOT_CAMERAS_POINTS=1'))

    if rates.get('wrist_rgb', 0) > 0:
        findings.append(rate_ok(rates.get('wrist_rgb'), 1.0,
                                '/wrist_cam/color/image_raw', 'WRIST_RGB'))

    findings.extend(wbc_status_findings(wbc_last, expect_waiting=expect_waiting))

    # TF: map→odom→dummy_root→chassis→base (Nav2 + MoveIt need the full chain)
    findings.extend(tf_chain_findings(tf_edges, [
        ('map', 'odom'),
        ('odom', 'dummy_root'),
        ('dummy_root', 'chassis_link'),
        ('chassis_link', 'base_link'),
        ('chassis_link', 'base_cam_link'),
    ]))

    # services
    names = node.get_service_names_and_types()
    present = [n for n, _ in names]
    findings.extend(service_findings(
        present, ('/wbc/start_pick', '/nav_wbc_pick/run', '/apply_planning_scene')))

    # MoveIt / Nav2 presence (cheap)
    nodes = {n.split('/')[-1] for n in node.get_node_names()}
    if 'move_group' in nodes:
        findings.append(Finding('OK', 'MOVEIT_UP', 'move_group is running'))
    else:
        findings.append(Finding('WARN', 'MOVEIT_DOWN', 'move_group not running',
                                'ros2 launch moveit_config move_group.launch.py use_sim_time:=true'))
    findings.extend(_probe_controllers(rclpy, node))
    if 'move_group' in nodes:
        findings.extend(_probe_moveit(rclpy, node, last_joints))
    if 'controller_server' in nodes or 'bt_navigator' in nodes:
        findings.append(Finding('OK', 'NAV2_UP', 'Nav2 nodes seen'))
    else:
        findings.append(Finding('WARN', 'NAV2_DOWN', 'Nav2 not running',
                                'ros2 launch pickplace_rl_mobile nav_map.launch.py'))

    node.destroy_node()
    rclpy.shutdown()
    return findings


def _publish_diagnostics(findings: List[Finding]):
    """One-shot publish of the findings on /diagnostics. Returns a Finding when it cannot."""
    try:
        import rclpy
        from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
    except ImportError as e:
        return Finding('WARN', 'DIAG_NO_MSGS', f'cannot publish /diagnostics: {e}')
    rclpy.init()
    node = rclpy.create_node('mobile_manip_doctor_diag')
    pub = node.create_publisher(DiagnosticArray, '/diagnostics', 10)
    msg = DiagnosticArray()
    msg.header.stamp = node.get_clock().now().to_msg()
    for d in to_diagnostics(findings):
        msg.status.append(DiagnosticStatus(level=bytes([d['level']]), name=d['name'], message=d['message'],
                                           hardware_id=d['hardware_id']))
    for _ in range(5):                  # give discovery a moment so a subscriber sees it
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    return None


def load_findings(path: str) -> List[Finding]:
    """Findings from a saved `--json` run (file, or '-' for stdin) to re-check without ROS."""
    text = sys.stdin.read() if path == '-' else open(path).read()
    data = json.loads(text)
    if not isinstance(data, list):
        raise ValueError('expected a JSON list of findings (output of --json)')
    out = []
    for d in data:
        if not isinstance(d, dict) or not {'level', 'code', 'message'} <= set(d):
            raise ValueError(f'not a finding: {d!r}')
        out.append(Finding(d['level'], d['code'], d['message'], d.get('hint', '')))
    return out


def _print(findings: List[Finding], hints: bool):
    for f in findings:
        line = f'{f.level:5s} [{f.code}] {f.message}'
        print(line)
        if hints and f.hint and f.level in ('ERROR', 'WARN', 'SKIP'):
            print(f'      -> {f.hint}')
    print('---')
    print(summarize(findings))


def exit_code_of(findings) -> int:
    if any(f.code == 'NO_RCLPY' for f in findings):
        return 2
    return 1 if any(f.level == 'ERROR' for f in findings) else 0


def envelope_json(findings) -> dict:
    """Shared doctor schema (ros2-doctor-tools/docs/json_schema.md); a finding's hint goes into evidence."""
    from . import _doctor_json as dj
    return dj.shared_fields('mobile_manip_doctor', __version__,
                            [dj.finding(f.code, f.level, f.message, {'hint': f.hint} if f.hint else None)
                             for f in findings],
                            exit_code_of(findings))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--once', type=float, default=10.0,
                    help='seconds to watch ROS topics (default 10)')
    ap.add_argument('--hints', action='store_true')
    ap.add_argument('--json', action='store_true')
    ap.add_argument('--json-envelope', action='store_true',
                    help='print the shared doctor JSON object (schema_version, tool, status, '
                         'exit_code, findings) instead of the --json list')
    ap.add_argument('--diagnostics', action='store_true',
                    help='also publish the findings once as diagnostic_msgs/DiagnosticArray on /diagnostics')
    ap.add_argument('--from-file', metavar='FILE',
                    help='do not touch ROS: re-check findings saved earlier with --json '
                         '(cross-checks, summary, exit code)')
    ap.add_argument('--expect-waiting', action='store_true',
                    help='WARN if WBC is already armed (Nav2 hand-over mode)')
    ap.add_argument('--external', action='store_true', default=True,
                    help='also run armdoc / nav2_doctor / slam_doctor / percept_doctor')
    ap.add_argument('--no-external', action='store_true')
    args = ap.parse_args(argv)

    if args.from_file:
        try:
            findings = load_findings(args.from_file)
        except (OSError, ValueError) as e:
            print(f'mobile_manip_doctor: {e}', file=sys.stderr)
            return 2
        findings = [f for f in findings if not f.code.startswith('CROSS_')]    # recomputed below
        args.external = False
    else:
        findings = _probe_ros(args.once, expect_waiting=args.expect_waiting)

    if args.external and not args.no_external:
        # short once-shots; each doctor exits non-zero on ERROR
        ext = [
            ['armdoc', '--once', '6', '--hints'],
            ['nav2_doctor', '--once', '6', '--hints'],
            ['slam_doctor', '--once', '6', '--hints'],
            ['percept_doctor', '--once', '6', '--ns', '/base_cam', '--hints'],
        ]
        for cmd in ext:
            findings.append(_run_external(cmd, timeout=max(20.0, args.once + 5)))

    findings.extend(cross_findings(findings))
    if args.diagnostics:
        problem = _publish_diagnostics(findings)
        if problem:
            findings.append(problem)

    if args.json_envelope:
        print(json.dumps(envelope_json(findings), indent=2))
    elif args.json:
        print(json.dumps([f.__dict__ for f in findings], indent=2))
    else:
        _print(findings, hints=args.hints)

    return exit_code_of(findings)


if __name__ == '__main__':
    sys.exit(main())
