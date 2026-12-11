from mobile_manip_doctor.checks import (
    Finding, rate_ok, summarize, tf_chain_findings, wbc_status_findings,
)


def test_rate_ok():
    assert rate_ok(None, 1.0, '/x', 'X').level == 'ERROR'
    assert rate_ok(0.1, 1.0, '/x', 'X').level == 'ERROR'
    assert rate_ok(10.0, 1.0, '/x', 'X').level == 'OK'


def test_wbc_waiting_vs_armed():
    idle = wbc_status_findings({'armed': False, 'done': False})
    assert [f.code for f in idle] == ['WBC_WAITING']
    early = wbc_status_findings({'armed': True, 'done': False}, expect_waiting=True)
    assert any(f.code == 'WBC_ARMED_EARLY' for f in early)
    fail = wbc_status_findings({'armed': False, 'done': True, 'place_ok': False})
    assert any(f.code == 'WBC_PLACE_FAIL' for f in fail)


def test_tf_chain_detects_missing_odom_link():
    edges = {('map', 'odom'), ('dummy_root', 'chassis_link'), ('chassis_link', 'base_link')}
    found = tf_chain_findings(edges, [('odom', 'dummy_root'), ('map', 'odom')])
    assert any(f.code == 'TF_MISSING' and 'odom' in f.message for f in found)
    assert any(f.code == 'TF_EDGE' and f.message.startswith('map') for f in found)


def test_summarize():
    s = summarize([Finding('ERROR', 'A', 'a'), Finding('OK', 'B', 'b')])
    assert '1 ERROR' in s and '1 OK' in s


def test_wbc_idle_is_not_both_warn_and_ok():
    from mobile_manip_doctor.checks import wbc_status_findings
    codes = [f.code for f in wbc_status_findings({'armed': False, 'done': False})]
    assert codes == ['WBC_WAITING']
    codes = [f.code for f in wbc_status_findings({'armed': False, 'done': False},
                                                 expect_waiting=True)]
    assert codes == ['WBC_IDLE']


def test_controller_findings():
    from mobile_manip_doctor.checks import controller_findings
    ok = controller_findings({'joint_state_broadcaster': 'active',
                              'arm_controller': 'active', 'gripper_controller': 'active'})
    assert all(f.level == 'OK' for f in ok)
    bad = controller_findings({'joint_state_broadcaster': 'active', 'arm_controller': 'inactive'})
    assert [f.code for f in bad] == ['CTRL_ACTIVE', 'CTRL_INACTIVE', 'CTRL_MISSING']
    assert controller_findings(None)[0].code == 'CTRL_UNKNOWN'


def test_planner_findings():
    from mobile_manip_doctor.checks import planner_findings
    assert planner_findings('ompl_interface/OMPLPlanner')[0].level == 'OK'
    assert planner_findings('chomp_interface/CHOMPPlanner')[0].code == 'PLANNER_FALLBACK'
    assert planner_findings(None)[0].code == 'PLANNER_UNKNOWN'


def test_state_validity_findings():
    from mobile_manip_doctor.checks import state_validity_findings
    assert state_validity_findings(True)[0].code == 'STATE_VALID'
    bad = state_validity_findings(False, ['base_link_inertia/shoulder_link'])
    assert bad[0].code == 'STATE_IN_COLLISION' and 'shoulder_link' in bad[0].message
    assert state_validity_findings(None)[0].code == 'STATE_UNKNOWN'


def test_octomap_frame_findings():
    from mobile_manip_doctor.checks import octomap_frame_findings
    assert octomap_frame_findings('odom')[0].level == 'OK'
    assert octomap_frame_findings('dummy_root')[0].code == 'OCTOMAP_MOVES'
    assert octomap_frame_findings(None)[0].code == 'OCTOMAP_NONE'
