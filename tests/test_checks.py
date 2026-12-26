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


def test_run_external_missing(monkeypatch):
    from mobile_manip_doctor import cli
    monkeypatch.setenv('PATH', '/nonexistent')
    f = cli._run_external(['no_such_doctor', '--once', '1'], timeout=1)
    assert f.level == 'SKIP' and f.code == 'EXT_MISSING' and f.hint


def test_run_external_timeout(monkeypatch):
    import subprocess
    from mobile_manip_doctor import cli
    monkeypatch.setattr(cli.shutil, 'which', lambda exe: '/bin/' + exe)

    def boom(*a, **k):
        raise subprocess.TimeoutExpired('x', 1)
    monkeypatch.setattr(cli.subprocess, 'run', boom)
    assert cli._run_external(['armdoc'], timeout=1).code == 'EXT_TIMEOUT'


def test_cross_findings():
    from mobile_manip_doctor.checks import cross_findings, to_diagnostics
    fs = [Finding('ERROR', 'EXT_PERCEPT_DOCTOR', 'p'), Finding('ERROR', 'EXT_NAV2_DOCTOR', 'n'),
          Finding('ERROR', 'EXT_ARMDOC', 'a'), Finding('WARN', 'WBC_ARMED_EARLY', 'w')]
    codes = {f.code for f in cross_findings(fs)}
    assert codes == {'CROSS_PERCEPTION_ROOT', 'CROSS_BASE_AND_ARM', 'CROSS_NAV_WHILE_ARMED'}
    assert cross_findings([Finding('OK', 'EXT_ARMDOC', 'a'), Finding('ERROR', 'EXT_NAV2_DOCTOR', 'n')]) == []
    d = to_diagnostics([Finding('ERROR', 'X', 'm'), Finding('OK', 'Y', 'm'), Finding('SKIP', 'Z', 'm')])
    assert [x['level'] for x in d] == [2, 0, 3] and d[0]['name'] == 'mobile_manip_doctor/X'


def test_envelope_json_follows_shared_schema():
    from mobile_manip_doctor.cli import envelope_json
    fs = [Finding('ERROR', 'WBC_DEAD', 'no status', 'restart it'),
          Finding('WARN', 'W', 'w'), Finding('SKIP', 'S', 's')]
    e = envelope_json(fs)
    assert e['schema_version'] == 1 and e['tool'] == 'mobile_manip_doctor'
    assert e['status'] == 'error' and e['exit_code'] == 1
    assert [(f['code'], f['severity'], f['message']) for f in e['findings']] == [
        ('WBC_DEAD', 'error', 'no status'), ('W', 'warn', 'w'), ('S', 'info', 's')]
    assert e['findings'][0]['evidence'] == {'hint': 'restart it'} and e['findings'][1]['evidence'] == {}
    assert envelope_json([Finding('ERROR', 'NO_RCLPY', 'x')])['exit_code'] == 2
    assert envelope_json([Finding('OK', 'O', 'o')])['status'] == 'ok'


def test_from_file_roundtrip(tmp_path, capsys):
    import json
    from mobile_manip_doctor import cli
    saved = [Finding('ERROR', 'EXT_NAV2_DOCTOR', 'n', 'h').__dict__,
             Finding('ERROR', 'EXT_ARMDOC', 'a').__dict__]
    p = tmp_path / 'run.json'
    p.write_text(json.dumps(saved))
    assert cli.main(['--from-file', str(p), '--json']) == 1
    out = json.loads(capsys.readouterr().out)
    assert 'CROSS_BASE_AND_ARM' in {d['code'] for d in out}
    p.write_text('{"x": 1}')
    assert cli.main(['--from-file', str(p)]) == 2
    assert cli.main(['--from-file', str(tmp_path / 'missing.json')]) == 2
