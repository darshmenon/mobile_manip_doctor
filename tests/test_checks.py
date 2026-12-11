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
