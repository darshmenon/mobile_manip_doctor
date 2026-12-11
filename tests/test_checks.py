from mobile_manip_doctor.checks import rate_ok, summarize, wbc_status_findings


def test_rate_ok():
    assert rate_ok(None, 1.0, '/x', 'X').level == 'ERROR'
    assert rate_ok(0.1, 1.0, '/x', 'X').level == 'ERROR'
    assert rate_ok(10.0, 1.0, '/x', 'X').level == 'OK'


def test_wbc_waiting_vs_armed():
    idle = wbc_status_findings({'armed': False, 'done': False})
    assert any(f.code == 'WBC_IDLE' for f in idle)
    early = wbc_status_findings({'armed': True, 'done': False}, expect_waiting=True)
    assert any(f.code == 'WBC_ARMED_EARLY' for f in early)
    fail = wbc_status_findings({'armed': False, 'done': True, 'place_ok': False})
    assert any(f.code == 'WBC_PLACE_FAIL' for f in fail)


def test_summarize():
    from mobile_manip_doctor.checks import Finding
    s = summarize([Finding('ERROR', 'A', 'a'), Finding('OK', 'B', 'b')])
    assert '1 ERROR' in s and '1 OK' in s
