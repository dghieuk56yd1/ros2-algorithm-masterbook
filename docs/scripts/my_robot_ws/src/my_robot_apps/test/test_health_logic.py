from my_robot_apps.health_logic import OK, SLOW, STOP, Latch, Rules, judge

R = Rules()


def test_healthy():
    assert judge(R, 0.1, 0.02, 12.0) == (OK, 0.30, [])


def test_no_gauge_is_not_a_fault():
    assert judge(R, 0.1, 0.02, None)[0] == OK


def test_low_battery_slows_empty_battery_stops():
    assert judge(R, 0.1, 0.02, 10.5)[:2] == (SLOW, 0.12)
    assert judge(R, 0.1, 0.02, 9.5)[:2] == (STOP, 0.0)


def test_the_worst_reason_wins_and_all_are_told():
    level, limit, reasons = judge(R, 2.0, 0.02, 10.5)
    assert (level, limit, len(reasons)) == (STOP, 0.0, 2)


def test_latch_worsens_at_once_and_recovers_slowly():
    latch = Latch(calm=2.0)
    assert latch.update(OK, 0.0) == STOP                    # starts closed
    assert latch.update(OK, 1.9) == STOP
    assert latch.update(OK, 2.0) == OK
    assert latch.update(STOP, 2.1) == STOP
    assert latch.update(OK, 3.0) == STOP
    assert latch.update(STOP, 4.0) == STOP                  # a relapse starts the wait again
    assert latch.update(OK, 5.1) == STOP
    assert latch.update(OK, 7.1) == OK
