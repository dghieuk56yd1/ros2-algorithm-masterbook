import pytest

from can_lab import Driver, arbitrate, bus_load, pack_command, unpack_command, worst_bits


@pytest.mark.parametrize("speed", [0.0, 5.45, -5.45, 327.67])
def test_round_trip(speed):
    assert unpack_command(pack_command(speed, 3)) == (pytest.approx(speed), 3, True)


def test_too_fast_saturates_instead_of_reversing():
    assert unpack_command(pack_command(400.0, 0))[0] == 327.67


def test_known_frame_length():
    assert worst_bits(8) == 135                             # the figure used in CAN timing analysis


def test_smallest_id_wins():
    assert arbitrate([0x701, 0x101, 0x102]) == 0x101


def test_load_adds_up():
    assert bus_load([(1000, 8)], 500e3) == pytest.approx(0.27)


def test_silence_and_a_frozen_sender_both_stop_the_wheel():
    d = Driver()
    d.on_frame(pack_command(3.0, 1), 0.0)
    assert d.speed(0.05) == 3.0
    assert d.speed(0.11) == 0.0
    d.on_frame(pack_command(3.0, 1), 0.2)                   # same counter: not a new command
    assert d.speed(0.2) == 0.0
    d.on_frame(pack_command(3.0, 2), 0.3)
    assert d.speed(0.3) == 3.0
