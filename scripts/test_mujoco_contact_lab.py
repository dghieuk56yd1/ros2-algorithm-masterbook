"""Tests for mujoco_contact_lab.py: the numbers printed in the contact chapter."""
import math

import numpy as np
import pytest

pytest.importorskip("mujoco")
import mujoco_contact_lab as c  # noqa: E402


def test_maximal_coordinates_drift():
    assert c.pendulum_maximal(0.001, 10) == pytest.approx(1.0427, abs=1e-3)
    assert c.pendulum_maximal(0.005, 10) == pytest.approx(1.1852, abs=1e-3)
    assert abs(c.pendulum_maximal(0.005, 10, 0.2) - 1) < 2e-3
    assert abs(c.pendulum_generalized(0.005, 10) - 1) < 1e-14


def test_stability_limits():
    inertia, kp, kv = 1e-4, 10.0, 0.01
    omega = math.sqrt(kp / inertia)
    limit = c.largest_stable_step
    assert limit("Euler", damping=0.01) == math.inf                       # joint damping is implicit
    assert limit("Euler", kv=kv) == pytest.approx(2 * inertia / kv, rel=0.02)
    assert limit("implicitfast", kv=kv) == math.inf
    assert limit("RK4", kv=kv) == pytest.approx(2.785 * inertia / kv, rel=0.02)
    for name in ("Euler", "implicitfast", "implicit"):
        assert limit(name, kp=kp) == pytest.approx(2 / omega, rel=0.02)
    assert limit("RK4", kp=kp) == pytest.approx(2 * math.sqrt(2) / omega, rel=0.02)
    assert limit("discrete", kp=kp) == math.inf
    critical = 2 * math.sqrt(kp * inertia)
    assert limit("Euler", kp=kp, kv=critical) == pytest.approx(2 * (math.sqrt(2) - 1) / omega, rel=0.02)
    assert limit("implicitfast", kp=kp, kv=critical) == pytest.approx(2 * (1 + math.sqrt(2)) / omega, rel=0.02)


def test_energy():
    assert abs(c.energy_drift("RK4", 0.002)) < 1e-4
    assert abs(c.energy_drift("implicitfast", 0.002)) > 0.1


def test_impedance_curve():
    assert [c.impedance(x) for x in (0, 0.25e-3, 0.5e-3, 1e-3, 1)] == pytest.approx([0.9, 0.90625, 0.925, 0.95, 0.95])


@pytest.mark.parametrize("solref, d0", [((0.02, 1), 0.9), ((0.01, 1), 0.9), ((0.004, 1), 0.9), ((0.02, 1), 0.95), ((-1e5, -632), 0.9)])
def test_rest_penetration_formula(solref, d0):
    z = -c.ball_on_plane("%g %g" % solref, f"{d0} 0.95 0.001 0.5 2", seconds=3.0)[-1]
    assert c.rest_penetration(solref, d0=d0) == pytest.approx(z, rel=2e-3)


def test_bounce():
    assert c.bounce_height("0.02 1") < 0.01
    assert c.bounce_height("-10000 0") == pytest.approx(1.0, abs=0.03)
    assert 0.4 < c.bounce_height("-10000 -20") < 0.7


def test_own_solvers_match_mujoco():
    M, a_u, J, a_ref, R, qacc, force = c.solver_problem()
    a, f, k = c.newton(M, a_u, J, a_ref, R)
    assert k <= 6 and np.abs(a - qacc).max() < 1e-9 and np.abs(f - force).max() < 1e-7
    a, f, history = c.pgs(M, a_u, J, a_ref, R, 3000)
    assert np.abs(a - qacc).max() < 1e-8
    early = a_u + np.linalg.solve(M, J.T @ history[9])
    assert np.abs(early - qacc).max() > 1


def test_cone_shape():
    for deg in (0, 45):
        assert c.slip_force("elliptic", math.radians(deg)) == pytest.approx(1, abs=0.02)
    assert c.slip_force("pyramidal", 0) == pytest.approx(1, abs=0.02)
    assert c.slip_force("pyramidal", math.radians(45)) == pytest.approx(1 / math.sqrt(2), abs=0.02)


def test_condim():
    assert c.spin_or_roll(3, "spin") == pytest.approx(10) and c.spin_or_roll(4, "spin") < 0.01
    left = 10 - 0.002 * 0.1 * 9.81 / (0.4 * 0.1 * 0.05 ** 2 + 0.1 * 0.05 ** 2)
    assert c.spin_or_roll(6, "roll") == pytest.approx(left, abs=0.05) and c.spin_or_roll(4, "roll") > 9.9


def test_grip_creep():
    assert c.grip(cone="elliptic")[0] == pytest.approx(1e3 * c.creep_speed(), rel=1e-3)
    assert c.grip(cone="elliptic", impratio=10)[0] == pytest.approx(1e3 * c.creep_speed(impratio=10), rel=1e-3)
    assert c.grip()[0] > 1.5 * c.grip(cone="elliptic")[0]
    assert abs(c.grip(cone="elliptic", noslip=3)[0]) < 0.1


def test_skid_steer_needs_soft_wheels():
    chi, wheels, _ = c.skid_steer("sphere", c.RIGID)
    assert chi > 2 and wheels < 3.5
    for shape in ("sphere", "cylinder"):
        chi, wheels, _ = c.skid_steer(shape, c.TYRE)
        assert chi == pytest.approx(1.5625, rel=0.015) and wheels == 4


def test_mecanum():
    for twist in ((0.3, 0, 0), (0, 0.3, 0), (0, 0, 1.0)):
        assert c.mecanum_run("skate", twist, yaw0=0.7, seconds=1.0)[0] == pytest.approx(twist, abs=2e-3)
        assert c.mecanum_run("rollers", twist, seconds=1.0)[0] == pytest.approx(twist, abs=0.025)
    assert np.abs(c.mecanum_run("pair", (0, 0.3, 0), seconds=1.0)[0]).max() < 0.02


def test_belt():
    reached, final = c.belt()
    assert final == pytest.approx(0.3, abs=1e-3) and reached == pytest.approx(0.95 * 0.3 / (0.5 * 9.81), abs=0.012)


def test_tray_friction_of_repo_b():
    import pathlib
    import mujoco
    path = pathlib.Path(__file__).resolve().parents[2] / "_references/sorting-robot-sim/models/robot/robot.xml"
    if not path.exists():
        pytest.skip("no _references")

    def slow_tilt(priority):
        """Tilt the tray at 5 deg/s; return the contact friction and the angle at which the parcel has moved 2 cm."""
        spec = mujoco.MjSpec.from_file(str(path))
        spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[5, 5, 0.1])
        spec.delete(next(a for a in spec.actuators if a.name == "cyl"))
        spec.delete(spec.equalities[0])
        spec.geom("tray").priority = priority
        lift = spec.add_actuator(name="tilt", target="tilt", trntype=mujoco.mjtTrn.mjTRN_JOINT)
        lift.set_to_position(kp=5000, kv=300)
        parcel = spec.worldbody.add_body(name="parcel", pos=[0, 0, 0.3985])
        parcel.add_freejoint()
        parcel.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.16, 0.12, 0.09], mass=2)
        m = spec.compile()
        d, mu = mujoco.MjData(m), None
        while d.time < 10:
            d.ctrl[-1] = math.radians(min(40, max(0, 5 * (d.time - 1))))
            mujoco.mj_step(m, d)
            if d.time > 0.5 and mu is None:
                mu = d.contact[[m.geom("tray").id in c.geom for c in d.contact].index(True)].friction[0]
            along = d.body("tray").xmat.reshape(3, 3)[:, 1] @ (d.body("parcel").xpos - d.body("tray").xpos)
            if along < 0.22:
                return mu, math.degrees(d.joint("tilt").qpos[0])
    assert slow_tilt(0) == pytest.approx((1.0, 38.4), abs=0.3)            # written 0.5, but the parcel's 1.0 wins
    assert slow_tilt(1) == pytest.approx((0.5, 28.4), abs=0.3)
