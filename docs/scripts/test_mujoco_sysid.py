"""Tests of mujoco_sysid.py (needs mujoco >= 3.5 for actuator delays)."""
import math

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
import mujoco_sysid as sid


def test_coast_down_matches_the_closed_form():
    """J dw/dt = -b w - f: angle and stopping time after the power is cut."""
    p = dict(sid.TRUE, delay=0.0)
    duty = np.concatenate([np.full(150, 1.0), np.zeros(100)])
    q = sid.angle(p, duty)
    j, b, f = p["armature"] + sid.WHEEL, p["damping"], p["frictionloss"]
    w0 = (p["k"] - f) / b
    stop = j / b * math.log(1 + b * w0 / f)
    assert q[-1] - q[149] == pytest.approx((j * w0 - f * stop) / b, rel=2e-3)
    assert q[149 + math.ceil(stop / sid.LOOP) + 1] == pytest.approx(q[-1], abs=5e-4)   # friction is soft: a trace of creep


def test_by_hand_within_two_percent():
    found = sid.by_hand(sid.TRUE["k"])
    for n, v in found.items():
        assert v == pytest.approx(sid.TRUE[n], rel=0.02), n


def test_overall_scale_cannot_be_seen_without_a_known_inertia():
    duty = sid.staircase()
    twice = {n: 2 * v for n, v in sid.TRUE.items()} | {"delay": sid.TRUE["delay"]}
    twice["armature"] = 2 * (sid.TRUE["armature"] + sid.WHEEL) - sid.WHEEL
    assert np.abs(sid.angle(sid.TRUE, duty) - sid.angle(twice, duty)).max() < 1e-9

    def weakest(extra):
        s = sid.sensitivities(sid.TRUE, [(duty, None, a) for a in extra], sid.NAMES)
        return np.linalg.svd(s / np.linalg.norm(s, axis=0), compute_uv=False)[-1]
    assert weakest((0.0,)) < 1e-3 and weakest((0.0, 0.002)) > 0.01


def test_fit_recovers_all_five_and_predicts_a_new_log():
    p, sigma, rms = sid.fit(sid.two_logs(), sid.START)
    for n in sid.NAMES:
        assert p[n] == pytest.approx(sid.TRUE[n], rel=0.01), n
        assert 0 < sigma[n] < 0.01
    assert rms / sid.TICK < 0.35                                  # 1 / sqrt(12) = 0.29 is the floor of the encoder
    fresh = np.repeat([0.25, -0.6, 0.85, 0.35, 0.0], 25).astype(float)
    error = (sid.angle(p, fresh) - (sid.record(fresh) + 0.5) * sid.TICK) / sid.TICK
    assert np.sqrt(np.mean(error**2)) < 0.5


def test_correlation_measures_delay_plus_lag():
    rng = np.random.default_rng(1)
    duty = np.repeat(rng.choice([-0.8, 0.8], 60), 6)
    w = np.diff(sid.record(duty), prepend=0) * sid.TICK / sid.LOOP
    assert sid.correlation_delay(duty, w, sid.LOOP) > 0.06        # wrong: contains the 104 ms time constant
    clean = np.diff(sid.angle(dict(sid.TRUE, delay=0.0), duty), prepend=0) / sid.LOOP
    assert sid.correlation_delay(clean, w, sid.LOOP) == pytest.approx(0.034, abs=0.002)


def test_actuator_delay_reproduces_the_identified_latency():
    m = sid.delayed_model(sid.TRUE)
    d, duty, out = mujoco.MjData(m), sid.staircase(), []
    for u in duty:
        d.ctrl[0] = u
        mujoco.mj_step(m, d, round(sid.LOOP / m.opt.timestep))
        out.append(d.qpos[0])
    assert np.abs(np.array(out) - sid.angle(sid.TRUE, duty)).max() < 1e-9


def test_allan_white_noise_slope_and_fit():
    dt, white, walk = 0.01, 1.5e-4, 3e-5
    tau, sigma = sid.allan(white / math.sqrt(dt) * np.random.default_rng(0).standard_normal(200_000), dt)
    k = tau < 2
    assert sigma[k] * np.sqrt(tau[k]) == pytest.approx(white, rel=0.03)
    found = [sid.fit_allan(*sid.allan(sid.imu_noise(360_000, dt, white, walk, np.random.default_rng(s)), dt))
             for s in range(6)]
    n, k = np.mean(found, 0)
    assert n == pytest.approx(white, rel=0.01) and k == pytest.approx(walk, rel=0.10)


def test_heading_random_walk_of_an_integrated_gyro():
    dt, white, walk, t = 0.01, 1.5e-4, 3e-5, 60
    ends = [np.sum(sid.imu_noise(round(t / dt), dt, white, walk, np.random.default_rng(s))) * dt for s in range(400)]
    assert np.std(ends) == pytest.approx(math.sqrt(white**2 * t + walk**2 * t**3 / 3), rel=0.1)


def test_noisy_imu_keeps_the_mean_and_adds_the_right_spread():
    imu = sid.NoisyImu(0.01, gyro=(1.5e-4, 0), accel=(2e-3, 0))
    out = np.array([np.concatenate(imu([0.1, 0, 0], [0, 0, 9.81])) for _ in range(5000)])
    assert out.mean(0) == pytest.approx([0.1, 0, 0, 0, 0, 9.81], abs=2e-3)
    assert out.std(0) == pytest.approx([1.5e-3] * 3 + [2e-2] * 3, rel=0.05)


def test_randomised_models_stay_physical_and_leave_the_nominal_alone():
    from mujoco_ros2_bridge_template import DEMO
    m0, rng = mujoco.MjModel.from_xml_string(DEMO), np.random.default_rng(0)
    mass0, seen = m0.body_mass.copy(), []
    for _ in range(20):
        m = sid.randomize(m0, rng)
        i = m.body_inertia[1:]
        assert (i > 0).all() and (2 * i.max(1) <= i.sum(1) + 1e-12).all()          # triangle inequality
        assert m.body_subtreemass[0] == pytest.approx(m.body_mass.sum())            # mj_setConst did its work
        seen.append(m.body_mass.sum())
    assert (m0.body_mass == mass0).all() and np.std(seen) > 0.01


def test_forgetting_setconst_changes_the_contact(capsys):
    sid.show_stale()
    a, b = (float(line.split("rests")[1].split()[0]) for line in capsys.readouterr().out.splitlines())
    assert b == pytest.approx(367, abs=1) and a > 5 * b


def test_gain_limit_formula():
    def grows(latency, kp):
        m = sid.heading_model(latency)
        m.dof_frictionloss[:] = 0
        d, y = mujoco.MjData(m), []
        d.qpos[0] = 1e-9                                                            # far from every limit
        while d.time < 8:
            d.ctrl[0] = -kp * d.qpos[0]
            mujoco.mj_step(m, d, 20)
            y.append(abs(d.qpos[0]))
        return max(y[-50:]) > max(y[50:100])
    for latency in (0.05, 0.12, 0.18):
        limit = sid.largest_stable_gain(latency)
        assert not grows(latency, 0.93 * limit) and grows(latency, 1.07 * limit)


def test_randomised_gain_survives_latency_that_breaks_the_ideal_one():
    gains, rng = np.arange(1, 13, 0.5), np.random.default_rng(3)
    ideal = sid.tune([sid.heading_model(0.0)], gains)
    robust = sid.tune([sid.heading_model(rng.uniform(0.02, 0.2)) for _ in range(6)], gains)
    assert robust < ideal / 2
    real = sid.heading_model(0.15)
    assert sid.heading_cost(real, robust)[0] < 0.3 * sid.heading_cost(real, ideal)[0]
