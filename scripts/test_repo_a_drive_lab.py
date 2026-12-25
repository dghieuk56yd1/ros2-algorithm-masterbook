"""Tests for repo_a_drive_lab.py. The C++ part needs _references/ and g++, the twin also mujoco and xacro."""
import math
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest

import repo_a_drive_lab as a

HERE = Path(__file__).parent
CORE = HERE.parents[1] / "_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src"


def test_limit_of_the_code_never_acts():
    worst = max(max(map(abs, a.wheel_speeds(v, w))) for v in (-0.4, 0.4) for w in (-3, 3))
    assert worst == pytest.approx(13.35, abs=0.01) and worst < a.WHEEL_MAX


def test_scaling_keeps_the_curvature_and_clipping_does_not():
    v, w = a.scaled(0.4, 2.0, 10)
    assert v / w == pytest.approx(0.2)
    v, w = a.clipped(0.4, 2.0)
    assert v / w == pytest.approx(0.217, abs=1e-3)


def test_reversal_is_counted_with_the_wrong_sign():
    profile = [(0.4, 0, 2), (-0.4, 0, 2), (0, 0, 1)]
    err = {}
    for name, kw in (("code", {}), ("quad", {"encoder": a.Quadrature}), ("guard", {"guard": True}), ("ramp", {"ramp": a.RAMP})):
        true, odom, _ = a.drive(profile, **kw)
        err[name] = abs(odom[0] - true[0])
    assert 0.007 < err["code"] < 0.012
    assert max(err["quad"], err["guard"], err["ramp"]) < 0.001


def test_pursuit_margin_against_the_frequency_response():
    om, pm, dm = a.pursuit_margin(0.2, 0.3)
    k = 0.2 / 0.3
    s = 1j * om
    loop = (2 * k * s + 2 * k * k) / s ** 2
    assert abs(loop) == pytest.approx(1)
    assert math.pi + np.angle(loop) == pytest.approx(pm)
    assert dm == pytest.approx(0.78, abs=0.01)


def test_age_of_a_command_is_the_sum_of_half_periods():
    t = a.cmd_age((10, 20, 50, 50), 0.006, trials=40000)
    assert t.mean() == pytest.approx(0.05 + 0.025 + 0.01 + 0.01 + 0.006, abs=2e-3)
    assert t.max() < 0.196


@pytest.mark.skipif(shutil.which("g++") is None, reason="needs g++")
def test_slew_header(tmp_path):
    src = tmp_path / "t.cpp"
    src.write_text('#include "amr_slew.h"\n#include <cstdio>\nint main(){float x=0;for(int i=0;i<30;++i)x=amr::slew(x,0.4f,0.8f,0.02f);'
                   'float y=x;for(int i=0;i<10;++i)y=amr::slew(y,-0.4f,0.8f,0.02f);std::printf("%.4f %.4f",x,y);}')
    subprocess.run(["g++", "-std=c++11", "-Wall", "-Werror", f"-I{HERE}", str(src), "-o", str(tmp_path / "t")], check=True)
    assert subprocess.run([str(tmp_path / "t")], capture_output=True, text=True).stdout == "0.4000 0.2400"


@pytest.mark.skipif(not CORE.exists() or shutil.which("g++") is None, reason="needs _references/ and g++")
def test_limits_and_direction_match_the_firmware(tmp_path):
    src = tmp_path / "t.cpp"
    src.write_text("""
#include <cstdio>
#include <initializer_list>
#include "amr_diff_drive.h"
#include "amr_quadrature.h"
int main() {
  amr::DiffDriveKinematics k(0.055f, 0.223f);
  for (float w : {1.0f, 2.0f, 3.0f}) {
    amr::BodyTwist t = k.toBodyTwist(amr::limitWheelSpeeds(k.toWheelSpeeds(0.4f, w), 10.0f));
    std::printf("%.6f %.6f\\n", t.linear, t.angular);
  }
  std::printf("%d %d %d\\n", amr::quad::directionFromCommand(-1, 1), amr::quad::directionFromCommand(0, -1),
              amr::quad::directionFromCommand(0, 1));
}""")
    subprocess.run(["g++", "-std=c++17", f"-I{CORE}", str(src), str(CORE / "amr_diff_drive.cpp"), "-o", str(tmp_path / "t")],
                   check=True)
    lines = subprocess.run([str(tmp_path / "t")], capture_output=True, text=True).stdout.split("\n")
    for line, w in zip(lines, (1.0, 2.0, 3.0)):
        assert np.allclose([float(x) for x in line.split()], a.scaled(0.4, w, 10.0), atol=1e-5)
    assert lines[3] == "-1 -1 1"


@pytest.mark.skipif(not CORE.exists(), reason="needs _references/")
def test_twin_slips_without_a_ramp():
    pytest.importorskip("mujoco")
    pytest.importorskip("xacro")
    urdf = a.urdf_of_repo()
    mass, _, load, limit, _ = a.traction(urdf)
    assert 0.4 < load / (mass * 9.81) < 0.6 and 3.5 < limit < 5
    profile = [(0.4, 0, 2), (-0.4, 0, 2), (0, 0, 1.5)]
    true, odom = a.drive_mujoco(urdf, profile)
    assert abs(true[0] - odom[0]) > 0.04
    true, odom = a.drive_mujoco(urdf, profile, ramp=a.RAMP)
    assert abs(true[0] - odom[0]) < 0.003
