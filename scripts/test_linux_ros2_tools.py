"""Tests for the shell scripts, DDS profiles, udev rules and training nodes of docs/01_linux... and docs/02_ros2_cli..."""
import os
import re
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
RUN = HERE / "run_robot.sh"


def env(tmp_path):
    return {**os.environ, "LOCK_FILE": str(tmp_path / "lock"), "LOG_DIR": str(tmp_path / "logs")}


def running(marker):
    return subprocess.run(["pgrep", "-f", marker], capture_output=True, text=True).stdout.split()


@pytest.mark.parametrize("name", ["run_robot.sh", "ros_env.sh"])
def test_bash_syntax(name):
    assert subprocess.run(["bash", "-n", str(HERE / name)]).returncode == 0


def test_first_exit_stops_the_others_and_keeps_the_status(tmp_path):
    t0 = time.monotonic()
    p = subprocess.run([str(RUN), "sleep 3141.1", "bash -c 'sleep 0.5; exit 3'"], env=env(tmp_path), capture_output=True, text=True)
    assert p.returncode == 3 and time.monotonic() - t0 < 5
    assert not running("^sleep 3141.1")


@pytest.mark.parametrize("sig, status", [(signal.SIGTERM, 143), (signal.SIGINT, 130)])
def test_signal_stops_grandchildren(tmp_path, sig, status):
    p = subprocess.Popen([str(RUN), "bash -c 'sleep 3141.2 & wait'"], env=env(tmp_path), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(0.7)
    assert running("^sleep 3141.2")
    p.send_signal(sig)
    assert p.wait(timeout=8) == status and not running("^sleep 3141.2")


def test_second_copy_is_refused(tmp_path):
    first = subprocess.Popen([str(RUN), "sleep 3141.3"], env=env(tmp_path), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(0.5)
    second = subprocess.run([str(RUN), "true"], env=env(tmp_path), capture_output=True, text=True)
    first.terminate()
    first.wait(timeout=8)
    assert second.returncode == 1 and "already running" in second.stderr


def test_ros_env_reports_a_missing_distro():
    p = subprocess.run(["bash", "-c", f"set -u; export ROS_DISTRO=not_a_distro; source {HERE}/ros_env.sh"], capture_output=True, text=True)
    assert p.returncode == 1 and "not installed" in p.stderr


@pytest.mark.skipif(not Path("/opt/ros/humble/setup.bash").exists(), reason="needs ROS 2 Humble in /opt/ros")
def test_ros_env_keeps_nounset():
    clean = {"HOME": os.environ["HOME"], "PATH": "/usr/bin:/bin"}
    p = subprocess.run(["bash", "-c", f"set -eu; source {HERE}/ros_env.sh /no/ws; echo $ROS_DOMAIN_ID; echo $NOT_SET"], capture_output=True, text=True, env=clean)
    assert p.stdout.strip() == "14" and p.returncode != 0 and "NOT_SET" in p.stderr


def test_dds_profiles():
    ns = {"c": "https://cdds.io/config", "f": "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"}
    cyclone, fast = ET.parse(HERE / "cyclonedds_wifi.xml"), ET.parse(HERE / "fastdds_wifi.xml")
    assert int(cyclone.find(".//c:MaxMessageSize", ns).text[:-1]) <= 1472       # MTU 1500 - IP 20 - UDP 8
    assert int(fast.find(".//f:maxMessageSize", ns).text) <= 1472
    assert [p.get("Address") for p in cyclone.findall(".//c:Peer", ns)][1:] == [a.text for a in fast.findall(".//f:address", ns)][2:]


def test_udev_rules_use_the_right_operators():
    rules = [r for r in (HERE / "99-robot-serial.rules").read_text().splitlines() if r and not r.startswith("#")]
    assert len(rules) == 2
    for rule in rules:
        for item in rule.split(", "):
            key, op = re.fullmatch(r'([A-Z]+)(?:\{\w+\})?(==|\+=|=)"[^"]+"', item).groups()
            assert (op == "==") == (key in {"SUBSYSTEM", "KERNELS", "ATTRS"}), item


def test_fake_esp32_packet_is_accepted_by_repo_a():
    pytest.importorskip("rclpy")
    bridge = HERE.parents[1] / "_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge"
    if not bridge.exists():
        pytest.skip("needs _references/")
    sys.path[:0] = [str(HERE), str(bridge)]
    from amr_lidar_bridge.packet import decode
    from fake_esp32_base import scan_packet
    raw = scan_packet(7, 123, 0.0, 0.0, 0.0)
    packet = decode(raw)
    assert len(raw) == 1124 and packet.seq == 7 and packet.ros_time and packet.num_ranges == 360
    assert packet.ranges_mm[0] == 3872 and packet.ranges_mm[180] == 2128      # LiDAR sits 0.128 m ahead of the centre


def test_probe_summary():
    pytest.importorskip("rclpy")
    sys.path.insert(0, str(HERE))
    from dds_probe import summary
    assert summary({}, 10) == "received 0/10"
    assert summary({0: 0.001, 1: 0.003}, 4).startswith("received 2/4 (50 %), delay median 2.0 ms")


def test_two_robots_launch_names_and_ports():
    pytest.importorskip("launch_ros")
    from launch import LaunchContext
    from launch.launch_description_sources import get_launch_description_from_python_launch_file as load
    entities = load(str(HERE / "two_robots.launch.py")).entities
    context = LaunchContext()
    context.launch_configurations["names"] = "a,b,c"
    groups = entities[1].execute(context)
    includes = [e for g in groups for e in g.get_sub_entities() if type(e).__name__ == "IncludeLaunchDescription"]
    assert [dict(i.launch_arguments)["udp_port"] for i in includes] == ["8889", "8899", "8909"]
    assert dict(includes[1].launch_arguments)["frame_id"] == "b/laser_frame"


def test_service_stops_like_ctrl_c():
    unit = (HERE / "amr-bringup.service").read_text()
    assert "KillSignal=SIGINT" in unit and "exec ros2 launch" in unit and "User=root" not in unit
