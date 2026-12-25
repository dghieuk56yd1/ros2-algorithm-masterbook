#!/usr/bin/env python3
"""Measure how many messages survive the network, and how late they are.

    machine A:  python3 dds_probe.py talk   --kb 100 --hz 10 --count 100 [--reliable]
    machine B:  python3 dds_probe.py listen          --count 100         [--reliable]

The two clocks must agree (chrony) for the delay column to mean anything; the loss column does not
need them. No robot is involved: the topic is /dds_probe.
"""
import argparse
import statistics
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import UInt8MultiArray


def summary(received, count):
    """received: {sequence number: delay in seconds} -> one line of text."""
    if not received:
        return f"received 0/{count}"
    delays = sorted(1000 * d for d in received.values())
    p95 = delays[min(len(delays) - 1, int(0.95 * len(delays)))]
    return (f"received {len(received)}/{count} ({100 * len(received) / count:.0f} %), "
            f"delay median {statistics.median(delays):.1f} ms, p95 {p95:.1f} ms")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=["talk", "listen"])
    p.add_argument("--kb", type=float, default=100)
    p.add_argument("--hz", type=float, default=10)
    p.add_argument("--count", type=int, default=100)
    p.add_argument("--reliable", action="store_true")
    p.add_argument("--timeout", type=float, default=20)
    a = p.parse_args()
    rclpy.init()
    node = rclpy.create_node("dds_probe_" + a.mode)
    qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE if a.reliable else ReliabilityPolicy.BEST_EFFORT)
    if a.mode == "talk":
        pub = node.create_publisher(UInt8MultiArray, "dds_probe", qos)
        end = time.time() + a.timeout
        while pub.get_subscription_count() == 0 and time.time() < end:
            time.sleep(0.05)
        time.sleep(1.0)                                       # let the reverse discovery finish too
        body = bytes(int(a.kb * 1000))
        for i in range(a.count):
            msg = UInt8MultiArray()
            msg.data = i.to_bytes(4, "little") + time.time_ns().to_bytes(8, "little") + body
            pub.publish(msg)
            time.sleep(1 / a.hz)
        time.sleep(2.0)                                       # time for the last retransmissions
    else:
        got = {}

        def on_msg(msg):
            data = bytes(msg.data[:12])
            got[int.from_bytes(data[:4], "little")] = (time.time_ns() - int.from_bytes(data[4:], "little")) / 1e9

        node.create_subscription(UInt8MultiArray, "dds_probe", on_msg, qos)
        end = time.time() + a.timeout
        while time.time() < end and len(got) < a.count:
            rclpy.spin_once(node, timeout_sec=0.1)
        print(summary(got, a.count))
    rclpy.shutdown()


if __name__ == "__main__":
    main()
