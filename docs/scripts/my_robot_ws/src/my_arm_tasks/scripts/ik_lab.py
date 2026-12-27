#!/usr/bin/env python3
"""How often does /compute_ik answer for a 5-joint arm?  ros2 run my_arm_tasks ik_lab.py   (needs moveit.launch.py)"""
import math
import random
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import GetPositionFK, GetPositionIK
from rclpy.node import Node

JOINTS = [f"joint{i}" for i in range(1, 6)]
LOWER, UPPER = [-1.449, -1.620, -0.550, -1.396, -0.611], [1.518, 1.220, 1.550, 1.571, 1.571]
READY = [0.0, 0.0, 1.38, 0.0, 1.45]


class Lab(Node):
    def __init__(self):
        super().__init__("ik_lab")
        self.ik, self.fk = self.create_client(GetPositionIK, "/compute_ik"), self.create_client(GetPositionFK, "/compute_fk")
        self.ik.wait_for_service(), self.fk.wait_for_service()

    def ask(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def where(self, angles):
        """Pose of tool0 for five joint angles, asked from MoveIt."""
        request = GetPositionFK.Request(fk_link_names=["tool0"])
        request.header.frame_id = "base"
        request.robot_state.joint_state.name, request.robot_state.joint_state.position = JOINTS, angles
        return self.ask(self.fk, request).pose_stamped[0]

    def solve(self, pose: PoseStamped):
        request = GetPositionIK.Request()
        r = request.ik_request
        r.group_name, r.pose_stamped, r.avoid_collisions = "arm", pose, True
        r.robot_state.joint_state.name, r.robot_state.joint_state.position = JOINTS, READY
        r.timeout.nanosec = 50_000_000
        answer = self.ask(self.ik, request)
        if answer.error_code.val != 1:
            return None
        found = dict(zip(answer.solution.joint_state.name, answer.solution.joint_state.position))
        return [found[j] for j in JOINTS]

    def trial(self, name, poses):
        ok, far, turned, spent = 0, 0.0, 0.0, 0.0
        for pose in poses:
            start = time.perf_counter()
            answer = self.solve(pose)
            spent += time.perf_counter() - start
            if answer is None:
                continue
            ok += 1
            a, b = pose.pose, self.where(answer).pose
            far = max(far, math.dist((a.position.x, a.position.y, a.position.z), (b.position.x, b.position.y, b.position.z)))
            dot = abs(sum(getattr(a.orientation, k) * getattr(b.orientation, k) for k in "xyzw"))
            turned = max(turned, 2 * math.acos(min(1.0, dot)))
        print(f"{name:44s} {ok:3d}/{len(poses)}   {1000 * far:6.2f} mm  {math.degrees(turned):6.1f} deg  {1000 * spent / len(poses):5.1f} ms")


def main():
    rclpy.init()
    lab = Lab()
    random.seed(1)
    inside = [[random.uniform(a + 0.05, b - 0.05) for a, b in zip(LOWER, UPPER)] for _ in range(100)]
    print(f"{'asked for':44s} solved   worst distance  worst turn  mean time")
    reachable = [lab.where(q) for q in inside]
    lab.trial("the pose of a random posture of the arm", reachable)
    tilted = [lab.where(q) for q in inside]
    for pose in tilted:                                                  # the same places, the hand turned 10 degrees about x of base
        o, s, c = pose.pose.orientation, math.sin(math.radians(5)), math.cos(math.radians(5))
        o.x, o.y, o.z, o.w = c * o.x + s * o.w, c * o.y - s * o.z, c * o.z + s * o.y, c * o.w - s * o.x
    lab.trial("the same places, the hand turned 10 deg", tilted)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
