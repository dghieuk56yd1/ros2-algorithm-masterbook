#!/usr/bin/env python3
"""Talks to move_group with plain services: IK, a box in the planning scene, a plan around it, touching allowed.

    sudo apt install ros-humble-moveit ros-humble-moveit-resources-panda-moveit-config
    ros2 launch moveit_resources_panda_moveit_config demo.launch.py        # terminal 1
    python3 docs/scripts/moveit_scene_lab.py                               # terminal 2
"""
import time

import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import (AllowedCollisionEntry, CollisionObject, Constraints, JointConstraint, MoveItErrorCodes,
                             PlanningScene, PlanningSceneComponents, RobotState)
from moveit_msgs.srv import ApplyPlanningScene, GetMotionPlan, GetPlanningScene, GetPositionIK, GetStateValidity
from shape_msgs.msg import SolidPrimitive

ARM = [f"panda_joint{i}" for i in range(1, 8)]
READY = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
CODES = {v: k for k, v in vars(MoveItErrorCodes).items() if isinstance(v, int) and k.isupper()}


class Lab:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node("moveit_scene_lab")
        self.clients = {}

    def call(self, kind, name, request):
        client = self.clients.setdefault(name, self.node.create_client(kind, name))
        if not client.wait_for_service(timeout_sec=20.0):
            raise SystemExit(f"{name} is not there: is move_group running?")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=30.0)
        return future.result()

    # --8<-- [start:ik]
    def ik(self, x, y, z, avoid=True):
        """Joint angles that put the hand at x, y, z [m], fingers down. None when there is no answer."""
        ask = GetPositionIK.Request()
        ask.ik_request.group_name, ask.ik_request.avoid_collisions = "panda_arm", avoid
        ask.ik_request.robot_state = state(READY)           # where the search starts
        goal = PoseStamped()
        goal.header.frame_id = "panda_link0"
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = x, y, z
        goal.pose.orientation.x, goal.pose.orientation.w = 1.0, 0.0     # half a turn about x: fingers down
        ask.ik_request.pose_stamped = goal
        ask.ik_request.timeout.nanosec = 100_000_000
        answer = self.call(GetPositionIK, "/compute_ik", ask)
        if answer.error_code.val != 1:
            print(f"IK at ({x}, {y}, {z}): {CODES[answer.error_code.val]}")
            return None
        joints = dict(zip(answer.solution.joint_state.name, answer.solution.joint_state.position))
        return [joints[j] for j in ARM]
    # --8<-- [end:ik]

    # --8<-- [start:box]
    def box(self, name, size, x, y, z):
        """Tells move_group that a box stands in the world."""
        thing = CollisionObject(id=name, operation=CollisionObject.ADD)
        thing.header.frame_id = "panda_link0"
        where = Pose()
        where.position.x, where.position.y, where.position.z, where.orientation.w = x, y, z, 1.0
        thing.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size))]
        thing.primitive_poses = [where]
        change = PlanningScene(is_diff=True)                # only what is new
        change.world.collision_objects = [thing]
        return self.call(ApplyPlanningScene, "/apply_planning_scene", ApplyPlanningScene.Request(scene=change)).success
    # --8<-- [end:box]

    # --8<-- [start:plan]
    def plan(self, start, goal, planner="RRTConnectkConfigDefault", seconds=5.0):
        ask = GetMotionPlan.Request()
        r = ask.motion_plan_request
        r.group_name, r.planner_id, r.start_state = "panda_arm", planner, state(start)
        r.allowed_planning_time, r.num_planning_attempts = seconds, 1
        r.max_velocity_scaling_factor = r.max_acceleration_scaling_factor = 0.3
        r.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=j, position=q, tolerance_above=0.001, tolerance_below=0.001, weight=1.0)
            for j, q in zip(ARM, goal)])]
        return self.call(GetMotionPlan, "/plan_kinematic_path", ask).motion_plan_response
    # --8<-- [end:plan]

    # --8<-- [start:valid]
    def contacts(self, joints):
        """Pairs of bodies that touch in this pose."""
        answer = self.call(GetStateValidity, "/check_state_validity",
                           GetStateValidity.Request(robot_state=state(joints), group_name="panda_arm"))
        return sorted({tuple(sorted((c.contact_body_1, c.contact_body_2))) for c in answer.contacts})

    def allow(self, link, thing):
        """Allows one pair to touch: a row and a column of the allowed collision matrix."""
        need = PlanningSceneComponents(components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX)
        acm = self.call(GetPlanningScene, "/get_planning_scene",
                        GetPlanningScene.Request(components=need)).scene.allowed_collision_matrix
        if thing not in acm.entry_names:
            acm.entry_names.append(thing)
            for row in acm.entry_values:
                row.enabled.append(False)
            acm.entry_values.append(AllowedCollisionEntry(enabled=[False] * len(acm.entry_names)))
        a, b = acm.entry_names.index(link), acm.entry_names.index(thing)
        acm.entry_values[a].enabled[b] = acm.entry_values[b].enabled[a] = True
        change = PlanningScene(is_diff=True, allowed_collision_matrix=acm)
        self.call(ApplyPlanningScene, "/apply_planning_scene", ApplyPlanningScene.Request(scene=change))
    # --8<-- [end:valid]


def state(joints):
    s = RobotState(is_diff=True)
    s.joint_state.name, s.joint_state.position = list(ARM), [float(q) for q in joints]
    return s


def report(label, answer, took):
    points = answer.trajectory.joint_trajectory.points
    length = sum(sum((a - b) ** 2 for a, b in zip(p.positions, q.positions)) ** 0.5 for p, q in zip(points, points[1:]))
    end = points[-1].time_from_start if points else None
    more = f", {len(points)} points, {length:.2f} rad, {end.sec + end.nanosec / 1e9:.2f} s of motion" if points else ""
    print(f"{label:28} {CODES[answer.error_code.val]}, {1000 * answer.planning_time:.0f} ms{more}")


def main():
    lab = Lab()
    left, right = lab.ik(0.45, 0.35, 0.30), lab.ik(0.45, -0.35, 0.30)
    print("IK left ", [round(q, 2) for q in left])
    print("IK right", [round(q, 2) for q in right])
    lab.ik(1.2, 0.0, 0.30)
    for name in ("RRTConnectkConfigDefault", "RRTstarkConfigDefault"):
        t = time.time()
        report("empty, " + name[:-14], lab.plan(left, right, name), time.time() - t)
    lab.box("wall", (0.30, 0.04, 0.75), 0.50, 0.0, 0.375)
    for i in range(5):
        report(f"wall, RRTConnect, run {i + 1}", lab.plan(left, right), 0)
    lab.box("cube", (0.05, 0.05, 0.05), 0.45, 0.35, 0.195)
    print("hand on the cube:", lab.contacts(left))
    for link in ("panda_hand", "panda_leftfinger", "panda_rightfinger"):
        lab.allow(link, "cube")
    print("after allowing it:", lab.contacts(left))
    lab.node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
