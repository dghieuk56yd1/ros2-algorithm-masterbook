// Moves a cube from one place on the table to another, around a wall.   ros2 launch my_arm_tasks pick_place.launch.py
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

#include "my_arm_tasks/arm.hpp"

using moveit::planning_interface::MoveGroupInterface;
using moveit::planning_interface::PlanningSceneInterface;

namespace
{
constexpr double kCube = 0.030, kAbove = 0.050;  // m: side of the cube, height from which it is approached
constexpr double kFree = 0.3, kNear = 0.1;  // part of the greatest speed: in free space, and close to the cube

struct Place {double x, y;};

// --8<-- [start:box]
moveit_msgs::msg::CollisionObject box(const std::string & id, std::vector<double> size, double x, double y, double z, double yaw = 0.0)
{
  moveit_msgs::msg::CollisionObject object;
  object.header.frame_id = "world";
  object.id = id;
  object.operation = object.ADD;
  shape_msgs::msg::SolidPrimitive shape;
  shape.type = shape.BOX;
  shape.dimensions.assign(size.begin(), size.end());
  object.primitives.push_back(shape);
  object.pose.position.x = x; object.pose.position.y = y; object.pose.position.z = z;
  object.pose.orientation.z = std::sin(yaw / 2); object.pose.orientation.w = std::cos(yaw / 2);
  return object;
}
// --8<-- [end:box]
}  // namespace

class PickPlace
{
public:
  explicit PickPlace(const rclcpp::Node::SharedPtr & node)
  : log_(node->get_logger()), arm_(node, "arm"), hand_(node, "gripper")
  {
    arm_.setMaxVelocityScalingFactor(kFree);
    arm_.setMaxAccelerationScalingFactor(kFree);
    arm_.setPlanningTime(2.0);
    arm_.setNumPlanningAttempts(4);
  }

  // --8<-- [start:world]
  /// The table, a wall in the way, and the cube.
  /// MoveIt only avoids what it has been told about.
  void furnish(const Place & cube)
  {
    scene_.applyCollisionObjects({
      // its top is 2 mm under the base, or the arm starts in collision
      box("table", {0.70, 0.70, 0.02}, 0.0, 0.0, -0.012),
      box("wall", {0.20, 0.02, 0.10}, 0.21, -0.06, 0.05),
      box("cube", {kCube, kCube, kCube}, cube.x, cube.y, kCube / 2,
        std::atan2(cube.y, cube.x))});
  }
  // --8<-- [end:world]

  // --8<-- [start:above]
  /// Tool pointing straight down, `height` m above the middle of a cube that stands there.
  /// MoveIt finds the way, our formula the angles.
  bool above(const Place & p, double height)
  {
    const auto q = my_arm::reach(p.x, p.y, kCube / 2 + height);
    if (!q) {
      RCLCPP_ERROR(log_, "(%.3f, %.3f) is out of reach", p.x, p.y);
      return false;
    }
    arm_.setJointValueTarget(std::vector<double>(q->begin(), q->end()));
    return go(arm_);
  }
  // --8<-- [end:above]

  // --8<-- [start:straight]
  /// Straight up (+) or down (-) by dz, without turning the hand.
  bool straight(double dz)
  {
    auto pose = arm_.getCurrentPose().pose;
    pose.position.z += dz;
    moveit_msgs::msg::RobotTrajectory path;
    const double done = arm_.computeCartesianPath({pose}, 0.005, 0.0, path);
    if (done < 0.99) {
      RCLCPP_ERROR(log_, "only %.0f %% of the straight line is possible", 100 * done);
      return false;
    }
    retime(path, kNear);
    return arm_.execute(path) == moveit::core::MoveItErrorCode::SUCCESS;
  }
  // --8<-- [end:straight]

  // --8<-- [start:retime]
  /// computeCartesianPath always returns a path at full speed,
  /// whatever setMaxVelocityScalingFactor said. This slows it down.
  void retime(moveit_msgs::msg::RobotTrajectory & path, double part)
  {
    robot_trajectory::RobotTrajectory points(arm_.getRobotModel(), arm_.getName());
    points.setRobotTrajectoryMsg(*arm_.getCurrentState(), path);
    trajectory_processing::TimeOptimalTrajectoryGeneration().computeTimeStamps(points, part, part);
    points.getRobotTrajectoryMsg(path);
  }
  // --8<-- [end:retime]

  bool fingers(double opening)  // m between the two fingers
  {
    hand_.setJointValueTarget("left_finger_joint", opening / 2);
    return go(hand_);
  }

  // --8<-- [start:sequence]
  bool move(const Place & from, const Place & to)
  {
    furnish(from);
    const bool picked = fingers(0.040) && above(from, kAbove) && straight(-kAbove);
    if (!picked) {return false;}
    // from now on the cube is part of the arm, and these three may touch it
    arm_.attachObject("cube", "palm", {"palm", "left_finger", "right_finger"});
    const bool placed = fingers(kCube) && straight(kAbove) &&
      above(to, kAbove) && straight(-kAbove) && fingers(0.040);
    arm_.detachObject("cube");
    return placed && straight(kAbove);
  }
  // --8<-- [end:sequence]

  bool ready()
  {
    arm_.setNamedTarget("ready");
    return go(arm_);
  }

  Place cube()
  {
    const auto p = scene_.getObjects({"cube"})["cube"].pose.position;
    return {p.x, p.y};
  }

private:
  // --8<-- [start:go]
  /// Plan, then execute. Random planners fail now and then:
  /// ask three times before giving up.
  bool go(MoveGroupInterface & group)
  {
    for (int i = 0; i < 3; ++i) {
      MoveGroupInterface::Plan plan;
      if (group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS &&
        group.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS)
      {
        return true;
      }
      RCLCPP_WARN(log_, "attempt %d failed", i + 1);
    }
    return false;
  }
  // --8<-- [end:go]

  rclcpp::Logger log_;
  MoveGroupInterface arm_, hand_;
  PlanningSceneInterface scene_;
};

// --8<-- [start:main]
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<rclcpp::Node>("pick_place", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  std::thread spinner([node]() {rclcpp::spin(node);});  // MoveGroupInterface waits for messages: someone has to deliver them

  const Place left{0.20, 0.05}, right{0.10, -0.18};
  const int rounds = node->get_parameter_or("rounds", 1);
  int good = 0;
  {
    PickPlace robot(node);
    for (int i = 0; i < rounds; ++i) {
      const Place from = i % 2 ? right : left, to = i % 2 ? left : right;
      const bool moved = robot.ready() && robot.move(from, to) && robot.ready();
      const Place at = robot.cube();
      const double off = std::hypot(at.x - to.x, at.y - to.y);
      const bool ok = moved && off < 0.002;  // every move may succeed with an empty hand: look at the cube
      RCLCPP_INFO(node->get_logger(), "round %d: %s, the cube is at (%.3f, %.3f), %.1f mm off", i + 1, ok ? "done" : "FAILED",
        at.x, at.y, 1000 * off);
      good += ok;
    }
    RCLCPP_INFO(node->get_logger(), "%d of %d", good, rounds);
  }
  rclcpp::shutdown();
  spinner.join();
  return good == rounds ? 0 : 1;
}
// --8<-- [end:main]
