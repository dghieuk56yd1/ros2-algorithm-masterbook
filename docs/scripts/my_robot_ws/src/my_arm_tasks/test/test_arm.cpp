#include <gtest/gtest.h>
#include "my_arm_tasks/arm.hpp"

namespace
{
/// Forward kinematics in the plane of the arm (joint 4 at zero): x, y, z of the tool.
std::array<double, 3> tool(const my_arm::Joints & q)
{
  const double a = q[1], b = a + q[2], c = b + q[4];
  const double r = my_arm::kUpper * std::sin(a) + my_arm::kFore * std::sin(b) + my_arm::kTool * std::sin(c);
  return {r * std::cos(q[0]), r * std::sin(q[0]),
    my_arm::kShoulder + my_arm::kUpper * std::cos(a) + my_arm::kFore * std::cos(b) + my_arm::kTool * std::cos(c)};
}
}  // namespace

TEST(Reach, puts_the_tool_where_it_was_asked)
{
  int reached = 0;
  for (double x = -0.30; x <= 0.301; x += 0.02) {
    for (double y = -0.30; y <= 0.301; y += 0.02) {
      if (const auto q = my_arm::reach(x, y, 0.02)) {
        const auto p = tool(*q);
        EXPECT_NEAR(p[0], x, 1e-9); EXPECT_NEAR(p[1], y, 1e-9); EXPECT_NEAR(p[2], 0.02, 1e-9);
        EXPECT_NEAR((*q)[1] + (*q)[2] + (*q)[4], M_PI, 1e-9);                             // straight down
        ++reached;
      }
    }
  }
  EXPECT_GT(reached, 50);
}

TEST(Reach, says_no_when_it_is_too_far_too_close_or_past_a_limit)
{
  EXPECT_FALSE(my_arm::reach(0.40, 0.0, 0.02));
  EXPECT_FALSE(my_arm::reach(0.10, 0.0, 0.02));                                           // the elbow would have to pass 1.55 rad
  EXPECT_FALSE(my_arm::reach(-0.20, 0.0, 0.02));                                          // behind the base: joint 1 stops at 87 degrees
}

TEST(Servo, command_and_reading_are_each_others_inverse)
{
  const my_arm::Servo s{1500, 637, -1, 0.10, 600, 2400};
  EXPECT_DOUBLE_EQ(s.command(0.10), 1500);                                                // centred: the joint really is at 0.10 rad
  EXPECT_NEAR(s.command(0.60), 1181.5, 1e-9);                                             // turns the other way
  for (double a : {-1.2, 0.0, 0.7}) {EXPECT_NEAR(s.angle(s.command(a)), a, 1e-12);}
  EXPECT_EQ(s.command(9.0), 600);                                                         // never beyond what the frame can bear
}
