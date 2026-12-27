// Chapter 9: when does laser_geometry (ROS 2 Humble) correct motion distortion?
//
// The base spins at 0.4 rad/s, the laser sits at x = 0.128 m and every ray reads 3 m. The program
// projects one 4.8 Hz scan with time_increment = 0 or T/N, into laser_frame or into odom.
//
// Build in a sourced Humble environment (P = /opt/ros/humble, or $CONDA_PREFIX with RoboStack):
//   INC=$(for p in $(ls $P/share/ament_index/resource_index/packages); do
//           [ -d $P/include/$p ] && echo -I$P/include/$p; done)
//   ${CXX:-g++} -std=c++17 docs/scripts/lidar_laser_geometry.cpp -o /tmp/lg $INC -I$P/include/eigen3
//       -I/usr/include/eigen3 -L$P/lib -Wl,-rpath,$P/lib -Wl,--allow-shlib-undefined
//       -llaser_geometry -ltf2 -lrclcpp -lrcutils
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include <laser_geometry/laser_geometry.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/buffer_core.h>

int main() {
  constexpr int kRays = 360;
  constexpr double kW = 0.4, kT = 1 / 4.8, kMountX = 0.128, kRange = 3.0;
  constexpr int64_t kStart = 1000000000LL;

  tf2::BufferCore tf(tf2::durationFromSec(10));
  auto add = [&](const char* parent, const char* child, double x, double yaw, double t, bool fixed) {
    const int64_t ns = kStart + static_cast<int64_t>(t * 1e9);
    geometry_msgs::msg::TransformStamped m;
    m.header.frame_id = parent;
    m.child_frame_id = child;
    m.header.stamp.sec = static_cast<int32_t>(ns / 1000000000LL);
    m.header.stamp.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
    m.transform.translation.x = x;
    m.transform.rotation.z = std::sin(yaw / 2);
    m.transform.rotation.w = std::cos(yaw / 2);
    tf.setTransform(m, "test", fixed);
  };
  add("base_footprint", "laser_frame", kMountX, 0, 0, true);
  for (int k = -10; k <= 30; ++k) add("odom", "base_footprint", 0, kW * k * 0.01, k * 0.01, false);

  laser_geometry::LaserProjection projection;
  for (double time_increment : {0.0, kT / kRays}) {
    for (std::string target : {"laser_frame", "odom"}) {
      sensor_msgs::msg::LaserScan scan;
      scan.header.frame_id = "laser_frame";
      scan.header.stamp.sec = 1;
      scan.angle_increment = 2 * M_PI / kRays;
      scan.angle_max = 2 * M_PI * (kRays - 1) / kRays;
      scan.time_increment = time_increment;
      scan.scan_time = kT;
      scan.range_min = 0.12;
      scan.range_max = 8.0;
      scan.ranges.assign(kRays, kRange);
      sensor_msgs::msg::PointCloud2 cloud;
      projection.transformLaserScanToPointCloud(target, scan, cloud, tf);

      sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y");
      const double offset = target == "odom" ? kMountX : 0.0;      // odom = base at the first ray
      double shift = 0, error = 0;
      for (int i = 0; i < kRays; ++i, ++x, ++y) {
        const double a = 2 * M_PI * i / kRays, th = kW * kT * i / kRays;
        const double px = kRange * std::cos(a) + offset, py = kRange * std::sin(a);
        shift = std::max(shift, std::hypot(*x - px, *y - py));
        error = std::max(error, std::hypot(*x - (std::cos(th) * px - std::sin(th) * py),
                                           *y - (std::sin(th) * px + std::cos(th) * py)));
      }
      std::printf("target %-11s time_increment %.3f ms: moved by the library %6.2f mm", target.c_str(),
                  time_increment * 1e3, shift * 1e3);
      if (target == "odom") std::printf(", error against the true points %6.2f mm", error * 1e3);
      std::printf("\n");
    }
  }
}
