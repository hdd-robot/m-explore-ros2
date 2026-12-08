// C interface of explore_lite's frontier search, for the comparison with the
// Python clone of the paper (loaded with ctypes).
// Built by CMake as libexplore_capi (BUILD_TESTING), with hbug_capi.cpp.
#include <explore/frontier_search.h>

#include <algorithm>

#include "nav2_costmap_2d/cost_values.hpp"

extern "C" {

// cost: width x height cells, nav2 values, y upwards; out: 5 doubles per
// frontier (centroid x, centroid y, min_distance, cost, size), sorted by
// cost; returns the number of frontiers (at most max_out)
int explore_search(const unsigned char* cost, int width, int height, double resolution,
                   double origin_x, double origin_y, double robot_x, double robot_y,
                   double potential_scale, double gain_scale, double min_frontier_size,
                   double orientation_scale, double dir_x, double dir_y, double* out,
                   int max_out)
{
  nav2_costmap_2d::Costmap2D cm(width, height, resolution, origin_x, origin_y,
                                nav2_costmap_2d::NO_INFORMATION);
  std::copy(cost, cost + static_cast<size_t>(width) * height, cm.getCharMap());
  frontier_exploration::FrontierSearch fs(&cm, potential_scale, gain_scale,
                                          min_frontier_size, rclcpp::get_logger("capi"));
  fs.setOrientation(orientation_scale, dir_x, dir_y);
  geometry_msgs::msg::Point robot;
  robot.x = robot_x;
  robot.y = robot_y;
  const auto frontiers = fs.searchFrom(robot);
  int n = 0;
  for (const auto& f : frontiers) {
    if (n >= max_out) {
      break;
    }
    out[5 * n + 0] = f.centroid.x;
    out[5 * n + 1] = f.centroid.y;
    out[5 * n + 2] = f.min_distance;
    out[5 * n + 3] = f.cost;
    out[5 * n + 4] = f.size;
    ++n;
  }
  return n;
}
}
