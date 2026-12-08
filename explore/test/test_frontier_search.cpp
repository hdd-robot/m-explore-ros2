// The frontier cost with orientation_scale: a frontier ahead of the reference
// direction is cheaper than the same frontier behind.
#include <explore/frontier_search.h>
#include <gtest/gtest.h>

#include "nav2_costmap_2d/cost_values.hpp"

namespace
{
// A corridor 21 cells long, 5 wide, unknown at both ends; robot in the middle.
std::vector<frontier_exploration::Frontier> search(double scale, double dir_x, double dir_y)
{
  nav2_costmap_2d::Costmap2D cm(21, 5, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  for (unsigned y = 0; y < 5; ++y) {
    cm.setCost(0, y, nav2_costmap_2d::NO_INFORMATION);
    cm.setCost(20, y, nav2_costmap_2d::NO_INFORMATION);
  }
  frontier_exploration::FrontierSearch fs(&cm, 1.0, 1.0, 0.0,
                                          rclcpp::get_logger("test"));
  fs.setOrientation(scale, dir_x, dir_y);
  geometry_msgs::msg::Point robot;
  cm.mapToWorld(10, 2, robot.x, robot.y);
  return fs.searchFrom(robot);
}
}  // namespace

TEST(FrontierSearch, OrientationScaleFavoursTheFrontierAhead)
{
  const auto none = search(0.0, 1.0, 0.0);
  ASSERT_EQ(none.size(), 2u);
  // without the orientation term the two ends cost about the same
  EXPECT_NEAR(none[0].cost, none[1].cost, 0.2);

  for (const double dx : {1.0, -1.0}) {
    const auto f = search(2.0, dx, 0.0);
    ASSERT_EQ(f.size(), 2u);
    // the cheapest frontier is the one ahead, and the other pays about 2 * 2
    EXPECT_GT(f[0].centroid.x * dx, 1.0 * dx);
    EXPECT_NEAR(f[1].cost - f[0].cost, 4.0, 0.3);
  }
}
