/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, Robert Bosch LLC.
 *  Copyright (c) 2015-2016, Jiri Horner.
 *  Copyright (c) 2021, Carlos Alvarez, Juan Galvis.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the Jiri Horner nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 *********************************************************************/

#include <explore/explore.h>

#include <thread>

#include "nav2_costmap_2d/cost_values.hpp"

namespace frontier_exploration
{
// defined in costmap_tools.h, which defines its functions without inline and
// can therefore be included in one translation unit only (frontier_search.cpp)
bool nearestCell(unsigned int& result, unsigned int start, unsigned char val,
                 const nav2_costmap_2d::Costmap2D& costmap);
}  // namespace frontier_exploration

inline static bool same_point(const geometry_msgs::msg::Point& one,
                              const geometry_msgs::msg::Point& two)
{
  double dx = one.x - two.x;
  double dy = one.y - two.y;
  double dist = sqrt(dx * dx + dy * dy);
  return dist < 0.01;
}

namespace explore
{
Explore::Explore()
  : Node("explore_node")
  , logger_(this->get_logger())
  , tf_buffer_(this->get_clock())
  , tf_listener_(tf_buffer_)
  , costmap_client_(*this, &tf_buffer_)
  , prev_distance_(0)
  , last_markers_count_(0)
{
  double timeout;
  double min_frontier_size;
  this->declare_parameter<float>("planner_frequency", 1.0);
  this->declare_parameter<float>("progress_timeout", 30.0);
  this->declare_parameter<bool>("visualize", false);
  this->declare_parameter<float>("potential_scale", 1e-3);
  this->declare_parameter<float>("orientation_scale", 0.0);
  this->declare_parameter<std::string>("orientation_reference", "robot");
  this->declare_parameter<double>("orientation_heading", 0.0);
  this->declare_parameter<float>("gain_scale", 1.0);
  this->declare_parameter<float>("min_frontier_size", 0.5);
  this->declare_parameter<bool>("return_to_init", false);
  this->declare_parameter<bool>("blacklist_reached", false);
  this->declare_parameter<std::string>("strategy", "explore_lite");
  this->declare_parameter<std::string>("hbug_task", "heading");
  this->declare_parameter<double>("hbug_heading", 0.0);
  this->declare_parameter<double>("hbug_side_angle", 90.0);
  this->declare_parameter<double>("hbug_cone", 0.0);
  this->declare_parameter<bool>("hbug_inconsistency", true);
  this->declare_parameter<double>("hbug_clearance", 0.0);
  this->declare_parameter<double>("hbug_dead_radius", 0.0);
  this->declare_parameter<double>("hbug_goal_pullback", 0.0);
  this->declare_parameter<double>("hbug_min_unknown_area", 0.0);
  this->declare_parameter<double>("hbug_min_unknown_depth", 0.0);
  this->declare_parameter<double>("hbug_goal_range", 0.0);
  this->declare_parameter<double>("hbug_goal_unknown_margin", 0.0);

  this->get_parameter("planner_frequency", planner_frequency_);
  this->get_parameter("progress_timeout", timeout);
  this->get_parameter("visualize", visualize_);
  this->get_parameter("potential_scale", potential_scale_);
  this->get_parameter("orientation_scale", orientation_scale_);
  this->get_parameter("orientation_reference", orientation_reference_);
  this->get_parameter("orientation_heading", orientation_heading_);
  if (orientation_reference_ != "robot" && orientation_reference_ != "heading") {
    RCLCPP_ERROR(logger_, "Unknown orientation_reference '%s', using 'robot'",
                 orientation_reference_.c_str());
    orientation_reference_ = "robot";
  }
  this->get_parameter("gain_scale", gain_scale_);
  this->get_parameter("min_frontier_size", min_frontier_size);
  this->get_parameter("return_to_init", return_to_init_);
  this->get_parameter("blacklist_reached", blacklist_reached_);
  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("strategy", strategy_);
  if (strategy_ == "hbug") {
    hbug::Params hp;
    std::string task;
    this->get_parameter("hbug_task", task);
    if (task != "heading" && task != "full") {
      RCLCPP_ERROR(logger_, "Unknown hbug_task '%s', using heading", task.c_str());
      task = "heading";
    }
    hp.heading_task = task == "heading";
    this->get_parameter("hbug_heading", hp.heading_deg);
    this->get_parameter("hbug_side_angle", hp.side_angle_deg);
    this->get_parameter("hbug_cone", hp.cone_deg);
    this->get_parameter("hbug_inconsistency", hp.inconsistency);
    const double res = costmap_client_.getCostmap()->getResolution();
    hp.min_frontier_cells =
        std::max(1, static_cast<int>(std::ceil(min_frontier_size / res - 1e-9)));
    double clearance = 0.0;
    this->get_parameter("hbug_clearance", clearance);
    hp.clearance_cells =
        std::max(0, static_cast<int>(std::ceil(clearance / res - 1e-9)));
    double dead_radius = 0.0;
    this->get_parameter("hbug_dead_radius", dead_radius);
    hp.dead_radius_cells =
        std::max(0, static_cast<int>(std::ceil(dead_radius / res - 1e-9)));
    double pullback = 0.0;
    this->get_parameter("hbug_goal_pullback", pullback);
    hp.goal_pullback_cells = std::max(0.0, pullback / res);
    double min_unknown_area = 0.0;
    this->get_parameter("hbug_min_unknown_area", min_unknown_area);
    hp.min_unknown_cells =
        std::max(0, static_cast<int>(std::ceil(min_unknown_area / (res * res) - 1e-9)));
    double min_unknown_depth = 0.0;
    this->get_parameter("hbug_min_unknown_depth", min_unknown_depth);
    hp.min_unknown_depth_cells =
        std::max(0, static_cast<int>(std::ceil(min_unknown_depth / res - 1e-9)));
    double goal_range = 0.0;
    this->get_parameter("hbug_goal_range", goal_range);
    hp.goal_range_cells = std::max(0, static_cast<int>(std::ceil(goal_range / res - 1e-9)));
    double goal_unknown_margin = 0.0;
    this->get_parameter("hbug_goal_unknown_margin", goal_unknown_margin);
    hp.goal_unknown_margin_cells =
        std::max(0, static_cast<int>(std::ceil(goal_unknown_margin / res - 1e-9)));
    hbug_ = std::make_unique<hbug::HBug>(hp);
    RCLCPP_INFO(logger_,
                "Strategy hbug: task %s, heading %.1f deg (map frame), side angle "
                "%.1f deg, cone %.1f deg, inconsistency %s, min frontier %d cells, "
                "clearance %d cells, dead radius %d cells, goal pullback %.1f cells, "
                "min unknown region %d cells, min unknown depth %d cells, goal range %d cells, "
                "goal unknown margin %d cells",
                hp.heading_task ? "heading" : "full", hp.heading_deg,
                hp.side_angle_deg, hp.cone_deg, hp.inconsistency ? "on" : "off",
                hp.min_frontier_cells, hp.clearance_cells, hp.dead_radius_cells,
                hp.goal_pullback_cells, hp.min_unknown_cells,
                hp.min_unknown_depth_cells, hp.goal_range_cells, hp.goal_unknown_margin_cells);
  } else if (strategy_ != "explore_lite") {
    RCLCPP_ERROR(logger_, "Unknown strategy '%s', using explore_lite",
                 strategy_.c_str());
    strategy_ = "explore_lite";
  }

  progress_timeout_ = timeout;
  move_base_client_ =
      rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
          this, ACTION_NAME);

  search_ = frontier_exploration::FrontierSearch(costmap_client_.getCostmap(),
                                                 potential_scale_, gain_scale_,
                                                 min_frontier_size, logger_);

  if (visualize_) {
    marker_array_publisher_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>("explore/"
                                                                     "frontier"
                                                                     "s",
                                                                     10);
  }

  // Publisher for exploration status
  rclcpp::QoS status_qos(10);
  status_qos.transient_local();
  status_pub_ = this->create_publisher<explore_lite_msgs::msg::ExploreStatus>("explore/status", status_qos);

  // Subscription to resume or stop exploration
  resume_subscription_ = this->create_subscription<std_msgs::msg::Bool>(
      "explore/resume", 10,
      std::bind(&Explore::resumeCallback, this, std::placeholders::_1));

  RCLCPP_INFO(logger_, "Waiting to connect to move_base nav2 server");
  move_base_client_->wait_for_action_server();
  RCLCPP_INFO(logger_, "Connected to move_base nav2 server");

  if (return_to_init_) {
    RCLCPP_INFO(logger_, "Getting initial pose of the robot");
    geometry_msgs::msg::TransformStamped transformStamped;
    std::string map_frame = costmap_client_.getGlobalFrameID();
    try {
      transformStamped = tf_buffer_.lookupTransform(
          map_frame, robot_base_frame_, tf2::TimePointZero);
      initial_pose_.position.x = transformStamped.transform.translation.x;
      initial_pose_.position.y = transformStamped.transform.translation.y;
      initial_pose_.orientation = transformStamped.transform.rotation;
    } catch (tf2::TransformException& ex) {
      RCLCPP_ERROR(logger_, "Couldn't find transform from %s to %s: %s",
                   map_frame.c_str(), robot_base_frame_.c_str(), ex.what());
      return_to_init_ = false;
    }
  }

  exploring_timer_ = this->create_wall_timer(
      std::chrono::milliseconds((uint16_t)(1000.0 / planner_frequency_)),
      [this]() { makePlan(); });
  // Start exploration right away
  auto status_msg = explore_lite_msgs::msg::ExploreStatus();
  status_msg.status = explore_lite_msgs::msg::ExploreStatus::EXPLORATION_STARTED;
  status_pub_->publish(status_msg);
  makePlan();
}

Explore::~Explore()
{
  stop();
}

void Explore::resumeCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (msg->data) {
    resume();
  } else {
    stop();
  }
}

void Explore::visualizeFrontiers(
    const std::vector<frontier_exploration::Frontier>& frontiers)
{
  const auto blue = std_msgs::msg::ColorRGBA().set__b(1.0).set__a(0.5);
  const auto red = std_msgs::msg::ColorRGBA().set__r(1.0).set__a(0.5);
  const auto green = std_msgs::msg::ColorRGBA().set__g(1.0).set__a(0.5);

  RCLCPP_DEBUG(logger_, "visualising %lu frontiers", frontiers.size());
  visualization_msgs::msg::MarkerArray markers_msg;
  std::vector<visualization_msgs::msg::Marker>& markers = markers_msg.markers;
  visualization_msgs::msg::Marker m;

  m.header.frame_id = costmap_client_.getGlobalFrameID();
  m.header.stamp = this->now();
  m.ns = "frontiers";
  m.scale.x = 1.0;
  m.scale.y = 1.0;
  m.scale.z = 1.0;
  m.color.r = 0;
  m.color.g = 0;
  m.color.b = 255;
  m.color.a = 255;
  // m.lifetime defaults to 0, means lives forever
  m.frame_locked = true;

  // weighted frontiers are always sorted
  double min_cost = frontiers.empty() ? 0. : frontiers.front().cost;

  m.action = visualization_msgs::msg::Marker::ADD;
  size_t id = 0;
  for (auto& frontier : frontiers) {
    m.type = visualization_msgs::msg::Marker::POINTS;
    m.id = int(id);
    m.pose.position.x = 0.0;
    m.pose.position.y = 0.0;
    m.pose.position.z = 0.0;
    m.scale.x = 0.1;
    m.scale.y = 0.1;
    m.scale.z = 0.1;
    m.points = frontier.points;
    if (goalOnBlacklist(frontier.centroid)) {
      m.color = red;
    } else {
      m.color = blue;
    }
    markers.push_back(m);
    ++id;
    m.type = visualization_msgs::msg::Marker::SPHERE;
    m.id = int(id);
    m.pose.position = frontier.centroid;
    // scale frontier according to its cost (costier frontiers will be smaller)
    double scale = std::min(std::abs(min_cost * 0.4 / frontier.cost), 0.5);
    m.scale.x = scale;
    m.scale.y = scale;
    m.scale.z = scale;
    m.points = {};
    m.color = green;
    markers.push_back(m);
    ++id;
  }
  size_t current_markers_count = markers.size();

  // delete previous markers, which are now unused
  m.action = visualization_msgs::msg::Marker::DELETE;
  for (; id < last_markers_count_; ++id) {
    m.id = int(id);
    markers.push_back(m);
  }

  last_markers_count_ = current_markers_count;
  marker_array_publisher_->publish(markers_msg);
}

void Explore::makePlan()
{
  if (strategy_ == "hbug") {
    makePlanHBug();
    return;
  }
  // find frontiers
  auto pose = costmap_client_.getRobotPose();
  // get frontiers sorted according to cost
  if (orientation_scale_ > 0.0) {
    // reference direction: the robot's heading, or a fixed heading in the
    // map frame (degrees, counterclockwise from +x)
    double yaw = orientation_heading_ * M_PI / 180.0;
    if (orientation_reference_ == "robot") {
      const auto& q = pose.orientation;
      yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                       1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    }
    search_.setOrientation(orientation_scale_, std::cos(yaw), std::sin(yaw));
  }
  auto frontiers = search_.searchFrom(pose.position);
  RCLCPP_DEBUG(logger_, "found %lu frontiers", frontiers.size());
  for (size_t i = 0; i < frontiers.size(); ++i) {
    RCLCPP_DEBUG(logger_, "frontier %zd cost: %f", i, frontiers[i].cost);
  }

  if (frontiers.empty()) {
    RCLCPP_WARN(logger_, "No frontiers found, stopping.");
    auto status_msg = explore_lite_msgs::msg::ExploreStatus();
    status_msg.status = explore_lite_msgs::msg::ExploreStatus::EXPLORATION_COMPLETE;
    status_pub_->publish(status_msg);
    stop(true);
    return;
  }

  // publish frontiers as visualization markers
  if (visualize_) {
    visualizeFrontiers(frontiers);
  }

  // find non blacklisted frontier
  auto frontier =
      std::find_if_not(frontiers.begin(), frontiers.end(),
                       [this](const frontier_exploration::Frontier& f) {
                         return goalOnBlacklist(f.centroid);
                       });
  if (frontier == frontiers.end()) {
    RCLCPP_WARN(logger_, "All frontiers traversed/tried out, stopping.");
    auto status_msg = explore_lite_msgs::msg::ExploreStatus();
    status_msg.status = explore_lite_msgs::msg::ExploreStatus::EXPLORATION_COMPLETE;
    status_pub_->publish(status_msg);
    stop(true);
    return;
  }
  geometry_msgs::msg::Point target_position = frontier->centroid;

  // time out if we are not making any progress
  bool same_goal = same_point(prev_goal_, target_position);

  prev_goal_ = target_position;
  if (!same_goal || prev_distance_ > frontier->min_distance) {
    // we have different goal or we made some progress
    last_progress_ = this->now();
    prev_distance_ = frontier->min_distance;
  }
  // black list if we've made no progress for a long time
  if (goal_active_ &&
      (this->now() - last_progress_ >
       tf2::durationFromSec(progress_timeout_)) &&
      !resuming_) {
    frontier_blacklist_.push_back(target_position);
    RCLCPP_DEBUG(logger_, "Adding current goal to black list");
    makePlan();
    return;
  }

  // ensure only first call of makePlan was set resuming to true
  if (resuming_) {
    resuming_ = false;
  }

  // we don't need to do anything if we still pursuing the same goal
  if (same_goal && goal_active_) {
    return;
  }

  RCLCPP_DEBUG(logger_, "Sending goal to move base nav2");

  // send goal to move_base if we have something new to pursue
  auto goal = nav2_msgs::action::NavigateToPose::Goal();
  goal.pose.pose.position = target_position;
  goal.pose.pose.orientation.w = 1.;
  goal.pose.header.frame_id = costmap_client_.getGlobalFrameID();
  goal.pose.header.stamp = this->now();

  goal_active_ = true;
  auto send_goal_options = rclcpp_action::Client<
      nav2_msgs::action::NavigateToPose>::SendGoalOptions();

  send_goal_options.goal_response_callback =
      [this](const NavigationGoalHandle::SharedPtr& goal_handle) {
        if (!goal_handle) {
          RCLCPP_ERROR(logger_, "Goal was REJECTED by the action server");
          goal_active_ = false;
        } else {
          active_goal_id_ = goal_handle->get_goal_id();
          RCLCPP_DEBUG(logger_, "Goal ACCEPTED, uuid: %s",
            rclcpp_action::to_string(active_goal_id_).c_str());
        }
      };

  send_goal_options.result_callback =
      [this,
       target_position](const NavigationGoalHandle::WrappedResult& result) {
        reachedGoal(result, target_position);
      };
  move_base_client_->async_send_goal(goal, send_goal_options);
}

bool Explore::markHBugTargetDead(bool only_if_unknown)
{
  nav2_costmap_2d::Costmap2D* cm = costmap_client_.getCostmap();
  std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(cm->getMutex()));
  // HBug's lists are in the geometry of the last decision: bring them to the
  // current one before computing the index of the target in it
  remapHBug(*cm);
  unsigned mx, my;
  if (!cm->worldToMap(hbug_target_.x, hbug_target_.y, mx, my)) {
    return false;
  }
  const unsigned cell = cm->getIndex(mx, my);
  if (only_if_unknown && cm->getCharMap()[cell] != nav2_costmap_2d::NO_INFORMATION) {
    return false;
  }
  hbug_->markDead(cell);
  return true;
}

void Explore::remapHBug(const nav2_costmap_2d::Costmap2D& costmap)
{
  const unsigned sx = costmap.getSizeInCellsX(), sy = costmap.getSizeInCellsY();
  const double ox = costmap.getOriginX(), oy = costmap.getOriginY();
  if (sx == hbug_size_x_ && sy == hbug_size_y_ && ox == hbug_origin_x_ &&
      oy == hbug_origin_y_) {
    return;
  }
  if (hbug_size_x_ > 0) {
    const unsigned old_sx = hbug_size_x_;
    const double old_ox = hbug_origin_x_, old_oy = hbug_origin_y_;
    const double res = costmap.getResolution();
    hbug_->remap([&](unsigned old, unsigned& out) {
      const double wx = old_ox + (old % old_sx + 0.5) * res;
      const double wy = old_oy + (old / old_sx + 0.5) * res;
      unsigned mx, my;
      if (!costmap.worldToMap(wx, wy, mx, my)) {
        return false;
      }
      out = costmap.getIndex(mx, my);
      return true;
    });
    RCLCPP_INFO(logger_, "HBug: map resized to %u x %u, lists remapped", sx, sy);
  }
  hbug_size_x_ = sx;
  hbug_size_y_ = sy;
  hbug_origin_x_ = ox;
  hbug_origin_y_ = oy;
}

void Explore::makePlanHBug()
{
  auto pose = costmap_client_.getRobotPose();
  nav2_costmap_2d::Costmap2D* cm = costmap_client_.getCostmap();
  hbug::Decision d;
  double ms = 0.0;
  {
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(cm->getMutex()));
    unsigned mx, my;
    if (!cm->worldToMap(pose.position.x, pose.position.y, mx, my)) {
      RCLCPP_ERROR(logger_, "HBug: robot out of the map, cannot decide");
      return;
    }
    remapHBug(*cm);
    // decide from the nearest free cell, as the frontier search does
    unsigned robot = cm->getIndex(mx, my);
    unsigned clear;
    if (cm->getCharMap()[robot] != nav2_costmap_2d::FREE_SPACE &&
        frontier_exploration::nearestCell(clear, robot, nav2_costmap_2d::FREE_SPACE, *cm)) {
      robot = clear;
    }
    const hbug::Grid grid{static_cast<int>(cm->getSizeInCellsX()),
                          static_cast<int>(cm->getSizeInCellsY()), cm->getCharMap()};
    // the previous target, to say why it is dropped if the target changes
    unsigned prev_mx, prev_my;
    const bool had_prev = hbug_has_target_ &&
                          cm->worldToMap(hbug_target_.x, hbug_target_.y, prev_mx, prev_my);
    const unsigned prev_cell = had_prev ? cm->getIndex(prev_mx, prev_my) : 0;
    const geometry_msgs::msg::Point prev_target = hbug_target_;
    const auto t0 = std::chrono::steady_clock::now();
    d = hbug_->decide(grid, robot);
    ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    if (visualize_) {
      visualizeHBug(*cm, d.status == hbug::Status::MOVE ? d.target : robot);
    }
    if (d.status == hbug::Status::MOVE) {
      unsigned x, y;
      cm->indexToCells(d.target, x, y);
      cm->mapToWorld(x, y, hbug_target_.x, hbug_target_.y);
      cm->indexToCells(d.goal, x, y);
      cm->mapToWorld(x, y, hbug_goal_.x, hbug_goal_.y);
      if (had_prev && d.target != prev_cell) {
        // outranked: still a frontier cell in OPEN; deferred: moved to INCONS;
        // dead; seen: no longer unknown; filtered: unknown but no longer a
        // reachable frontier cell (group too small, dead zone, clearance)
        const char* why = hbug_->open().count(prev_cell)     ? "outranked"
                          : hbug_->incons().count(prev_cell) ? "deferred"
                          : hbug_->dead().count(prev_cell)   ? "dead"
                          : cm->getCharMap()[prev_cell] != nav2_costmap_2d::NO_INFORMATION
                              ? "seen"
                              : "filtered";
        unsigned sx, sy;
        double wx = 0.0, wy = 0.0;
        cm->indexToCells(hbug_->start(), sx, sy);
        cm->mapToWorld(sx, sy, wx, wy);
        const double a = hbug_->params().heading_deg * M_PI / 180.0;
        auto progress = [&](const geometry_msgs::msg::Point& p) {
          return hbug_->params().heading_task
                     ? (p.x - wx) * std::cos(a) + (p.y - wy) * std::sin(a)
                     : 0.0;
        };
        auto dist = [](const geometry_msgs::msg::Point& p, double x0, double y0) {
          return std::hypot(p.x - x0, p.y - y0);
        };
        RCLCPP_INFO(logger_,
                    "HBug target change: (%.2f, %.2f) -> (%.2f, %.2f), old %s; "
                    "progress %.2f -> %.2f m; from robot %.1f -> %.1f m%s",
                    prev_target.x, prev_target.y, hbug_target_.x, hbug_target_.y, why,
                    progress(prev_target), progress(hbug_target_),
                    dist(prev_target, pose.position.x, pose.position.y),
                    dist(hbug_target_, pose.position.x, pose.position.y),
                    d.from_incons ? ", new from INCONS" : "");
      }
    }
  }
  RCLCPP_INFO(logger_, "HBug decision: %.1f ms, OPEN %zu, INCONS %zu, dead %zu%s", ms,
              hbug_->open().size(), hbug_->incons().size(), hbug_->dead().size(),
              d.from_incons ? ", target from INCONS" : "");

  if (d.deadCount() > 0) {
    // each of them also kills the frontier cells within hbug_dead_radius
    RCLCPP_INFO(logger_,
                "HBug: %d target(s) killed in the decision: %d next to the robot, "
                "%d without clear goal, %d with the goal at the robot",
                d.deadCount(), d.dead_next_to_robot, d.dead_no_clear_goal,
                d.dead_goal_at_robot);
  }

  if (d.status == hbug::Status::DONE) {
    RCLCPP_WARN(logger_, "HBug: OPEN and INCONS empty, stopping.");
    auto status_msg = explore_lite_msgs::msg::ExploreStatus();
    status_msg.status = explore_lite_msgs::msg::ExploreStatus::EXPLORATION_COMPLETE;
    status_pub_->publish(status_msg);
    stop(true);
    return;
  }
  hbug_has_target_ = true;

  // time out if we are not making any progress (as explore_lite)
  const bool same_goal = same_point(prev_goal_, hbug_goal_);
  prev_goal_ = hbug_goal_;
  if (!same_goal || prev_distance_ > d.g) {
    last_progress_ = this->now();
    prev_distance_ = d.g;
  }
  if (goal_active_ && (this->now() - last_progress_ > tf2::durationFromSec(progress_timeout_)) &&
      !resuming_) {
    if (markHBugTargetDead(false)) {
      RCLCPP_INFO(logger_, "HBug: no progress, target marked dead");
    }
    last_progress_ = this->now();
    makePlanHBug();
    return;
  }
  if (resuming_) {
    resuming_ = false;
  }
  if (same_goal && goal_active_) {
    return;
  }

  // the free neighbour of the target, facing the target
  auto goal = nav2_msgs::action::NavigateToPose::Goal();
  goal.pose.pose.position = hbug_goal_;
  const double yaw = std::atan2(hbug_target_.y - hbug_goal_.y, hbug_target_.x - hbug_goal_.x);
  goal.pose.pose.orientation.z = std::sin(yaw / 2.0);
  goal.pose.pose.orientation.w = std::cos(yaw / 2.0);
  goal.pose.header.frame_id = costmap_client_.getGlobalFrameID();
  goal.pose.header.stamp = this->now();

  goal_active_ = true;
  auto send_goal_options =
      rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions();
  send_goal_options.goal_response_callback =
      [this](const NavigationGoalHandle::SharedPtr& goal_handle) {
        if (!goal_handle) {
          RCLCPP_ERROR(logger_, "Goal was REJECTED by the action server");
          goal_active_ = false;
        } else {
          active_goal_id_ = goal_handle->get_goal_id();
        }
      };
  const geometry_msgs::msg::Point target = hbug_goal_;
  send_goal_options.result_callback =
      [this, target](const NavigationGoalHandle::WrappedResult& result) {
        reachedGoal(result, target);
      };
  move_base_client_->async_send_goal(goal, send_goal_options);
}

void Explore::visualizeHBug(const nav2_costmap_2d::Costmap2D& costmap, unsigned target)
{
  visualization_msgs::msg::MarkerArray markers_msg;
  visualization_msgs::msg::Marker m;
  m.header.frame_id = costmap_client_.getGlobalFrameID();
  m.header.stamp = this->now();
  m.ns = "hbug";
  m.frame_locked = true;
  m.action = visualization_msgs::msg::Marker::ADD;
  m.type = visualization_msgs::msg::Marker::POINTS;
  m.pose.orientation.w = 1.0;
  m.scale.x = m.scale.y = m.scale.z = 2.0 * costmap.getResolution();
  auto points = [&costmap](const std::unordered_set<unsigned>& cells) {
    std::vector<geometry_msgs::msg::Point> out;
    out.reserve(cells.size());
    for (const unsigned c : cells) {
      unsigned x, y;
      costmap.indexToCells(c, x, y);
      geometry_msgs::msg::Point p;
      costmap.mapToWorld(x, y, p.x, p.y);
      out.push_back(p);
    }
    return out;
  };
  // OPEN blue, INCONS orange, dead red, target green, heading arrow
  const std::tuple<const std::unordered_set<unsigned>*, float, float, float> lists[] = {
      {&hbug_->open(), 0.1f, 0.3f, 1.0f},
      {&hbug_->incons(), 1.0f, 0.6f, 0.0f},
      {&hbug_->dead(), 1.0f, 0.0f, 0.0f}};
  int id = 0;
  for (const auto& [cells, r, g, b] : lists) {
    m.id = id++;
    m.points = points(*cells);
    m.color = std_msgs::msg::ColorRGBA().set__r(r).set__g(g).set__b(b).set__a(0.9f);
    markers_msg.markers.push_back(m);
  }
  m.id = id++;
  m.type = visualization_msgs::msg::Marker::SPHERE;
  m.points.clear();
  unsigned x, y;
  costmap.indexToCells(target, x, y);
  costmap.mapToWorld(x, y, m.pose.position.x, m.pose.position.y);
  m.scale.x = m.scale.y = m.scale.z = 0.3;
  m.color = std_msgs::msg::ColorRGBA().set__g(1.0f).set__a(0.9f);
  markers_msg.markers.push_back(m);
  if (hbug_->params().heading_task && hbug_->started()) {
    m.id = id++;
    m.type = visualization_msgs::msg::Marker::ARROW;
    const unsigned s = hbug_->start();
    costmap.indexToCells(s, x, y);
    geometry_msgs::msg::Point a, b;
    costmap.mapToWorld(x, y, a.x, a.y);
    const double h = hbug_->params().heading_deg * M_PI / 180.0;
    b.x = a.x + 2.0 * std::cos(h);
    b.y = a.y + 2.0 * std::sin(h);
    m.pose = geometry_msgs::msg::Pose();
    m.pose.orientation.w = 1.0;
    m.points = {a, b};
    m.scale.x = 0.1;
    m.scale.y = 0.25;
    m.scale.z = 0.3;
    m.color = std_msgs::msg::ColorRGBA().set__g(0.8f).set__b(0.2f).set__a(0.9f);
    markers_msg.markers.push_back(m);
  }
  marker_array_publisher_->publish(markers_msg);
}

void Explore::returnToInitialPose()
{
  RCLCPP_INFO(logger_, "Returning to initial pose.");
  auto status_msg = explore_lite_msgs::msg::ExploreStatus();
  status_msg.status = explore_lite_msgs::msg::ExploreStatus::RETURNING_TO_ORIGIN;
  status_pub_->publish(status_msg);

  auto goal = nav2_msgs::action::NavigateToPose::Goal();
  goal.pose.pose.position = initial_pose_.position;
  goal.pose.pose.orientation = initial_pose_.orientation;
  goal.pose.header.frame_id = costmap_client_.getGlobalFrameID();
  goal.pose.header.stamp = this->now();

  auto send_goal_options =
      rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions();
  send_goal_options.result_callback =
      [this](const NavigationGoalHandle::WrappedResult& result) {
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          auto status_msg = explore_lite_msgs::msg::ExploreStatus();
          status_msg.status = explore_lite_msgs::msg::ExploreStatus::RETURNED_TO_ORIGIN;
          status_pub_->publish(status_msg);
          RCLCPP_INFO(logger_, "Successfully returned to initial pose.");
        }
      };
  move_base_client_->async_send_goal(goal, send_goal_options);
}
bool Explore::goalOnBlacklist(const geometry_msgs::msg::Point& goal)
{
  constexpr static size_t tolerace = 5;
  nav2_costmap_2d::Costmap2D* costmap2d = costmap_client_.getCostmap();

  // check if a goal is on the blacklist for goals that we're pursuing
  for (auto& frontier_goal : frontier_blacklist_) {
    double x_diff = fabs(goal.x - frontier_goal.x);
    double y_diff = fabs(goal.y - frontier_goal.y);

    if (x_diff < tolerace * costmap2d->getResolution() &&
        y_diff < tolerace * costmap2d->getResolution())
      return true;
  }
  return false;
}

void Explore::reachedGoal(const NavigationGoalHandle::WrappedResult& result,
                          const geometry_msgs::msg::Point& frontier_goal) {
  // discard stale callbacks from previously preempted goals
  if (result.goal_id != active_goal_id_) {
    return;
  }

  goal_active_ = false;
  if (strategy_ == "hbug") {
    switch (result.code) {
      case rclcpp_action::ResultCode::SUCCEEDED:
        // next to the target: if it is still unknown, the sensor cannot see
        // it (a corner hidden by the obstacle the robot touches): dead
        if (hbug_has_target_ && markHBugTargetDead(true)) {
          RCLCPP_INFO(logger_, "HBug: target reached but not seen, marked dead");
        }
        last_progress_ = this->now();
        prev_distance_ = 0;
        break;
      case rclcpp_action::ResultCode::ABORTED:
        // Nav2 could not reach the target: dead, as explore_lite blacklists
        if (hbug_has_target_ && markHBugTargetDead(false)) {
          RCLCPP_INFO(logger_, "HBug: goal aborted, target marked dead");
        }
        break;
      case rclcpp_action::ResultCode::CANCELED:
        return;
      default:
        RCLCPP_WARN(logger_, "Unknown result code from move base nav2");
        break;
    }
    hbug_has_target_ = false;
    makePlan();
    return;
  }
  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_DEBUG(logger_, "Goal was successful");
      // A frontier still present once its goal is reached cannot be cleared
      // by the sensor (e.g. closer than the lidar minimum range): without
      // this, it is picked again forever and exploration never ends.
      if (blacklist_reached_) {
        frontier_blacklist_.push_back(frontier_goal);
      }
      last_progress_ = this->now();
      prev_distance_ = 0;
      break;
    case rclcpp_action::ResultCode::ABORTED:
#ifdef NAV2_RESULT_HAS_ERROR_CODE
      if (result.result && result.result->error_code != 0) {
        RCLCPP_DEBUG(logger_, "Goal aborted with error_code=%d (%s) — blacklisting frontier",
                     result.result->error_code,
                     result.result->error_msg.c_str());
        frontier_blacklist_.push_back(frontier_goal);
      } else {
        RCLCPP_DEBUG(logger_, "Goal aborted with error_code=0 — likely a preemption, not blacklisting");
      }
#else
      // Humble: no error_code field, blacklist unconditionally on abort
      RCLCPP_DEBUG(logger_, "Goal aborted — blacklisting frontier");
      frontier_blacklist_.push_back(frontier_goal);
#endif
      // If it was aborted probably because we've found another frontier goal,
      // so just return and don't make plan again
      return;
    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_DEBUG(logger_, "Goal was canceled");
      // If goal canceled might be because exploration stopped from topic. Don't make new plan.
      return;
    default:
      RCLCPP_WARN(logger_, "Unknown result code from move base nav2");
      break;
  }
  // find new goal immediately regardless of planning frequency.
  // execute via timer to prevent dead lock in move_base_client (this is
  // callback for sendGoal, which is called in makePlan). the timer must live
  // until callback is executed.
  // oneshot_ = relative_nh_.createTimer(
  //     ros::Duration(0, 0), [this](const ros::TimerEvent&) { makePlan(); },
  //     true);

  // Because of the 1-thread-executor nature of ros2 I think timer is not
  // needed.
  makePlan();
}

void Explore::start()
{
  RCLCPP_INFO(logger_, "Exploration started.");
  auto status_msg = explore_lite_msgs::msg::ExploreStatus();
  status_msg.status = explore_lite_msgs::msg::ExploreStatus::EXPLORATION_STARTED;
  status_pub_->publish(status_msg);
}

void Explore::stop(bool finished_exploring)
{
  RCLCPP_INFO(logger_, "Exploration stopped.");

  goal_active_ = false;
  // Only publish paused status if manually stopped (not finished exploring)
  if (!finished_exploring) {
    auto status_msg = explore_lite_msgs::msg::ExploreStatus();
    status_msg.status = explore_lite_msgs::msg::ExploreStatus::EXPLORATION_PAUSED;
    status_pub_->publish(status_msg);
  }

  move_base_client_->async_cancel_all_goals();
  exploring_timer_->cancel();

  if (return_to_init_ && finished_exploring) {
    returnToInitialPose();
  }
}

void Explore::resume()
{
  resuming_ = true;
  RCLCPP_INFO(logger_, "Exploration resuming.");
  auto status_msg = explore_lite_msgs::msg::ExploreStatus();
  status_msg.status = explore_lite_msgs::msg::ExploreStatus::EXPLORATION_IN_PROGRESS;
  status_pub_->publish(status_msg);
  // Reactivate the timer
  exploring_timer_->reset();
  // Resume immediately
  makePlan();
}

}  // namespace explore

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  // ROS1 code
  /*
  if (ros::console::set_logger_level(ROSCONSOLE_DEFAULT_NAME,
                                     ros::console::levels::Debug)) {
    ros::console::notifyLoggerLevelsChanged();
  } */
  rclcpp::spin(
      std::make_shared<explore::Explore>());  // std::move(std::make_unique)?
  rclcpp::shutdown();
  return 0;
}
