// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_core/planner_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"

namespace {

std::shared_ptr<nav2_costmap_2d::Costmap2DROS> MakeConfiguredCostmap(
    const std::string& name, const std::string& global_frame) {
  rclcpp::NodeOptions opts;
  opts.arguments({"--ros-args", "-r", "__node:=" + name});
  opts.parameter_overrides({
      rclcpp::Parameter("global_frame", global_frame),
      rclcpp::Parameter("robot_base_frame", "base_link"),
      rclcpp::Parameter("width", 10),
      rclcpp::Parameter("height", 10),
      rclcpp::Parameter("resolution", 0.05),
      rclcpp::Parameter("plugins", std::vector<std::string>{}),
  });
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>(opts);
  costmap_ros->configure();
  return costmap_ros;
}

class NeverGoalChecker final : public nav2_core::GoalChecker {
 public:
  void initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr&,
                  const std::string&,
                  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override {}
  void reset() override {}
  bool isGoalReached(const geometry_msgs::msg::Pose&, const geometry_msgs::msg::Pose&,
                     const geometry_msgs::msg::Twist&) override {
    return false;
  }
  bool getTolerances(geometry_msgs::msg::Pose& pose, geometry_msgs::msg::Twist&) override {
    pose.position.x = 0.10;
    return true;
  }
};

class NavPluginsFixture : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    if (!rclcpp::ok()) {
      int argc = 0;
      char** argv = nullptr;
      rclcpp::init(argc, argv);
    }
    if (!global_costmap_) {
      // Intentionally kept alive until process exit to avoid Nav2 Jazzy Costmap2DROS
      // destructor hang when destroyed without a running executor.
      global_costmap_ = new std::shared_ptr<nav2_costmap_2d::Costmap2DROS>(
          MakeConfiguredCostmap("test_global_costmap", "map"));
    }
    if (!local_costmap_) {
      local_costmap_ = new std::shared_ptr<nav2_costmap_2d::Costmap2DROS>(
          MakeConfiguredCostmap("test_local_costmap", "odom"));
    }
  }

  static void TearDownTestSuite() {
    if (global_costmap_ && *global_costmap_) {
      (*global_costmap_)->cleanup();
      (*global_costmap_)->shutdown();
    }
    if (local_costmap_ && *local_costmap_) {
      (*local_costmap_)->cleanup();
      (*local_costmap_)->shutdown();
    }
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  static std::shared_ptr<nav2_costmap_2d::Costmap2DROS>* global_costmap_;
  static std::shared_ptr<nav2_costmap_2d::Costmap2DROS>* local_costmap_;
};

std::shared_ptr<nav2_costmap_2d::Costmap2DROS>* NavPluginsFixture::global_costmap_ = nullptr;
std::shared_ptr<nav2_costmap_2d::Costmap2DROS>* NavPluginsFixture::local_costmap_ = nullptr;

TEST_F(NavPluginsFixture, ShortestSmoothPlannerDynamicParamInvalidatesCacheAndClampsSafetyCost) {
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader("nav2_core", "nav2_core::GlobalPlanner");
  {
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_planner_node");
    auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    auto planner = loader.createSharedInstance("umeonigiri_autonomy::ShortestSmoothPlanner");

    planner->configure(node, "GridBased", tf_buf, *global_costmap_);
    planner->activate();

    auto* cm = (*global_costmap_)->getCostmap();
    ASSERT_NE(cm, nullptr);
    for (unsigned int y = 20; y < 80; ++y) {
      for (unsigned int x = 45; x <= 55; ++x) {
        cm->setCost(x, y, 190);
      }
    }

    geometry_msgs::msg::PoseStamped start;
    start.header.frame_id = "map";
    start.pose.position.x = 1.0;
    start.pose.position.y = 2.5;
    start.pose.orientation.w = 1.0;

    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "map";
    goal.pose.position.x = 4.0;
    goal.pose.position.y = 2.5;
    goal.pose.orientation.w = 1.0;

    const auto p1 = planner->createPlan(start, goal, [] { return false; });
    ASSERT_FALSE(p1.poses.empty());

    const auto res = node->set_parameters({
        rclcpp::Parameter("GridBased.obstacle_cost", 150),
        rclcpp::Parameter("GridBased.safety_cost", 200),
    });
    ASSERT_EQ(res.size(), 2u);
    EXPECT_TRUE(res[0].successful);
    EXPECT_TRUE(res[1].successful);

    start.pose.position.x = 1.5;
    const auto p2 = planner->createPlan(start, goal, [] { return false; });
    ASSERT_FALSE(p2.poses.empty());
    for (const auto& ps : p2.poses) {
      unsigned int mx = 0, my = 0;
      if (cm->worldToMap(ps.pose.position.x, ps.pose.position.y, mx, my)) {
        EXPECT_LT(cm->getCost(mx, my), 150u);
      }
    }

    planner->deactivate();
    planner->cleanup();
    planner.reset();
  }
}

TEST_F(NavPluginsFixture, ExactPathTrackerRejectsNonFinitePoseAndTransformsCostmapFrame) {
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  {
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_controller_node");
    auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    tf_buf->setUsingDedicatedThread(true);
    auto controller = loader.createSharedInstance("umeonigiri_autonomy::ExactPathTracker");

    controller->configure(node, "FollowPath", tf_buf, *local_costmap_);
    controller->activate();

    // Register static TF: map -> odom with +2.0 m X offset.
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = node->now();
    tf_msg.header.frame_id = "odom";
    tf_msg.child_frame_id = "map";
    tf_msg.transform.translation.x = 2.0;
    tf_msg.transform.rotation.w = 1.0;
    tf_buf->setTransform(tf_msg, "test", true);

    nav_msgs::msg::Path path;
    path.header.frame_id = "map";
    for (int i = 0; i <= 40; ++i) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header.frame_id = "map";
      ps.pose.position.x = 0.05 * i;
      ps.pose.position.y = 1.0;
      ps.pose.orientation.w = 1.0;
      path.poses.push_back(ps);
    }
    controller->setPlan(path);

    // Non-finite pose must throw ControllerException without corrupting state.
    geometry_msgs::msg::PoseStamped bad_pose;
    bad_pose.header.frame_id = "map";
    bad_pose.pose.position.x = std::numeric_limits<double>::quiet_NaN();
    bad_pose.pose.orientation.w = 1.0;
    geometry_msgs::msg::Twist vel;
    EXPECT_THROW(controller->computeVelocityCommands(bad_pose, vel, nullptr),
                 nav2_core::ControllerException);

    // Place a lethal obstacle patch in odom frame around (x=2.08, y=1.0), which corresponds to map (x=0.08, y=1.0).
    auto* cm = (*local_costmap_)->getCostmap();
    ASSERT_NE(cm, nullptr);
    unsigned int ox = 0, oy = 0;
    ASSERT_TRUE(cm->worldToMap(2.08, 1.0, ox, oy));
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        cm->setCost(static_cast<unsigned int>(static_cast<int>(ox) + dx),
                    static_cast<unsigned int>(static_cast<int>(oy) + dy),
                    nav2_costmap_2d::LETHAL_OBSTACLE);
      }
    }

    // Ramp up linear velocity over a few ticks at map (0.0, 1.0) so forward clearance horizon reaches +0.08 m.
    geometry_msgs::msg::PoseStamped map_pose;
    map_pose.header.frame_id = "map";
    map_pose.pose.position.x = 0.0;
    map_pose.pose.position.y = 1.0;
    map_pose.pose.orientation.w = 1.0;
    bool threw_no_valid_control = false;
    for (int k = 0; k < 25; ++k) {
      try {
        (void)controller->computeVelocityCommands(map_pose, vel, nullptr);
      } catch (const nav2_core::NoValidControl&) {
        threw_no_valid_control = true;
        break;
      }
    }
    EXPECT_TRUE(threw_no_valid_control);

    controller->deactivate();
    controller->cleanup();
    controller.reset();
  }
}

TEST_F(NavPluginsFixture, ExactPathTrackerGuardsNullTfAndResetsOnTfError) {
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  {
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_controller_null_tf");
    auto controller = loader.createSharedInstance("umeonigiri_autonomy::ExactPathTracker");

    controller->configure(node, "FollowPath", nullptr, *local_costmap_);
    controller->activate();

    nav_msgs::msg::Path path;
    path.header.frame_id = "map";
    for (int i = 0; i <= 10; ++i) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header.frame_id = "map";
      ps.pose.position.x = 0.05 * i;
      ps.pose.orientation.w = 1.0;
      path.poses.push_back(ps);
    }
    controller->setPlan(path);

    geometry_msgs::msg::PoseStamped odom_pose;
    odom_pose.header.frame_id = "odom";
    odom_pose.pose.orientation.w = 1.0;
    geometry_msgs::msg::Twist vel;
    EXPECT_THROW(controller->computeVelocityCommands(odom_pose, vel, nullptr),
                 nav2_core::ControllerTFError);

    controller->deactivate();
    controller->cleanup();
    controller.reset();
  }
}

TEST_F(NavPluginsFixture, PlannerRejectsNonFiniteGoalsAndClampsExtremeDynamicParams) {
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader("nav2_core", "nav2_core::GlobalPlanner");
  {
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_planner_extreme_params");
    auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    auto planner = loader.createSharedInstance("umeonigiri_autonomy::ShortestSmoothPlanner");

    planner->configure(node, "GridBased", tf_buf, *global_costmap_);
    planner->activate();

    // Extreme dynamic parameter values must be clamped without int overflow or float Inf.
    const auto res = node->set_parameters({
        rclcpp::Parameter("GridBased.cost_weight", 1e38),
        rclcpp::Parameter("GridBased.goal_tolerance_m", 1e6),
        rclcpp::Parameter("GridBased.sample_spacing_m", 1e4),
        rclcpp::Parameter("GridBased.smooth_iterations", static_cast<int64_t>(100000000000LL)),
        rclcpp::Parameter("GridBased.max_expansions", static_cast<int64_t>(100000000000LL)),
    });
    for (const auto& r : res) {
      EXPECT_TRUE(r.successful);
    }

    geometry_msgs::msg::PoseStamped bad_start;
    bad_start.header.frame_id = "map";
    bad_start.pose.position.x = std::numeric_limits<double>::quiet_NaN();
    bad_start.pose.orientation.w = 1.0;

    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "map";
    goal.pose.position.x = 4.0;
    goal.pose.position.y = 2.5;
    goal.pose.orientation.w = 1.0;

    EXPECT_THROW(planner->createPlan(bad_start, goal, [] { return false; }),
                 nav2_core::PlannerException);

    geometry_msgs::msg::PoseStamped start = goal;
    start.pose.position.x = 1.0;
    const auto plan = planner->createPlan(start, goal, [] { return false; });
    EXPECT_FALSE(plan.poses.empty());

    planner->deactivate();
    planner->cleanup();
    planner.reset();
  }
}

TEST_F(NavPluginsFixture, ExactPathTrackerIgnoresNonFiniteSpeedLimit) {
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  {
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_controller_speed_limit");
    auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    auto controller = loader.createSharedInstance("umeonigiri_autonomy::ExactPathTracker");

    controller->configure(node, "FollowPath", tf_buf, *local_costmap_);
    controller->activate();

    nav_msgs::msg::Path path;
    path.header.frame_id = "odom";
    for (int i = 0; i <= 30; ++i) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header.frame_id = "odom";
      ps.pose.position.x = 0.05 * i;
      ps.pose.position.y = 0.5;
      ps.pose.orientation.w = 1.0;
      path.poses.push_back(ps);
    }
    controller->setPlan(path);

    // Non-finite speed limit must fall back to base config without producing NaN velocities.
    controller->setSpeedLimit(std::numeric_limits<double>::quiet_NaN(), false);
    controller->setSpeedLimit(std::numeric_limits<double>::infinity(), true);

    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "odom";
    pose.pose.position.x = 0.0;
    pose.pose.position.y = 0.5;
    pose.pose.orientation.w = 1.0;
    geometry_msgs::msg::Twist vel;
    const auto cmd = controller->computeVelocityCommands(pose, vel, nullptr);
    EXPECT_TRUE(std::isfinite(cmd.twist.linear.x));
    EXPECT_TRUE(std::isfinite(cmd.twist.angular.z));

    controller->deactivate();
    controller->cleanup();
    controller.reset();
  }
}

TEST_F(NavPluginsFixture, ExactPathTrackerNudgeSanitizesZeroStartRotateVel) {
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  {
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_controller_nudge_speed");
    auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    auto controller = loader.createSharedInstance("umeonigiri_autonomy::ExactPathTracker");

    controller->configure(node, "FollowPath", tf_buf, *local_costmap_);
    controller->activate();

    auto* cm = (*local_costmap_)->getCostmap();
    ASSERT_NE(cm, nullptr);
    cm->resetMap(0, 0, cm->getSizeInCellsX(), cm->getSizeInCellsY());

    const auto res = node->set_parameters({
        rclcpp::Parameter("FollowPath.start_rotate_vel", 0.0),
        rclcpp::Parameter("FollowPath.min_turning_radius_m", 0.70),
        rclcpp::Parameter("FollowPath.allow_in_place_rotation_with_min_radius", true),
        rclcpp::Parameter("FollowPath.goal_xy_tolerance", 0.12),
        rclcpp::Parameter("FollowPath.goal_yaw_tolerance", 0.12),
    });
    ASSERT_EQ(res.size(), 5u);
    for (const auto& r : res) {
      EXPECT_TRUE(r.successful);
    }

    nav_msgs::msg::Path path;
    path.header.frame_id = "odom";
    for (int i = 0; i <= 40; ++i) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header.frame_id = "odom";
      ps.pose.position.x = 0.05 * i;
      ps.pose.position.y = 0.5;
      ps.pose.orientation.w = 1.0;
      path.poses.push_back(ps);
    }
    controller->setPlan(path);

    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "odom";
    pose.pose.position.x = 2.0;
    pose.pose.position.y = 0.5;
    constexpr double kYaw = 0.1;  // Within goal_yaw_tolerance, so core declares goal_reached.
    pose.pose.orientation.z = std::sin(0.5 * kYaw);
    pose.pose.orientation.w = std::cos(0.5 * kYaw);
    geometry_msgs::msg::Twist vel;
    NeverGoalChecker goal_checker;

    // External goal checker disagrees, so the nudge path must still rotate with a valid cap.
    const auto cmd = controller->computeVelocityCommands(pose, vel, &goal_checker);
    EXPECT_NEAR(cmd.twist.angular.z, -0.05, 1e-6);

    // At 8 cm from the goal, the external 10 cm tolerance forbids a positional nudge,
    // although half the controller's 12 cm tolerance would have triggered one.
    controller->reset();
    controller->setPlan(path);
    pose.pose.position.x = 1.92;
    pose.pose.orientation.z = 0.0;
    pose.pose.orientation.w = 1.0;
    const auto within_checker_tolerance =
        controller->computeVelocityCommands(pose, vel, &goal_checker);
    EXPECT_DOUBLE_EQ(within_checker_tolerance.twist.linear.x, 0.0);

    controller->deactivate();
    controller->cleanup();
    controller.reset();
  }
}

TEST_F(NavPluginsFixture, ExactPathTrackerDynamicParamsAndFootprintCornerCollision) {
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  {
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_controller_dyn_footprint");
    auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    auto controller = loader.createSharedInstance("umeonigiri_autonomy::ExactPathTracker");

    controller->configure(node, "FollowPath", tf_buf, *local_costmap_);
    controller->activate();

    auto* cm = (*local_costmap_)->getCostmap();
    ASSERT_NE(cm, nullptr);
    cm->resetMap(0, 0, cm->getSizeInCellsX(), cm->getSizeInCellsY());

    // Dynamically lower max_linear_vel and verify immediate clamp on output twist.
    const auto res = node->set_parameters({
        rclcpp::Parameter("FollowPath.max_linear_vel", 0.12),
        rclcpp::Parameter("FollowPath.min_turning_radius_m", 0.70),
        rclcpp::Parameter("FollowPath.allow_in_place_rotation_with_min_radius", true),
    });
    ASSERT_EQ(res.size(), 3u);
    for (const auto& r : res) {
      EXPECT_TRUE(r.successful);
    }

    nav_msgs::msg::Path path;
    path.header.frame_id = "odom";
    for (int i = 0; i <= 40; ++i) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header.frame_id = "odom";
      ps.pose.position.x = 1.0 + 0.05 * i;
      ps.pose.position.y = 2.5;
      ps.pose.orientation.w = 1.0;
      path.poses.push_back(ps);
    }
    controller->setPlan(path);

    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "odom";
    pose.pose.position.x = 1.0;
    pose.pose.position.y = 2.5;
    pose.pose.orientation.w = 1.0;
    geometry_msgs::msg::Twist vel;
    for (int i = 0; i < 10; ++i) {
      const auto cmd = controller->computeVelocityCommands(pose, vel, nullptr);
      EXPECT_LE(cmd.twist.linear.x, 0.12 + 1e-6);
    }

    // Place a LETHAL obstacle offset laterally where robot center is clear (0)
    // but a rectangular footprint corner (+0.394, +0.224) will strike it during forward rollout.
    std::vector<geometry_msgs::msg::Point> rect_fp(4);
    rect_fp[0].x = 0.394;  rect_fp[0].y = 0.224;
    rect_fp[1].x = 0.394;  rect_fp[1].y = -0.224;
    rect_fp[2].x = -0.394; rect_fp[2].y = -0.224;
    rect_fp[3].x = -0.394; rect_fp[3].y = 0.224;
    (*local_costmap_)->setRobotFootprint(rect_fp);

    unsigned int obs_mx = 0, obs_my = 0;
    ASSERT_TRUE(cm->worldToMap(1.42, 2.72, obs_mx, obs_my));
    cm->setCost(obs_mx, obs_my, nav2_costmap_2d::LETHAL_OBSTACLE);

    EXPECT_THROW(
        controller->computeVelocityCommands(pose, vel, nullptr),
        nav2_core::NoValidControl);

    // Also verify in-place rotation checks rectangular footprint sweep against lethal obstacles.
    cm->resetMap(0, 0, cm->getSizeInCellsX(), cm->getSizeInCellsY());
    // Robot at (1.0, 2.5) facing +pi (180 deg away from +X path) -> triggers in-place spin.
    geometry_msgs::msg::PoseStamped rev_pose;
    rev_pose.header.frame_id = "odom";
    rev_pose.pose.position.x = 1.0;
    rev_pose.pose.position.y = 2.5;
    rev_pose.pose.orientation.z = 1.0;
    rev_pose.pose.orientation.w = 0.0;
    // Place lethal obstacle just ahead of the rotating rectangular corner sweep at yaw=pi.
    // At yaw=pi, corners are at (1.0 +/- 0.394, 2.5 +/- 0.224); rotating either CCW or CW
    // sweeps the (+/-0.394, +0.224) corner into (1.0 +/- 0.37, 2.75).
    ASSERT_TRUE(cm->worldToMap(1.37, 2.75, obs_mx, obs_my));
    cm->setCost(obs_mx, obs_my, nav2_costmap_2d::LETHAL_OBSTACLE);
    ASSERT_TRUE(cm->worldToMap(0.63, 2.75, obs_mx, obs_my));
    cm->setCost(obs_mx, obs_my, nav2_costmap_2d::LETHAL_OBSTACLE);
    bool threw_on_spin = false;
    for (int k = 0; k < 40; ++k) {
      try {
        (void)controller->computeVelocityCommands(rev_pose, vel, nullptr);
      } catch (const nav2_core::NoValidControl&) {
        threw_on_spin = true;
        break;
      }
    }
    EXPECT_TRUE(threw_on_spin);

    cm->resetMap(0, 0, cm->getSizeInCellsX(), cm->getSizeInCellsY());
    controller->deactivate();
    controller->cleanup();
    controller.reset();
  }
}

TEST_F(NavPluginsFixture, ClearanceSlowdownKeepsCreepVelocityAbovePivotDeadband) {
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_clearance_creep_floor");
  auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  auto controller = loader.createSharedInstance("umeonigiri_autonomy::ExactPathTracker");
  controller->configure(node, "FollowPath", tf_buf, *local_costmap_);
  controller->activate();

  auto* cm = (*local_costmap_)->getCostmap();
  ASSERT_NE(cm, nullptr);
  cm->resetMap(0, 0, cm->getSizeInCellsX(), cm->getSizeInCellsY());
  const auto params = node->set_parameters({
      rclcpp::Parameter("FollowPath.max_linear_vel", 0.02),
      rclcpp::Parameter("FollowPath.min_linear_vel", 0.02),
      rclcpp::Parameter("FollowPath.max_linear_accel", 1.0),
      rclcpp::Parameter("FollowPath.goal_xy_tolerance", 0.01),
      rclcpp::Parameter("FollowPath.actuator_lag_s", 0.0),
      rclcpp::Parameter("FollowPath.min_turning_radius_m", 0.0),
  });
  for (const auto& result : params) EXPECT_TRUE(result.successful);

  nav_msgs::msg::Path path;
  path.header.frame_id = "odom";
  for (int i = 0; i <= 40; ++i) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = "odom";
    ps.pose.position.x = 1.0 + 0.05 * i;
    ps.pose.position.y = 2.5;
    ps.pose.orientation.w = 1.0;
    path.poses.push_back(ps);
  }
  controller->setPlan(path);

  unsigned int mx = 0, my = 0;
  ASSERT_TRUE(cm->worldToMap(1.02, 2.5, mx, my));
  cm->setCost(mx, my, 230);
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.pose.position.x = 1.0;
  pose.pose.position.y = 2.5;
  pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist measured;
  geometry_msgs::msg::TwistStamped cmd;
  for (int i = 0; i < 30; ++i) {
    cmd = controller->computeVelocityCommands(pose, measured, nullptr);
  }
  EXPECT_GE(cmd.twist.linear.x, 0.015);
  EXPECT_LE(cmd.twist.linear.x, 0.02 + 1e-6);

  cm->resetMap(0, 0, cm->getSizeInCellsX(), cm->getSizeInCellsY());
  controller->deactivate();
  controller->cleanup();
  controller.reset();
}

TEST_F(NavPluginsFixture, ClearanceSlowdownFloorsScaledVelocityBelowPivotDeadband) {
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_clearance_creep_floor_low");
  auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  auto controller = loader.createSharedInstance("umeonigiri_autonomy::ExactPathTracker");
  controller->configure(node, "FollowPath", tf_buf, *local_costmap_);
  controller->activate();

  auto* cm = (*local_costmap_)->getCostmap();
  ASSERT_NE(cm, nullptr);
  cm->resetMap(0, 0, cm->getSizeInCellsX(), cm->getSizeInCellsY());
  const auto params = node->set_parameters({
      rclcpp::Parameter("FollowPath.max_linear_vel", 0.019),
      rclcpp::Parameter("FollowPath.min_linear_vel", 0.019),
      rclcpp::Parameter("FollowPath.max_linear_accel", 1.0),
      rclcpp::Parameter("FollowPath.goal_xy_tolerance", 0.01),
      rclcpp::Parameter("FollowPath.actuator_lag_s", 0.0),
      rclcpp::Parameter("FollowPath.min_turning_radius_m", 0.0),
  });
  for (const auto& result : params) EXPECT_TRUE(result.successful);

  nav_msgs::msg::Path path;
  path.header.frame_id = "odom";
  for (int i = 0; i <= 40; ++i) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = "odom";
    ps.pose.position.x = 1.0 + 0.05 * i;
    ps.pose.position.y = 2.5;
    ps.pose.orientation.w = 1.0;
    path.poses.push_back(ps);
  }
  controller->setPlan(path);

  unsigned int mx = 0, my = 0;
  ASSERT_TRUE(cm->worldToMap(1.02, 2.5, mx, my));
  cm->setCost(mx, my, 252);
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.pose.position.x = 1.0;
  pose.pose.position.y = 2.5;
  pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist measured;
  geometry_msgs::msg::TwistStamped cmd;
  for (int i = 0; i < 30; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    cmd = controller->computeVelocityCommands(pose, measured, nullptr);
  }
  // Scaled speed is ~0.019 * 0.507 < 0.010, below the 4WS pivot threshold, and must
  // still be raised to the 0.015 creep floor instead of stalling.
  EXPECT_GE(cmd.twist.linear.x, 0.015);
  EXPECT_LE(cmd.twist.linear.x, 0.019 + 1e-6);

  cm->resetMap(0, 0, cm->getSizeInCellsX(), cm->getSizeInCellsY());
  controller->deactivate();
  controller->cleanup();
  controller.reset();
}

TEST_F(NavPluginsFixture, ExactPathTrackerPublishesDebugTelemetryWhenSubscribed) {
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  {
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_tracker_telem_node");
    auto sub_node = std::make_shared<rclcpp::Node>("test_tracker_telem_sub");
    auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    auto controller = loader.createSharedInstance("umeonigiri_autonomy::ExactPathTracker");

    std::string latest_payload;
    auto sub = sub_node->create_subscription<std_msgs::msg::String>(
        "/exact_path_tracker/telemetry", rclcpp::QoS(10).best_effort(),
        [&](const std_msgs::msg::String::SharedPtr msg) {
          latest_payload = msg->data;
        });

    controller->configure(node, "FollowPath", tf_buf, *local_costmap_);
    controller->activate();

    nav_msgs::msg::Path path;
    path.header.frame_id = "odom";
    for (int i = 0; i <= 20; ++i) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header.frame_id = "odom";
      ps.pose.position.x = 1.0 + 0.05 * i;
      ps.pose.position.y = 2.5;
      ps.pose.orientation.w = 1.0;
      path.poses.push_back(ps);
    }
    controller->setPlan(path);

    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "odom";
    pose.pose.position.x = 1.0;
    pose.pose.position.y = 2.55;
    pose.pose.orientation.w = 1.0;
    geometry_msgs::msg::Twist vel;

    for (int attempt = 0; attempt < 20 && latest_payload.empty(); ++attempt) {
      (void)controller->computeVelocityCommands(pose, vel, nullptr);
      rclcpp::spin_some(sub_node);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    ASSERT_FALSE(latest_payload.empty());
    EXPECT_NE(latest_payload.find("\"cte\":"), std::string::npos);
    EXPECT_NE(latest_payload.find("\"heading_err\":"), std::string::npos);
    EXPECT_NE(latest_payload.find("\"rem_dist\":"), std::string::npos);
    EXPECT_NE(latest_payload.find("\"clearance_scale\":"), std::string::npos);
    EXPECT_NE(latest_payload.find("\"rot_start\":"), std::string::npos);
    EXPECT_NE(latest_payload.find("\"blocked\":false"), std::string::npos);

    controller->deactivate();
    controller->cleanup();
    controller.reset();
    sub.reset();
  }
}

}  // namespace
