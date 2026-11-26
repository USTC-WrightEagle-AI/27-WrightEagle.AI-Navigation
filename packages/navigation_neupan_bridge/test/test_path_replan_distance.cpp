#include <array>
#include <initializer_list>

#include <gtest/gtest.h>
#include "navigation_neupan_bridge/path_replan_distance.hpp"
#include "navigation_neupan_bridge/route_update_gate.hpp"
using namespace navigation_neupan_bridge;
TEST(PathReplanDistance, PrefixProgressDoesNotResetSparseRoute) {
 nav_msgs::msg::Path route;
 geometry_msgs::msg::PoseStamped pose;
 route.poses.push_back(pose); pose.pose.position.x=2; route.poses.push_back(pose);
 geometry_msgs::msg::Point p; p.x=1;
 EXPECT_NEAR(distanceToRoute(p,route),0.0,1e-9);
 p.y=0.10; EXPECT_LT(distanceToRoute(p,route),0.15);
 p.y=0.18; EXPECT_GT(distanceToRoute(p,route),0.15);
}
TEST(PathReplanDistance, DuplicateRotationPosesAndRouteEnd) {
 nav_msgs::msg::Path route; geometry_msgs::msg::PoseStamped pose;
 route.poses.push_back(pose); route.poses.push_back(pose);
 geometry_msgs::msg::Point p; p.x=0.3;
 EXPECT_NEAR(distanceToRoute(p,route),0.3,1e-9);
 pose.pose.position.x=1; route.poses.push_back(pose); p.x=1.2;
 EXPECT_NEAR(distanceToRoute(p,route),0.2,1e-9);
}

TEST(PathReplanDistance, DetectsBendAheadOfUnchangedStart) {
 nav_msgs::msg::Path current, candidate;
 geometry_msgs::msg::PoseStamped pose;
 current.poses.push_back(pose);
 pose.pose.position.x=2; current.poses.push_back(pose);
 pose.pose.position.x=0; candidate.poses.push_back(pose);
 pose.pose.position.x=0.4; candidate.poses.push_back(pose);
 pose.pose.position.x=0.6; pose.pose.position.y=0.3; candidate.poses.push_back(pose);
 EXPECT_GT(forwardRouteDeviation(candidate,current),0.15);
}
TEST(PathReplanDistance, PrefixTrimmingAndTinyReplanStayStable) {
 nav_msgs::msg::Path current, candidate;
 geometry_msgs::msg::PoseStamped pose;
 current.poses.push_back(pose);
 pose.pose.position.x=2; current.poses.push_back(pose);
 pose.pose.position.x=0.5; pose.pose.position.y=0.02; candidate.poses.push_back(pose);
 pose.pose.position.x=1.5; candidate.poses.push_back(pose);
 EXPECT_LT(forwardRouteDeviation(candidate,current),0.15);
}

namespace
{
nav_msgs::msg::Path makePath(std::initializer_list<std::array<double, 3>> knots)
{
  nav_msgs::msg::Path path;
  for (const auto & knot : knots) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = knot[0];
    pose.pose.position.y = knot[1];
    pose.pose.orientation.z = std::sin(knot[2] * 0.5);
    pose.pose.orientation.w = std::cos(knot[2] * 0.5);
    path.poses.push_back(pose);
  }
  return path;
}

bool shouldUpdate(
  const nav_msgs::msg::Path & old, const nav_msgs::msg::Path & candidate,
  double x, double y)
{
  geometry_msgs::msg::Pose robot;
  robot.position.x = x;
  robot.position.y = y;
  return routeChangesAhead(candidate, old, robot, 0.05, 2.5);
}
}  // namespace

TEST(RouteUpdate, UsesFirstMaterialCandidateAfterDeviation)
{
  const auto old = makePath({{0, 0, 0}, {3, 0, 0}});
  const auto candidate = makePath({{0.5, 0.5, 0}, {1.5, 0.5, 0}, {3, 0, 0}});
  EXPECT_TRUE(shouldUpdate(old, candidate, 0.5, 0.5));
}

TEST(RouteUpdate, TrimmingAndOneCellDoNotReplaceTheRoute)
{
  const auto old = makePath({{0, 0, 0}, {3, 0, 0}});
  const auto candidate = makePath({{1, 0.05, 0}, {2, 0.05, 0}, {3, 0, 0}});
  EXPECT_FALSE(shouldUpdate(old, candidate, 1, 0));
}

TEST(RouteUpdate, DetectsChangeAheadDespiteSharedStart)
{
  const auto old = makePath({{0, 0, 0}, {3, 0, 0}});
  const auto candidate = makePath({{0, 0, 0}, {0.5, 0, 0}, {1, 0.3, 0}, {3, 0, 0}});
  EXPECT_TRUE(shouldUpdate(old, candidate, 0, 0));
}

TEST(RouteUpdate, DefersAChangeBeyondTheCurrentPreview)
{
  const auto old = makePath({{0, 0, 0}, {5, 0, 0}});
  const auto candidate = makePath({{0, 0, 0}, {3, 0, 0}, {4, 0.3, 0}, {5, 0, 0}});
  EXPECT_FALSE(shouldUpdate(old, candidate, 0, 0));
  EXPECT_TRUE(shouldUpdate(old, candidate, 1.5, 0));
}

TEST(RouteUpdate, DetectsReverseOnTheSameCenterline)
{
  const double pi = std::acos(-1.0);
  const auto old = makePath({{0, 0, 0}, {3, 0, 0}});
  const auto candidate = makePath({{0, 0, pi}, {3, 0, 0}});
  EXPECT_TRUE(shouldUpdate(old, candidate, 0, 0));
}

TEST(RouteUpdate, DetectsInPlaceRotationBeforeTranslation)
{
  const auto old = makePath({{0, 0, 0}, {3, 0, 0}});
  const auto candidate = makePath({{0, 0, 1.0}, {0, 0, 0}, {3, 0, 0}});
  EXPECT_TRUE(shouldUpdate(old, candidate, 0, 0));
}
