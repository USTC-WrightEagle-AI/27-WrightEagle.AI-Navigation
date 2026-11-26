#ifndef NAVIGATION_NEUPAN_BRIDGE__ROUTE_UPDATE_GATE_HPP_
#define NAVIGATION_NEUPAN_BRIDGE__ROUTE_UPDATE_GATE_HPP_

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "navigation_neupan_bridge/path_replan_distance.hpp"

namespace navigation_neupan_bridge
{
namespace route_update
{

struct Segment
{
  geometry_msgs::msg::Point start;
  geometry_msgs::msg::Point end;
  int direction;
};

inline double yaw(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w*q.z + q.x*q.y), 1.0 - 2.0 * (q.y*q.y + q.z*q.z));
}

inline double projection(const geometry_msgs::msg::Point & point, const Segment & segment)
{
  const double dx = segment.end.x - segment.start.x;
  const double dy = segment.end.y - segment.start.y;
  const double squared_length = dx*dx + dy*dy;
  return squared_length > 1e-12 ?
    std::clamp(((point.x-segment.start.x)*dx + (point.y-segment.start.y)*dy) /
      squared_length, 0.0, 1.0) : 0.0;
}

inline geometry_msgs::msg::Point interpolate(const Segment & segment, double t)
{
  auto point = segment.start;
  point.x += t * (segment.end.x - segment.start.x);
  point.y += t * (segment.end.y - segment.start.y);
  return point;
}

inline double distance(
  const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b)
{
  return std::hypot(a.x-b.x, a.y-b.y);
}

inline std::vector<Segment> forwardSection(
  const nav_msgs::msg::Path & route, const geometry_msgs::msg::Pose & pose, double length)
{
  std::vector<Segment> segments;
  std::size_t nearest = 0;
  double fraction = 0.0;
  double minimum = std::numeric_limits<double>::infinity();
  for (std::size_t i = 1; i < route.poses.size(); ++i) {
    const auto & start = route.poses[i - 1].pose;
    const auto & end = route.poses[i].pose;
    if (distance(start.position, end.position) <= 1e-6) {continue;}
    const double heading = std::atan2(end.position.y-start.position.y,
      end.position.x-start.position.x);
    const int direction = std::cos(heading-yaw(start.orientation)) >= 0.0 ? 1 : -1;
    segments.push_back({start.position, end.position, direction});
    const auto & segment = segments.back();
    const double t = projection(pose.position, segment);
    const double offset = distance(pose.position, interpolate(segment, t));
    if (offset < minimum) {
      nearest = segments.size() - 1;
      fraction = t;
      minimum = offset;
    }
  }
  if (segments.empty()) {return segments;}
  segments.erase(segments.begin(), segments.begin() + nearest);
  segments.front().start = interpolate(segments.front(), fraction);
  std::size_t count = 0;
  for (auto & segment : segments) {
    const double span = distance(segment.start, segment.end);
    if (span > length) {segment.end = interpolate(segment, length / span);}
    ++count;
    length -= span;
    if (length <= 0.0) {break;}
  }
  segments.resize(count);
  return segments;
}

inline bool sectionDiffers(
  const std::vector<Segment> & route, const std::vector<Segment> & other, double grid)
{
  double progress = 0.0;
  for (const auto & segment : route) {
    const double length = distance(segment.start, segment.end);
    const auto samples = std::max(1, static_cast<int>(std::ceil(length / grid)));
    for (int sample = 1; sample <= samples; ++sample) {
      const double t = static_cast<double>(sample) / samples;
      const auto point = interpolate(segment, t);
      // Leave the first cell to robot pose/connector quantization.
      if (progress + length*t <= grid) {continue;}
      double nearest = std::numeric_limits<double>::infinity();
      double same_direction = std::numeric_limits<double>::infinity();
      for (const auto & reference : other) {
        const double offset = distance(point, interpolate(reference, projection(point, reference)));
        nearest = std::min(nearest, offset);
        const double direction_alignment =
          (segment.end.x-segment.start.x)*(reference.end.x-reference.start.x) +
          (segment.end.y-segment.start.y)*(reference.end.y-reference.start.y);
        if (segment.direction == reference.direction && direction_alignment > 0.0) {
          same_direction = std::min(same_direction, offset);
        }
      }
      if (nearest > grid + 1e-9 || same_direction > grid + 1e-9) {return true;}
    }
    progress += length;
  }
  return false;
}

inline double initialTurn(
  const nav_msgs::msg::Path & route, const geometry_msgs::msg::Point & position, double grid)
{
  double turn = 0.0;
  for (std::size_t i = 1; i < route.poses.size(); ++i) {
    const auto & a = route.poses[i-1].pose;
    const auto & b = route.poses[i].pose;
    if (distance(a.position, b.position) > 1e-6 ||
      distance(a.position, position) > grid) {break;}
    const double delta = yaw(b.orientation) - yaw(a.orientation);
    turn += std::atan2(std::sin(delta), std::cos(delta));
  }
  return turn;
}

}  // namespace route_update

inline bool routeChangesAhead(
  const nav_msgs::msg::Path & candidate, const nav_msgs::msg::Path & published,
  const geometry_msgs::msg::Pose & pose, double grid, double lookahead)
{
  if (candidate.poses.empty() || published.poses.empty() ||
    !std::isfinite(grid) || grid <= 0.0 || !std::isfinite(lookahead) || lookahead <= grid)
  {return false;}
  using namespace route_update;
  const double turn_difference = initialTurn(candidate, pose.position, grid) -
    initialTurn(published, pose.position, grid);
  if (std::abs(turn_difference) > grid / lookahead) {return true;}
  const auto next = forwardSection(candidate, pose, lookahead);
  const auto current = forwardSection(published, pose, lookahead);
  if (next.empty() || current.empty()) {return next.empty() != current.empty();}
  return sectionDiffers(next, current, grid) || sectionDiffers(current, next, grid);
}

}  // namespace navigation_neupan_bridge

#endif  // NAVIGATION_NEUPAN_BRIDGE__ROUTE_UPDATE_GATE_HPP_
