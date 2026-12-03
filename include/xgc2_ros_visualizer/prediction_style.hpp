#pragma once

#include <nav_msgs/Path.h>
#include <visualization_msgs/MarkerArray.h>

namespace xgc2_ros_visualizer {

// Fig. 11a display geometry for a single prediction topic. The stage cuts
// approximate the author's figure by arc length. They are not solver stages.
visualization_msgs::MarkerArray makeFig11Prediction(const nav_msgs::Path& path);

// Stateful overload for live relays: applies Schmitt-trigger hysteresis around
// minimumArcLengthMeters (show at >= minimumArcLengthMeters, hide only below
// 0.5 * minimumArcLengthMeters or on an invalid path) to avoid boundary flicker.
// Passing nullptr behaves like the stateless 1-argument overload.
visualization_msgs::MarkerArray makeFig11Prediction(const nav_msgs::Path& path, bool* line_visible);

}  // namespace xgc2_ros_visualizer
