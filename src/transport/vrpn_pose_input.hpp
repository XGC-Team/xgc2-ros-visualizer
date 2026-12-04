#pragma once

#include <geometry_msgs/PoseStamped.h>
#include <cstddef>
#include <cstdint>
#include <string>

namespace xgc2_ros_visualizer {
std::string vrpnPoseKey(const std::string& source, const std::string& tracker,
                        const std::string& sensor);
bool decodeVrpnPose(const std::uint8_t* bytes, std::size_t size,
                    geometry_msgs::PoseStamped* pose);
}  // namespace xgc2_ros_visualizer
