#include "vrpn_pose_input.hpp"

#include "xgc2/vrpn_zenoh/v1/tracker.pb.h"

namespace xgc2_ros_visualizer {
namespace {
std::string hex(const std::string& value) {
  constexpr char digits[] = "0123456789abcdef";
  std::string encoded;
  encoded.reserve(value.size() * 2);
  for (const unsigned char byte : value) {
    encoded.push_back(digits[byte >> 4]);
    encoded.push_back(digits[byte & 0x0f]);
  }
  return encoded;
}
}  // namespace

std::string vrpnPoseKey(const std::string& source, const std::string& tracker,
                        const std::string& sensor) {
  return "xgc2/localization/vrpn/v1/" + hex(source) + "/" + hex(tracker) + "/" + sensor + "/pose";
}

bool decodeVrpnPose(const std::uint8_t* bytes, std::size_t size,
                    geometry_msgs::PoseStamped* pose) {
  xgc2::vrpn_zenoh::v1::Pose sample;
  if (!sample.ParseFromArray(bytes, static_cast<int>(size)) ||
      !sample.has_position_m() || !sample.has_orientation_xyzw()) {
    return false;
  }
  // Timestamp live display input in the same station clock as the camera.
  pose->header.stamp = ros::Time::now();
  pose->header.frame_id = "world";
  const auto& p = sample.position_m();
  const auto& q = sample.orientation_xyzw();
  pose->pose.position.x = p.x();
  pose->pose.position.y = p.y();
  pose->pose.position.z = p.z();
  pose->pose.orientation.x = q.x();
  pose->pose.orientation.y = q.y();
  pose->pose.orientation.z = q.z();
  pose->pose.orientation.w = q.w();
  return true;
}
}  // namespace xgc2_ros_visualizer
