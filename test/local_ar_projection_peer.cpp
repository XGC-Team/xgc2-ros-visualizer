#include <cmath>
#include <string>
#include <utility>

#include <ros/ros.h>
#include <xgc/v1/message.pb.h>
#include <xgc2_ros1_robot_adapter/localization_projection.hpp>
#include <xgc2_ros1_robot_adapter/zenoh_localization_input.hpp>

// Test peer: the installed adapter SDK owns wire decoding and calibrated SE(3).
int main(int argc, char** argv) {
  ros::init(argc, argv, "station_projection_test_peer");
  if (argc != 2) return 2;
  ros::NodeHandle node;
  auto output = node.advertise<geometry_msgs::PoseStamped>("/station/projected_pose", 1);
  namespace adapter = xgc2_ros1_robot_adapter;
  adapter::LocalizationProjectionConfig calibration;
  calibration.has_extrinsic = true;
  calibration.marker_from_body_translation = {{1.0, 0.5, -0.25}};
  const double half = std::sqrt(0.5);
  calibration.marker_from_body_rotation = {{half, 0.0, 0.0, half}};
  calibration.offset_x = 1.0;
  calibration.offset_y = 2.0;
  calibration.offset_z = 3.0;

  adapter::ZenohLocalizationBinding binding;
  binding.endpoint = argv[1];
  binding.source = "station";
  binding.tracker = "marker7";
  binding.sensor = 2;
  adapter::ZenohLocalizationInput::Callbacks callbacks;
  callbacks.pose = [&](const adapter::ZenohPoseSample& sample) {
    if (sample.clock_domain != xgc::v1::CLOCK_DOMAIN_UNIX || sample.report_time_nanos <= 0)
      return;
    geometry_msgs::PoseStamped marker;
    // The raw Protobuf carries a clock and no ROS frame. This fixture's source
    // is registered in world, matching the selected adapter binding's frame.
    marker.header.frame_id = "world";
    marker.header.stamp.fromNSec(static_cast<uint64_t>(sample.report_time_nanos));
    marker.pose.position.x = sample.position[0];
    marker.pose.position.y = sample.position[1];
    marker.pose.position.z = sample.position[2];
    marker.pose.orientation.x = sample.orientation[0];
    marker.pose.orientation.y = sample.orientation[1];
    marker.pose.orientation.z = sample.orientation[2];
    marker.pose.orientation.w = sample.orientation[3];
    geometry_msgs::PoseStamped body;
    if (adapter::projectLocalizationPose(marker, calibration, &body)) output.publish(body);
  };
  std::string error;
  auto input = adapter::ZenohLocalizationInput::Open(binding, std::move(callbacks), &error);
  if (!input) return 1;
  ros::spin();
  input->Stop();
  return 0;
}
