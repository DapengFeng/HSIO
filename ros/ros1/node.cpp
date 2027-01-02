// Copyright 2026 HSIO contributors
#include <ros/ros.h>

#include <cstdint>
#include <exception>
#include <optional>

#include "ros/common/bridge.hpp"

namespace hsio::bridge {
namespace {

Config parameters() {
  ros::NodeHandle priv("~");
  Config result;
  priv.param("policy", result.policy, result.policy);
  priv.param("odom_frame", result.parent, result.parent);
  priv.param("imu_frame", result.child, result.child);
  priv.param("queue_depth", result.depth, result.depth);
  return result;
}

class Node {
 public:
  explicit Node(const Config& config) : bridge_(config) {
    odom_ = node_.advertise<Odom>("odom", config.depth);
    diagnostics_ = node_.advertise<Diagnostics>("diagnostics", config.depth);
    service_ = node_.advertiseService("reset_odometry", &Node::reset, this);
    input_ = node_.subscribe("imu/data_raw", config.depth, &Node::push, this,
                             ros::TransportHints().tcpNoDelay());
  }

 private:
  // roscpp requires a writable service response by reference.
  // NOLINTNEXTLINE(runtime/references)
  bool reset(Reset::Request&, Reset::Response& response) {
    bridge_.reset();
    sequence_.reset();
    response.success = true;
    response.message = "Waiting for a fresh IMU segment";
    return true;
  }

  void push(const Imu::ConstPtr& message) {
    // A single publisher is assumed. A sequence reset is not a packet count.
    const auto seq = message->header.seq;
    if (sequence_) {
      const std::uint32_t delta = seq - *sequence_;
      if (delta > 1 && delta < (1u << 31)) losses_ += delta - 1;
    }
    sequence_ = seq;
    const auto out = bridge_.process(*message, losses_);
    if (out.odom) odom_.publish(*out.odom);
    diagnostics_.publish(out.diagnostics);
  }

  ros::NodeHandle node_;
  Bridge bridge_;
  ros::Subscriber input_;
  ros::Publisher odom_, diagnostics_;
  ros::ServiceServer service_;
  std::optional<std::uint32_t> sequence_;
  std::uint64_t losses_ = 0;
};

}  // namespace
}  // namespace hsio::bridge

int main(int argc, char** argv) {
  ros::init(argc, argv, "hsio");
  try {
    ros::NodeHandle handle;
    hsio::bridge::Node node(hsio::bridge::parameters());
    ros::spin();
  } catch (const std::exception& e) {
    ROS_ERROR("hsio: %s", e.what());
    return 1;
  }
}
