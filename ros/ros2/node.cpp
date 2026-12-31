// Copyright 2026 HSIO contributors
#include <cstdint>
#include <exception>
#include <memory>
#include <rclcpp/rclcpp.hpp>

#include "ros/common/bridge.hpp"

namespace hsio::bridge {
namespace {
class Node : public rclcpp::Node {
 public:
  Node()
      : rclcpp::Node("hsio"),
        config_(parameters()),
        bridge_(config_),
        odom_(create_publisher<Odom>("odom", config_.depth)),
        diagnostics_(
            create_publisher<Diagnostics>("diagnostics", config_.depth)) {
    const auto depth = static_cast<size_t>(config_.depth);
    auto qos = rclcpp::SensorDataQoS();
    qos.keep_last(depth);
    rclcpp::SubscriptionOptions options;
    options.event_callbacks.message_lost_callback =
        [this](const rclcpp::QOSMessageLostInfo& event) {
          if (event.total_count_change > 0) losses_ += event.total_count_change;
        };
    input_ = create_subscription<Imu>(
        "imu/data_raw", qos,
        [this](const Imu::ConstSharedPtr message) {
          const auto out = bridge_.process(*message, losses_);
          if (out.odom) odom_->publish(*out.odom);
          diagnostics_->publish(out.diagnostics);
        },
        options);
    service_ = create_service<Reset>(
        "reset_odometry",
        [this](const std::shared_ptr<Reset::Request>,
               const std::shared_ptr<Reset::Response> response) {
          bridge_.reset();
          response->success = true;
          response->message = "Waiting for a fresh IMU segment";
        });
  }

 private:
  Config parameters() {
    Config cfg;
    cfg.policy = declare_parameter("policy", cfg.policy);
    cfg.parent = declare_parameter("odom_frame", cfg.parent);
    cfg.child = declare_parameter("imu_frame", cfg.child);
    cfg.depth = declare_parameter<int>("queue_depth", cfg.depth);
    return cfg;
  }

  const Config config_;
  Bridge bridge_;
  rclcpp::Subscription<Imu>::SharedPtr input_;
  rclcpp::Publisher<Odom>::SharedPtr odom_;
  rclcpp::Publisher<Diagnostics>::SharedPtr diagnostics_;
  rclcpp::Service<Reset>::SharedPtr service_;
  std::uint64_t losses_ = 0;
};
}  // namespace
}  // namespace hsio::bridge

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<hsio::bridge::Node>());
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("hsio"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
}
