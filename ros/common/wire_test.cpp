// Copyright 2026 HSIO contributors
#if HSIO_ROS == 1
#include <ros/ros.h>
#else
#include <rclcpp/rclcpp.hpp>
#endif

#include <chrono>
#include <deque>
#include <exception>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "ros/common/test_stream.hpp"

namespace hsio::bridge::test {
namespace {
using std::chrono_literals::operator""ms;
using std::chrono_literals::operator""s;

class Wire {
 public:
  Wire() {
#if HSIO_ROS == 1
    input_ = node_.advertise<Imu>("imu/data_raw", 200);
    odom_ = node_.subscribe<Odom>("odom", 200, &Wire::onOdom, this,
                                  ros::TransportHints().tcpNoDelay());
    diagnostics_ =
        node_.subscribe<Diagnostics>("diagnostics", 200, &Wire::onDiagnostics,
                                     this, ros::TransportHints().tcpNoDelay());
    service_ = node_.serviceClient<Reset>("reset_odometry");
#else
    input_ =
        node_->create_publisher<Imu>("imu/data_raw", rclcpp::SensorDataQoS());
    odom_ = node_->create_subscription<Odom>(
        "odom", 200,
        [this](const Odom::ConstSharedPtr m) { poses_.push_back(*m); });
    diagnostics_ = node_->create_subscription<Diagnostics>(
        "diagnostics", 200, [this](const Diagnostics::ConstSharedPtr m) {
          reports_.push_back(*m);
        });
    service_ = node_->create_client<Reset>("reset_odometry");
#endif
  }

  void run() {
    wait([this] { return connected(); }, 20s, "endpoint discovery");
    Reference observer(parsePolicy(Config{}.policy).value());
    auto stream = frames();
    // Discovery can precede a usable best-effort data path. Require stable
    // endpoint counts and a round-trip with the running node before sending
    // the first sensor sample. Do not retry or discard any measured frame.
    auto since = std::chrono::steady_clock::now();
    wait(
        [&] {
          const auto now = std::chrono::steady_clock::now();
          if (!connected()) since = now;
          return now - since >= 100ms;
        },
        5s, "stable discovery");
    stream.front().reset = true;
    int count = 0;
    for (const auto& f : stream) {
      if (f.reset) reset();
      const bool expected = observer.advance(f);
#if HSIO_ROS == 1
      input_.publish(f.message);
#else
      input_->publish(f.message);
#endif
      wait([&] { return !reports_.empty() && (!expected || !poses_.empty()); },
           3s, "messages at " + std::to_string(f.x.time));
      Output result;
      result.diagnostics = reports_.front();
      reports_.pop_front();
      if (!poses_.empty()) {
        result.odom = poses_.front();
        poses_.pop_front();
        ++count;
      }
      observer.verify(f, result, expected);
    }
    check(poses_.empty() && reports_.empty(), "extra publications");
    std::cout << "Verified " << stream.size() << " input events and " << count
              << " odometry messages including a service reset\n";
  }

 private:
  template <class Predicate>
  void wait(Predicate done,
            std::chrono::seconds timeout,
            const std::string& reason) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!done()) {
      if (std::chrono::steady_clock::now() >= deadline)
        throw std::runtime_error("timeout during " + reason);
#if HSIO_ROS == 1
      ros::spinOnce();
#else
      rclcpp::spin_some(node_);
#endif
      std::this_thread::sleep_for(1ms);
    }
  }

#if HSIO_ROS == 1
  void onOdom(const Odom::ConstPtr& m) { poses_.push_back(*m); }
  void onDiagnostics(const Diagnostics::ConstPtr& m) { reports_.push_back(*m); }

  bool connected() {
    return input_.getNumSubscribers() && odom_.getNumPublishers() &&
           diagnostics_.getNumPublishers() && service_.exists();
  }
  void reset() {
    Reset call;
    check(service_.call(call) && call.response.success, "ROS 1 reset");
  }
  ros::NodeHandle node_;
  ros::Publisher input_;
  ros::Subscriber odom_, diagnostics_;
  ros::ServiceClient service_;
#else
  bool connected() {
    return input_->get_subscription_count() && odom_->get_publisher_count() &&
           diagnostics_->get_publisher_count() && service_->service_is_ready();
  }
  void reset() {
    auto future =
        service_->async_send_request(std::make_shared<Reset::Request>());
    const auto status = rclcpp::spin_until_future_complete(node_, future, 3s);
    check(status == rclcpp::FutureReturnCode::SUCCESS && future.get()->success,
          "ROS 2 reset");
  }
  rclcpp::Node::SharedPtr node_ = std::make_shared<rclcpp::Node>("hsio_test");
  rclcpp::Publisher<Imu>::SharedPtr input_;
  rclcpp::Subscription<Odom>::SharedPtr odom_;
  rclcpp::Subscription<Diagnostics>::SharedPtr diagnostics_;
  rclcpp::Client<Reset>::SharedPtr service_;
#endif
  std::deque<Odom> poses_;
  std::deque<Diagnostics> reports_;
};

}  // namespace
}  // namespace hsio::bridge::test

int main(int argc, char** argv) {
#if HSIO_ROS == 1
  ros::init(argc, argv, "hsio_test");
#else
  rclcpp::init(argc, argv);
#endif
  int code = 0;
  try {
    hsio::bridge::test::Wire wire;
    wire.run();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    code = 1;
  }
#if HSIO_ROS == 2
  rclcpp::shutdown();
#endif
  return code;
}
