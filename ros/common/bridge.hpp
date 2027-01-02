// Copyright 2026 HSIO contributors
#pragma once

#if HSIO_ROS == 1
#include <diagnostic_msgs/DiagnosticArray.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <std_srvs/Trigger.h>
#elif HSIO_ROS == 2
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_srvs/srv/trigger.hpp>
#else
#error "Build from the ROS 1 or ROS 2 package"
#endif

#include <cstdint>
#include <optional>
#include <string>

#include "hsio/odometry.hpp"

namespace hsio::bridge {

#if HSIO_ROS == 1
using Imu = sensor_msgs::Imu;
using Odom = nav_msgs::Odometry;
using Diagnostics = diagnostic_msgs::DiagnosticArray;
using Status = diagnostic_msgs::DiagnosticStatus;
using Reset = std_srvs::Trigger;
#else
using Imu = sensor_msgs::msg::Imu;
using Odom = nav_msgs::msg::Odometry;
using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
using Status = diagnostic_msgs::msg::DiagnosticStatus;
using Reset = std_srvs::srv::Trigger;
#endif

struct Config {
  std::string policy = kDefaultPolicy.name;
  std::string parent = "odom";
  std::string child = "imu_link";
  int depth = 200;
};

struct Output {
  std::optional<Odom> odom;
  Diagnostics diagnostics;
};

// Called serially on the node's main callback queue. No ROS clock is read.
class Bridge {
 public:
  explicit Bridge(const Config& config);
  Output process(const Imu& message, std::uint64_t loss_reports = 0);
  void reset();

 private:
  Config config_;
  Policy policy_;
  Odometry estimator_;
  std::uint64_t offset_ = 0, received_ = 0, invalid_ = 0;
  std::uint64_t late_ = 0, gaps_ = 0, resets_ = 0;
};

}  // namespace hsio::bridge
