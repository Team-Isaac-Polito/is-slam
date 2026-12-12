//=================================================================================================
// Copyright (c) 2012, Gregor Gebhardt, TU Darmstadt
// All rights reserved.
// ...
// Modifications for ROS2 by Team ISAAC, Politecnico di Torino, 2026

#include <is_geotiff/map_writer_interface.h>
#include <is_geotiff/map_writer_plugin_interface.h>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace is_geotiff_plugins
{

using namespace is_geotiff;

class TrajectoryMapWriter : public MapWriterPluginInterface
{
public:
  TrajectoryMapWriter();
  ~TrajectoryMapWriter();

  void initialize(const std::string& name) override;
  void draw(MapWriterInterface *interface) override;

protected:
  void trajectoryCallback(const nav_msgs::msg::Path::SharedPtr msg);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr trajectory_sub_;
  nav_msgs::msg::Path::SharedPtr latest_trajectory_;
  std::mutex trajectory_mutex_;
  std::atomic<bool> running_;
  std::thread spin_thread_;
  bool initialized_;
  std::string trajectory_topic_;
  int path_color_r_;
  int path_color_g_;
  int path_color_b_;
};

TrajectoryMapWriter::TrajectoryMapWriter()
    : running_(false), initialized_(false)
{}

TrajectoryMapWriter::~TrajectoryMapWriter()
{
  running_ = false;
  if (spin_thread_.joinable()) {
    spin_thread_.join();
  }
}

void TrajectoryMapWriter::initialize(const std::string& name)
{
  (void)name;

  node_ = std::make_shared<rclcpp::Node>("trajectory_map_writer");

  node_->declare_parameter<std::string>("trajectory_topic", "trajectory");
  node_->declare_parameter<int>("path_color_r", 120);
  node_->declare_parameter<int>("path_color_g", 0);
  node_->declare_parameter<int>("path_color_b", 140);

  node_->get_parameter("trajectory_topic", trajectory_topic_);
  node_->get_parameter("path_color_r", path_color_r_);
  node_->get_parameter("path_color_g", path_color_g_);
  node_->get_parameter("path_color_b", path_color_b_);

  auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
  trajectory_sub_ = node_->create_subscription<nav_msgs::msg::Path>(
      trajectory_topic_, qos,
      std::bind(&TrajectoryMapWriter::trajectoryCallback, this, std::placeholders::_1));

  running_ = true;
  spin_thread_ = std::thread([this]() {
    while (running_ && rclcpp::ok()) {
      rclcpp::spin_some(node_);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  });

  initialized_ = true;
  RCLCPP_INFO(node_->get_logger(), "Successfully initialized is_geotiff MapWriter plugin %s.", name.c_str());
}

void TrajectoryMapWriter::trajectoryCallback(const nav_msgs::msg::Path::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(trajectory_mutex_);
  latest_trajectory_ = msg;
}

void TrajectoryMapWriter::draw(MapWriterInterface *interface)
{
  if (!initialized_) return;

  nav_msgs::msg::Path::SharedPtr trajectory_msg;
  {
    std::lock_guard<std::mutex> lock(trajectory_mutex_);
    trajectory_msg = latest_trajectory_;
  }

  if (!trajectory_msg || trajectory_msg->poses.empty()) {
    RCLCPP_DEBUG(node_->get_logger(), "No trajectory received on %s yet", trajectory_topic_.c_str());
    return;
  }

  const auto& traj_vector = trajectory_msg->poses;
  size_t size = traj_vector.size();

  std::vector<Eigen::Vector2f> pointVec;
  pointVec.reserve(size);

  for (size_t i = 0; i < size; ++i) {
    const auto& pose = traj_vector[i].pose.position;
    pointVec.emplace_back(static_cast<float>(pose.x), static_cast<float>(pose.y));
  }

  const auto& q = traj_vector[0].pose.orientation;
  double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  float start_yaw_deg = static_cast<float>(std::atan2(siny_cosp, cosy_cosp) * 180.0 / M_PI);

  Eigen::Vector3f startVec(pointVec[0].x(), pointVec[0].y(), start_yaw_deg);
  interface->drawPath(startVec, pointVec, path_color_r_, path_color_g_, path_color_b_);
}

} // namespace

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(is_geotiff_plugins::TrajectoryMapWriter, is_geotiff::MapWriterPluginInterface)
