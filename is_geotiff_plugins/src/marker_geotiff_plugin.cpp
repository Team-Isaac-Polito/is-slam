//=================================================================================================
// Copyright (c) 2026, Team ISAAC, Politecnico di Torino
// All rights reserved.
//=================================================================================================

#include <is_geotiff/map_writer_interface.h>
#include <is_geotiff/map_writer_plugin_interface.h>

#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

namespace is_geotiff_plugins
{

using namespace is_geotiff;

class MarkerMapWriter : public MapWriterPluginInterface
{
public:
  MarkerMapWriter();
  ~MarkerMapWriter();

  void initialize(const std::string &name) override;
  void draw(MapWriterInterface *interface) override;

protected:
  void markerCallback(const visualization_msgs::msg::MarkerArray::SharedPtr msg);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr marker_sub_;
  std::map<std::pair<std::string, int32_t>, visualization_msgs::msg::Marker> markers_;
  std::mutex markers_mutex_;
  std::atomic<bool> running_;
  std::thread spin_thread_;
  bool initialized_;
  std::string marker_topic_;
};

MarkerMapWriter::MarkerMapWriter()
    : running_(false), initialized_(false)
{
}

MarkerMapWriter::~MarkerMapWriter()
{
  running_ = false;
  if (spin_thread_.joinable()) {
    spin_thread_.join();
  }
}

void MarkerMapWriter::initialize(const std::string &name)
{
  (void)name;

  node_ = std::make_shared<rclcpp::Node>("marker_map_writer");
  node_->declare_parameter<std::string>("marker_topic", "/detection/markers");
  node_->get_parameter("marker_topic", marker_topic_);

  auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).transient_local().reliable();
  marker_sub_ = node_->create_subscription<visualization_msgs::msg::MarkerArray>(
      marker_topic_, qos,
      std::bind(&MarkerMapWriter::markerCallback, this, std::placeholders::_1));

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

void MarkerMapWriter::markerCallback(const visualization_msgs::msg::MarkerArray::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(markers_mutex_);
  for (const auto &marker : msg->markers) {
    if (marker.action == visualization_msgs::msg::Marker::DELETEALL) {
      markers_.clear();
      continue;
    }
    auto key = std::make_pair(marker.ns, marker.id);
    if (marker.action == visualization_msgs::msg::Marker::DELETE) {
      markers_.erase(key);
    } else {
      markers_[key] = marker;
    }
  }
}

void MarkerMapWriter::draw(MapWriterInterface *interface)
{
  if (!initialized_) return;

  std::map<std::pair<std::string, int32_t>, visualization_msgs::msg::Marker> snapshot;
  {
    std::lock_guard<std::mutex> lock(markers_mutex_);
    snapshot = markers_;
  }

  if (snapshot.empty()) return;

  std::map<int32_t, std::string> labels_by_id;
  for (const auto &[key, m] : snapshot) {
    if (m.ns == "detection_labels" || m.ns == "thermal_hotspot_labels") {
      labels_by_id[m.id] = m.text;
    }
  }

  for (const auto &[key, marker] : snapshot) {
    if (marker.ns == "detection_labels" || marker.ns == "thermal_hotspot_labels") {
      continue;
    }

    if (marker.header.frame_id != "map" ||
        !std::isfinite(marker.pose.position.x) ||
        !std::isfinite(marker.pose.position.y)) {
      continue;
    }

    Eigen::Vector2f coords(
        static_cast<float>(marker.pose.position.x),
        static_cast<float>(marker.pose.position.y));

    MapWriterInterface::Color color(
        static_cast<unsigned int>(marker.color.r * 255.0f),
        static_cast<unsigned int>(marker.color.g * 255.0f),
        static_cast<unsigned int>(marker.color.b * 255.0f));
    Shape shape = SHAPE_CIRCLE;

    if (marker.ns == "detections/apriltag" ||
        (marker.ns == "detections" && marker.color.r > 0.8f && marker.color.g > 0.4f && marker.color.b < 0.2f)) {
      color = MapWriterInterface::Color(255, 220, 0);
      shape = SHAPE_CIRCLE;
    } else if (marker.ns == "detections/hazmat" ||
               (marker.ns == "detections" && marker.color.r > 0.8f && marker.color.g < 0.2f && marker.color.b < 0.2f)) {
      color = MapWriterInterface::Color(255, 140, 0);
      shape = SHAPE_DIAMOND;
    } else if (marker.ns == "detections/object" ||
               marker.ns == "detections" ||
               marker.ns == "thermal_hotspots") {
      color = MapWriterInterface::Color(220, 0, 0);
      shape = SHAPE_DIAMOND;
    } else if (marker.type == visualization_msgs::msg::Marker::CUBE) {
      shape = SHAPE_DIAMOND;
    }

    std::string text;
    auto it = labels_by_id.find(marker.id);
    if (it != labels_by_id.end() && !it->second.empty()) {
      text = it->second;
    } else if (!marker.text.empty()) {
      text = marker.text;
    } else {
      text = std::to_string(marker.id);
    }

    interface->drawObjectOfInterest(coords, text, color, shape);
  }
}

} // namespace

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(is_geotiff_plugins::MarkerMapWriter, is_geotiff::MapWriterPluginInterface)
