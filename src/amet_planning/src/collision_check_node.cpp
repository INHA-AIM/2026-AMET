#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "CollisionCheck/collision_check.hpp"
#include "amet_msgs/msg/obstacle_array.hpp"
#include "rclcpp/rclcpp.hpp"

struct PathPoint
{
  double x;
  double y;
};

class CollisionCheckNode final : public rclcpp::Node
{
public:
  CollisionCheckNode()
  : Node("collision_check_node")
  {
    const auto obstacle_topic =
      declare_parameter<std::string>("obstacle_topic", "/obstacles");

    const double path_start_x =
      declare_parameter<double>("path_start_x", 0.20);
    const double path_end_x =
      declare_parameter<double>("path_end_x", 2.00);
    const double path_step_x =
      declare_parameter<double>("path_step_x", 0.10);
    const double path_y =
      declare_parameter<double>("path_y", 0.0);

    if (!std::isfinite(path_start_x) ||
      !std::isfinite(path_end_x) ||
      !std::isfinite(path_step_x) ||
      !std::isfinite(path_y) ||
      path_start_x < 0.0 ||
      path_end_x < path_start_x ||
      path_step_x <= 0.0)
    {
      throw std::invalid_argument("invalid virtual path parameters");
    }

    for (
      double x = path_start_x;
      x <= path_end_x + path_step_x * 0.5;
      x += path_step_x)
    {
      virtual_path_.push_back(PathPoint{x, path_y});
    }

    obstacle_subscription_ =
      create_subscription<amet_msgs::msg::ObstacleArray>(
      obstacle_topic,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
      std::bind(
        &CollisionCheckNode::OnObstacles,
        this,
        std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "Collision probe ready: topic=%s, path=(%.2f, %.2f) to "
      "(%.2f, %.2f), step=%.2f",
      obstacle_topic.c_str(),
      path_start_x,
      path_y,
      path_end_x,
      path_y,
      path_step_x);
  }

private:
  void OnObstacles(
    const amet_msgs::msg::ObstacleArray::ConstSharedPtr message)
  {
    if (!message->header.frame_id.empty() &&
      message->header.frame_id != "base_link")
    {
      RCLCPP_WARN(
        get_logger(),
        "Ignoring unsupported frame: %s",
        message->header.frame_id.c_str());
      return;
    }

    bool collision = false;
    std::size_t collision_obstacle_index = 0;
    std::size_t collision_path_index = 0;
    Obstacle2D collision_obstacle{};

    for (
      std::size_t obstacle_index = 0;
      obstacle_index < message->obstacles.size();
      ++obstacle_index)
    {
      const auto & source = message->obstacles[obstacle_index];

      if (!std::isfinite(source.x) ||
        !std::isfinite(source.y) ||
        !std::isfinite(source.radius) ||
        source.radius < 0.0F)
      {
        RCLCPP_WARN(
          get_logger(),
          "Ignoring invalid obstacle at index %zu",
          obstacle_index);
        continue;
      }

      const Obstacle2D obstacle{
        static_cast<int>(obstacle_index),
        source.x,
        source.y,
        source.radius
      };

      for (
        std::size_t path_index = 0;
        path_index < virtual_path_.size();
        ++path_index)
      {
        const auto & path_point = virtual_path_[path_index];

        if (IsCollision(path_point.x, path_point.y, obstacle)) {
          collision = true;
          collision_obstacle_index = obstacle_index;
          collision_path_index = path_index;
          collision_obstacle = obstacle;
          break;
        }
      }

      if (collision) {
        break;
      }
    }

    // 같은 상태가 계속되면 반복 로그를 출력하지 않는다.
    if (state_received_ && collision == collision_detected_) {
      return;
    }

    state_received_ = true;
    collision_detected_ = collision;

    if (!collision) {
      RCLCPP_INFO(
        get_logger(),
        "SAFE: obstacles=%zu, no virtual-path overlap",
        message->obstacles.size());
      return;
    }

    const auto & path_point = virtual_path_[collision_path_index];

    RCLCPP_WARN(
      get_logger(),
      "COLLISION: obstacle=%zu path_point=%zu "
      "obstacle=(%.3f, %.3f) radius=%.3f "
      "path=(%.3f, %.3f)",
      collision_obstacle_index,
      collision_path_index,
      collision_obstacle.x,
      collision_obstacle.y,
      collision_obstacle.radius,
      path_point.x,
      path_point.y);
  }

  std::vector<PathPoint> virtual_path_;

  bool state_received_{false};
  bool collision_detected_{false};

  rclcpp::Subscription<
    amet_msgs::msg::ObstacleArray>::SharedPtr obstacle_subscription_;
};


int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  try {
    rclcpp::spin(
      std::make_shared<CollisionCheckNode>());
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(
      rclcpp::get_logger("collision_check_node"),
      "%s",
      exception.what());

    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}