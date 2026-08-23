#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <string>

#include "CollisionCheck/collision_check.hpp"
#include "amet_msgs/msg/obstacle_array.hpp"
#include "rclcpp/rclcpp.hpp"

class CollisionCheckProbe final : public rclcpp::Node
{
public:
  CollisionCheckProbe()
  : Node("collision_check_probe")
  {
    const auto obstacle_topic =
      declare_parameter<std::string>("obstacle_topic", "/obstacles");

    subscription_ = create_subscription<amet_msgs::msg::ObstacleArray>(
      obstacle_topic,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
      std::bind(
        &CollisionCheckProbe::OnObstacles,
        this,
        std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "Collision check probe ready: topic=%s",
      obstacle_topic.c_str());
  }

private:
  void OnObstacles(
    const amet_msgs::msg::ObstacleArray::ConstSharedPtr message) const
  {
    if (!message->header.frame_id.empty() &&
      message->header.frame_id != "base_link")
    {
      RCLCPP_WARN(
        get_logger(),
        "Ignoring obstacles in unsupported frame '%s' (expected base_link)",
        message->header.frame_id.c_str());
      return;
    }

    std::size_t valid_count = 0;
    std::size_t collision_count = 0;

    for (std::size_t index = 0; index < message->obstacles.size(); ++index) {
      const auto & source = message->obstacles[index];
      if (!std::isfinite(source.x) || !std::isfinite(source.y) ||
        !std::isfinite(source.radius) || source.radius < 0.0F)
      {
        RCLCPP_WARN(
          get_logger(),
          "obstacle[%zu] INVALID: x=%.3f y=%.3f radius=%.3f",
          index, source.x, source.y, source.radius);
        continue;
      }

      ++valid_count;
      const Obstacle2D obstacle{
        index,
        static_cast<double>(source.x),
        static_cast<double>(source.y),
        static_cast<double>(source.radius)};
      const double distance = std::hypot(obstacle.x, obstacle.y);

      if (IsCollision(obstacle)) {
        ++collision_count;
        RCLCPP_WARN(
          get_logger(),
          "obstacle[%zu] COLLISION: x=%.3f y=%.3f radius=%.3f distance=%.3f",
          index, obstacle.x, obstacle.y, obstacle.radius, distance);
      } else {
        RCLCPP_INFO(
          get_logger(),
          "obstacle[%zu] SAFE: x=%.3f y=%.3f radius=%.3f distance=%.3f",
          index, obstacle.x, obstacle.y, obstacle.radius, distance);
      }
    }

    RCLCPP_INFO(
      get_logger(),
      "frame result: received=%zu valid=%zu collisions=%zu state=%s",
      message->obstacles.size(), valid_count, collision_count,
      collision_count > 0 ? "COLLISION" : "SAFE");
  }

  rclcpp::Subscription<amet_msgs::msg::ObstacleArray>::SharedPtr subscription_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CollisionCheckProbe>());
  rclcpp::shutdown();
  return 0;
}
